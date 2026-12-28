/*
 * sim_main.c - runs thrust vectoring test cases
 *
 * Build:  gcc -std=c11 -Wall -Wextra -g sim_main.c physics.c ShMem.c -o sim -lm -lrt
 * Run:    ./sim        (all test cases)
 *         ./sim 3      (only test case 3)
 *
 * TO ADD YOUR OWN TEST CASE: copy one entry in the `tests` table below,
 * change the numbers, and rebuild. Nothing else needs to change.
 */
#include <stdio.h>
#include <stdlib.h>
#include "physics.h"

#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232

/* ------------------------------------------------------------------
 * 1. THE ROCKET (shared by every test case)
 *    These are PLACEHOLDERS. Replace them with your own measurements.
 * ------------------------------------------------------------------ */

/* Motor thrust curve: { seconds after ignition, newtons } */
static const ThrustPoint motor[] = {
    {0.00, 0}, {0.10, 25}, {0.30, 15}, {3.20, 14}, {3.45, 0}
};

static const PhysicsConfig rocket = {
    .curve = motor,
    .curve_len = sizeof motor / sizeof motor[0],

    /* mass in kg */
    .dry_mass = 0.60,              /* rocket without propellant */
    .propellant_mass = 0.06,

    /* distances in meters, measured from the nose tip */
    .com_full = 0.42,              /* center of mass before burn */
    .com_empty = 0.40,             /* center of mass after burn */
    .gimbal_position = 0.75,       /* gimbal pivot */
    .rail_length = 1.0,            /* launch rail */

    /* moments of inertia in kg*m^2 ("trans" = pitch and yaw) */
    .inertia_roll_full = 0.0008,  .inertia_roll_empty = 0.0007,
    .inertia_trans_full = 0.045,  .inertia_trans_empty = 0.040,

    /* sensor errors and sample periods (seconds) */
    .accel_noise = 0.05,  .accel_bias = 0.02,
    .gyro_noise = 0.002,  .gyro_bias = 0.001,
    .baro_noise = 0.3,
    .imu_period = 0.005,  .baro_period = 0.02,

    /* a test passes if tilt stays below this while the motor burns */
    .max_tilt_to_pass = 10 * DEG_TO_RAD,
};

/* ------------------------------------------------------------------
 * 2. THE TEST CASES
 * ------------------------------------------------------------------ */
typedef struct {
    const char* name;
    const char* purpose;        /* what question the test answers */
    double misalign_pitch_deg;  /* crooked motor mount, pitch direction */
    double misalign_yaw_deg;    /* crooked motor mount, yaw direction */
    double wind_x;              /* steady wind in m/s (the direction it blows toward) */
    double wind_y;
    double servo_lag;           /* gimbal response time in seconds */
    bool   controller_on;       /* false = gimbal stays centered */
} TestCase;

static const TestCase tests[] = {
    /* name              purpose                                   pitch yaw  wx  wy  lag   control */
    { "Calm baseline",   "Perfect rocket, no wind: should go straight up",
                                                                   0.0,  0.0, 0,  0,  0.02, false },
    { "Crooked motor",   "How bad is a 0.5 deg error with no control?",
                                                                   0.5,  0.0, 0,  0,  0.02, false },
    { "Crooked + ctrl",  "Can the controller fix that error?",
                                                                   0.5,  0.0, 0,  0,  0.02, true  },
    { "Wind + crooked",  "Does it still cope in a 3 m/s wind?",
                                                                   0.5,  0.0, 3,  0,  0.02, true  },
    { "Slow servo",      "What if the gimbal reacts 5x slower?",
                                                                   0.5,  0.5, 3,  0,  0.10, true  },
};
#define NUM_TESTS ((int)(sizeof tests / sizeof tests[0]))

/* ------------------------------------------------------------------
 * 3. A SIMPLE EXAMPLE CONTROLLER (PD)
 *    This stands in for the real control software. It reads the TRUE
 *    orientation, which real flight software can't do: that must
 *    estimate orientation from the imu_ variables instead.
 * ------------------------------------------------------------------ */
static void example_controller(const SimVars* v)
{
    const double KP = 0.6;    /* how hard to push against tilt */
    const double KD = 0.15;   /* how hard to resist rotation (damping) */

    double w = *v->quat_w, x = *v->quat_x, y = *v->quat_y, z = *v->quat_z;

    /* "Up" as seen from the rocket. Both are 0 when the nose is vertical. */
    double up_y = 2 * (y*z + w*x);
    double up_z = 1 - 2 * (x*x + y*y);

    *v->gimbal_cmd_pitch =  KP * up_z + KD * *v->rate_pitch;
    *v->gimbal_cmd_yaw   = -KP * up_y + KD * *v->rate_yaw;
}

/* ------------------------------------------------------------------
 * 4. RUNNING ONE TEST
 * ------------------------------------------------------------------ */
static int run_test(const char* cat, int number)
{
    const TestCase* t = &tests[number - 1];

    /* Step A: reset the simulation. This MUST come first, because it
       overwrites every variable with its default value. */
    if (physics_init(cat, &rocket) != 0) {
        fprintf(stderr, "physics_init failed\n");
        return -1;
    }
    const SimVars* v = physics_vars();

    /* Step B: apply this test's conditions. Angles are stored in radians. */
    *v->misalign_pitch = t->misalign_pitch_deg * DEG_TO_RAD;
    *v->misalign_yaw   = t->misalign_yaw_deg * DEG_TO_RAD;
    *v->wind_x         = t->wind_x;
    *v->wind_y         = t->wind_y;
    *v->gimbal_lag     = t->servo_lag;

    /* Step C: step through the flight until apogee (30 s safety limit) */
    double next_control = 0;
    bool running = true;
    while (running && *v->sim_time < 30.0) {
        /* the controller runs less often than the physics */
        if (t->controller_on && *v->sim_time >= next_control) {
            example_controller(v);
            next_control += *v->ctrl_period;     /* every 10 ms */
        }
        running = physics_step();                /* advances 1 ms */
    }

    /* Step D: report. A flight that never reaches apogee is a failure. */
    bool passed = *v->apogee_reached && *v->test_passed;

    printf("Test %d: %s\n", number, t->name);
    printf("  Question     : %s\n", t->purpose);
    printf("  Max tilt     : %.1f deg\n", *v->tilt_max * RAD_TO_DEG);
    printf("  Apogee       : %.1f m at %.2f s\n", *v->pos_z, *v->sim_time);
    printf("  Drift        : %.1f m\n", *v->lateral_drift);
    printf("  At limit     : %.2f s\n", *v->time_saturated);
    printf("  Result       : %s\n\n", passed ? "PASS" : "FAIL");
    return passed;
}

int main(int argc, char** argv)
{
    int first = 1, last = NUM_TESTS;
    if (argc > 1) {                              /* run just one test */
        first = last = atoi(argv[1]);
        if (first < 1 || first > NUM_TESTS) {
            fprintf(stderr, "Choose a test from 1 to %d\n", NUM_TESTS);
            return 1;
        }
    }

    char* cat = openCat();                       /* the shared memory */
    if (cat == NULL) {
        fprintf(stderr, "could not open shared memory\n");
        return 1;
    }

    for (int i = first; i <= last; i++)
        if (run_test(cat, i) < 0)
            return 1;
    return 0;
}