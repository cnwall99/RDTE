/* harness.h - how a test is described, and how it is run.
 *
 * Write tests in tests.c. Fill in only what differs from a perfect day:
 * anything left out is 0, which means "normal value from rocket.c", "no
 * disturbance" or "not checked". (To really ask for zero where 0 means "normal",
 * use something tiny such as 1e-9.)
 *
 * World axes: x and y horizontal, z up.
 */
#ifndef HARNESS_H
#define HARNESS_H

#include <stdbool.h>
#include <stdint.h>
#include "controller.h"
#include "physics.h"

/* What must be true for the flight to pass. 0 = not checked. */
typedef struct {
    double max_tilt_deg;         /* furthest from vertical while the motor burns,
                                    after leaving the rail. 0 means 10 degrees. */
    double max_tilt_rms_deg;     /* same period, root-mean-square */
    double max_saturation_s;     /* time the gimbal spent at its limit */
    double max_gimbal_travel_deg;   /* total distance the motor swung, both axes added,
                                    from rail exit to burnout. High = the gimbal is
                                    shaking: gains too high. */
    double max_drift_m;          /* sideways distance from the pad at apogee */
    double min_apogee_m, max_apogee_m;
    double min_rail_exit_mps;    /* speed when leaving the rail */

    /* only with .stops */
    double max_landing_miss_m;   /* from the stop, worst landing. 0 means 0.5 m */
    double max_touchdown_mps;    /* sinking speed at contact, hardest landing. 0 means 1 m/s */
    double min_hop_height_m;     /* lowest of the hops */
} Limits;

/* Random variation for Monte Carlo tests. Each number is one standard
   deviation; draws are cut off at 3. Added to the test's fixed values. */
typedef struct {
    double misalign_deg;         /* each axis */
    double wind_mps;             /* each horizontal axis */
    double launch_tilt_deg;      /* each horizontal axis */
    double com_offset_mm;        /* each side axis */
    double thrust_percent;
    double servo_lag_percent;
    double gyro_bias_dps;        /* each axis */
    double roll_disturbance_nm;
} Spread;

#define MAX_STOPS 8

typedef struct {
    const char* name;            /* short, no spaces: used on the command line */
    const char* purpose;         /* the question this test answers */

    /* Leave out to test the controller chosen with --controller (normally
       "reference"). Set it to always use this one, e.g. &no_controller. */
    const Controller* controller;

    /* ---- conditions ---- */
    double misalign_pitch_deg, misalign_yaw_deg;    /* crooked motor mount */
    double com_offset_y_mm, com_offset_z_mm;        /* center of mass off the axis */
    double wind_x_mps, wind_y_mps;      /* steady wind, the way it blows TOWARD */
    double wind_ref_height_m;           /* height where that wind is measured;
                                           0 = same wind at every height */
    double gust_mps;                    /* typical (1-sigma) gust strength */
    double gust_length_m;               /* gust size; 0 = 50 m */
    double launch_tilt_deg;             /* rail lean from vertical */
    double launch_azimuth_deg;          /* it leans toward: 0 = +x, 90 = +y */
    double roll_disturbance_nm;         /* constant rolling torque, N*m */
    double thrust_scale;                /* 0.9 = motor 10% weak; 0 = 1.0 */

    /* ---- hardware; 0 = value from rocket.c ---- */
    double servo_lag_s;
    double servo_slew_dps;
    double servo_delay_s;
    double servo_backlash_deg;
    double gimbal_max_deg;
    double gyro_bias_dps[3];            /* { roll, pitch, yaw }; all 0 = rocket.c */
    double gyro_noise_dps;

    /* ---- hopping: take off, land on each stop in turn, then the test ends ---- */
    PhysicsConfig (*vehicle)(void);     /* .vehicle = hopper; leave out for the rocket */
    Stop stops[MAX_STOPS];              /* { x, y } in m from the pad */
    int  stop_count;

    double ignition_time_s;             /* quiet time on the pad; 0 = 1 s */

    /* ---- pass or fail ---- */
    Limits limits;

    /* For showing that something is a real problem, e.g. flying with no control.
       The test then succeeds only if a limit IS broken. Flights that go wrong
       some other way (never left the rail, NaN) still fail. Needs .controller. */
    bool should_fail;

    /* ---- Monte Carlo: many flights with random variation ---- */
    int    flights;                     /* 0 or 1 = a single flight, no spread */
    Spread spread;
    double min_pass_percent;            /* 0 = every flight must pass */

    uint32_t seed;                      /* 0 = 1 */

    /* ---- advanced, usually left out ---- */
    void (*setup)(PhysicsConfig* cfg);     /* edit the rocket before the flight;
                                              a new thrust curve must be static */
    void (*every_step)(const SimVars* v);  /* e.g. change the wind mid-flight */
} Test;

/* The table in tests.c */
extern const Test tests[];
extern const int  test_count;

typedef struct {
    const Controller* controller;   /* NULL = reference */
    bool     log;                   /* write build/logs/<test>__<controller>.csv */
    uint32_t seed;                  /* 0 = the test's own */
} RunOptions;

typedef enum { TEST_PASSED, TEST_FAILED_AS_EXPECTED, TEST_FAILED } Verdict;

/* Runs one test and prints the outcome. */
Verdict run_test(const char* cat, const Test* test, const RunOptions* options);

#endif
