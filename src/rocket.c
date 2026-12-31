/* rocket.c - THE ROCKET. This is the only file that describes the vehicle.
 *
 *   !!!  EVERY NUMBER HERE IS A PLACEHOLDER, NOT A MEASUREMENT.  !!!
 *   Results say nothing about your real rocket until you replace them.
 *   README.md, "Measure your rocket", explains how to get each one.
 *
 * Units: kg, m, s, N, radians (use DEG for degrees). Positions are measured
 * from the nose tip, toward the tail.
 */
#include "rocket.h"

#define DEG 0.017453292519943295

/* Motor thrust curve: { seconds after ignition, newtons } */
static const ThrustPoint motor[] = {
    {0.00, 0}, {0.10, 25}, {0.30, 15}, {3.20, 14}, {3.45, 0}
};

const PhysicsConfig rocket = {
    .curve = motor,
    .curve_len = sizeof motor / sizeof motor[0],

    /* mass */
    .dry_mass = 0.60,              /* everything except propellant */
    .propellant_mass = 0.06,

    /* positions */
    .com_full = 0.42,              /* center of mass before the burn */
    .com_empty = 0.40,             /* center of mass after the burn */
    .gimbal_position = 0.75,       /* gimbal pivot */
    .rail_length = 1.0,

    /* moments of inertia, kg*m^2 ("trans" = pitch and yaw) */
    .inertia_roll_full = 0.0008,  .inertia_roll_empty = 0.0007,
    .inertia_trans_full = 0.045,  .inertia_trans_empty = 0.040,

    /* sensors: noise is one standard deviation per sample */
    .accel_noise = 0.05,  .accel_bias = { 0.02, -0.03, 0.02 },       /* m/s^2; x, y, z */
    .gyro_noise = 0.002,  .gyro_bias = { 0.001, -0.0015, 0.002 },    /* rad/s; roll, pitch, yaw */
    .baro_noise = 0.3,                             /* m */
    .imu_period = 0.005,  .baro_period = 0.02,
    .imu_position = 0.25,                          /* where the IMU sits */
    .accel_range = 157,   .accel_resolution = 0.0048,   /* +-16 g, 16 bit */
    .gyro_range = 34.9,   .gyro_resolution = 0.00107,   /* +-2000 deg/s, 16 bit */

    /* second-order effects; 0 leaves one out. Definitions are in physics.h. */
    .pitch_damping_coeff = 250,        /* air resisting pitch and yaw rotation */
    .roll_damping_coeff = 0,           /* 0 = pessimistic: nothing slows a roll */
    .crossflow_area = 0.065,           /* side-on area, m^2 */
    .crossflow_position = 0.43,        /* the middle of that area */
    .gimbal_inertia = 0.0005,          /* kick from swinging the motor, kg*m^2 */
};

/* THE HOPPER: an imaginary variant that can land and fly again. A solid motor can do
   neither, so this needs hardware your rocket does not have. Also placeholders. */
PhysicsConfig hopper(void)
{
    PhysicsConfig h = rocket;               /* anything not listed is the same */
    h.propellant_mass = 0.20;
    h.engine_max_thrust = 16;               /* about twice its weight */
    h.engine_min_throttle = 0.25;           /* must allow less than its weight when empty */
    h.engine_lag = 0.05;
    h.exhaust_speed = 1500;                 /* small monopropellant or pressure-fed engine */
    h.leg_radius = 0.16;
    h.leg_position = 0.89;                  /* the feet, below the nozzle */
    h.nav_period = 0.02;                    /* motion capture or similar, 50 Hz */
    h.nav_noise = 0.02;
    h.nav_speed_noise = 0.05;
    return h;
}

void rocket_set_vars(const SimVars* v)
{
    /* aerodynamics */
    *v->drag_coeff   = 0.6;
    *v->normal_coeff = 8.0;           /* per radian of angle of attack */
    *v->ref_area     = 0.0045;        /* body cross section, m^2 */
    *v->cop_position = 0.55;          /* center of pressure */

    /* gimbal and its servos */
    *v->gimbal_max_angle  = 5 * DEG;
    *v->gimbal_slew_rate  = 200 * DEG;    /* per second */
    *v->gimbal_lag        = 0.02;         /* response time constant, s */
    *v->gimbal_backlash   = 0.2 * DEG;    /* total slop in the linkage */
    *v->gimbal_resolution = 0.1 * DEG;    /* smallest servo step */

    /* flight computer */
    *v->ctrl_period = 0.01;               /* controller runs at 100 Hz */
    *v->cmd_delay   = 0.005;              /* sensor-to-servo latency */
}
