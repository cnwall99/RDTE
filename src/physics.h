#ifndef PHYSICS_H
#define PHYSICS_H

#include "ShMem.h"

/*
 * Units are SI and radians.
 * World: z up, origin at the CoM's pad position.
 * Body : x to the nose, y and z lateral. Upright, body y = world +y and
 *        body z = world -x. pitch = rotation about +y, yaw about +z.
 * Lengths "from nose" are measured aft from the nose tip.
 * +gimbal pitch (yaw) turns the thrust line about +y (+z), which gives a
 * NEGATIVE pitch (yaw) moment because the gimbal is behind the CoM.
 *
 * Inputs you may set after physics_init, 0 = off unless noted:
 *   wind_x/y/z        steady wind velocity (the direction it blows toward)
 *   wind_ref_height   height where wind_x/y apply; a 1/7 power law scales
 *                     them at other heights. 0 = same wind at all heights
 *   gust_sigma        rms gust per axis, m/s, added to the steady wind
 *   gust_length       gust correlation length, m (0 = 50 m)
 *   roll_disturbance  constant body roll torque, N*m
 *   air_density       density at the pad; it falls with height from there
 *   throttle_cmd      0 to 1, only for a vehicle with engine_max_thrust
 * wind_now_x/y/z is an output: the wind at the rocket, gusts included.
 */

/* Every variable in the cat: X(name, C type, TYPES tag) */
#define SIM_D(X, n)  X(n, double, D)
#define SIM_B(X, n)  X(n, bool, B)
#define SIM_U(X, n)  X(n, uint32_t, UI)

#define SIM_VARS(X) \
    SIM_D(X,sim_time) SIM_D(X,sim_dt) SIM_D(X,ctrl_period) SIM_D(X,cmd_delay) SIM_U(X,step_count) \
    SIM_D(X,pos_x) SIM_D(X,pos_y) SIM_D(X,pos_z) \
    SIM_D(X,vel_x) SIM_D(X,vel_y) SIM_D(X,vel_z) \
    SIM_D(X,acc_x) SIM_D(X,acc_y) SIM_D(X,acc_z) \
    SIM_D(X,quat_w) SIM_D(X,quat_x) SIM_D(X,quat_y) SIM_D(X,quat_z) \
    SIM_D(X,rate_roll) SIM_D(X,rate_pitch) SIM_D(X,rate_yaw) \
    SIM_D(X,angacc_roll) SIM_D(X,angacc_pitch) SIM_D(X,angacc_yaw) \
    SIM_D(X,mass_total) SIM_D(X,mass_propellant) SIM_D(X,com_position) \
    SIM_D(X,inertia_roll) SIM_D(X,inertia_pitch) SIM_D(X,inertia_yaw) \
    SIM_D(X,thrust) SIM_D(X,ignition_time) SIM_B(X,motor_burning) \
    SIM_D(X,gimbal_to_com) SIM_D(X,misalign_pitch) SIM_D(X,misalign_yaw) \
    SIM_D(X,gimbal_cmd_pitch) SIM_D(X,gimbal_cmd_yaw) \
    SIM_D(X,gimbal_act_pitch) SIM_D(X,gimbal_act_yaw) \
    SIM_D(X,gimbal_max_angle) SIM_D(X,gimbal_slew_rate) SIM_D(X,gimbal_lag) \
    SIM_D(X,gimbal_backlash) SIM_D(X,gimbal_resolution) \
    SIM_D(X,airspeed) SIM_D(X,angle_of_attack) SIM_D(X,sideslip) \
    SIM_D(X,drag_coeff) SIM_D(X,normal_coeff) SIM_D(X,ref_area) SIM_D(X,cop_position) \
    SIM_D(X,wind_x) SIM_D(X,wind_y) SIM_D(X,wind_z) SIM_D(X,air_density) SIM_D(X,gravity) \
    SIM_D(X,wind_now_x) SIM_D(X,wind_now_y) SIM_D(X,wind_now_z) \
    SIM_D(X,wind_ref_height) SIM_D(X,gust_sigma) SIM_D(X,gust_length) SIM_D(X,roll_disturbance) \
    SIM_D(X,imu_accel_x) SIM_D(X,imu_accel_y) SIM_D(X,imu_accel_z) \
    SIM_D(X,imu_gyro_x) SIM_D(X,imu_gyro_y) SIM_D(X,imu_gyro_z) \
    SIM_D(X,baro_altitude) SIM_B(X,imu_valid) SIM_B(X,baro_valid) \
    SIM_U(X,imu_seq) SIM_U(X,baro_seq) \
    SIM_D(X,throttle_cmd) SIM_D(X,throttle_act) SIM_B(X,on_ground) \
    SIM_D(X,nav_x) SIM_D(X,nav_y) SIM_D(X,nav_z) \
    SIM_D(X,nav_vx) SIM_D(X,nav_vy) SIM_D(X,nav_vz) SIM_U(X,nav_seq) \
    SIM_B(X,on_rail) SIM_B(X,burnout) SIM_B(X,apogee_reached) \
    SIM_D(X,tilt_angle) SIM_D(X,tilt_max) SIM_D(X,tilt_rms) \
    SIM_D(X,lateral_drift) SIM_D(X,time_saturated) SIM_B(X,test_passed) SIM_U(X,random_seed)

typedef struct {
#define SIM_FIELD(n, ctype, tag) ctype* n;
    SIM_VARS(SIM_FIELD)
#undef SIM_FIELD
} SimVars;

typedef struct { double t, thrust; } ThrustPoint;   /* s after ignition, N */

/* Settings the controller does not see */
typedef struct {
    const ThrustPoint* curve;   /* starts at t=0, times increasing. Not copied: keep it alive */
    size_t curve_len;
    double dry_mass, propellant_mass;            /* kg */
    double com_full, com_empty;                  /* m from nose */
    double inertia_roll_full, inertia_roll_empty;    /* kg*m^2 */
    double inertia_trans_full, inertia_trans_empty;  /* pitch and yaw */
    double gimbal_position;                      /* m from nose */
    double rail_length;                          /* m of travel before release */
    double accel_noise, accel_bias[3];           /* m/s^2; bias per body axis x, y, z */
    double gyro_noise, gyro_bias[3];             /* rad/s */
    double baro_noise;                           /* m */
    double imu_period, baro_period;              /* s */
    double max_tilt_to_pass;                     /* rad */

    /* Optional: 0 = off */
    double launch_tilt, launch_azimuth;          /* rad; lean from vertical, toward azimuth (+x to +y) */
    double thrust_scale;                         /* 0 = 1.0; same burn time, impulse scales */
    double com_offset_y, com_offset_z;           /* m, CoM off the thrust axis (body axes) */
    double imu_position;                         /* m from nose, on the axis; 0 = at the CoM */
    double accel_range, gyro_range;              /* +/- m/s^2, rad/s; 0 = unlimited */
    double accel_resolution, gyro_resolution;    /* m/s^2, rad/s per count */
    /* Damping moment = -coeff * 0.5*rho*V^2 * ref_area * d * (rate*d / 2V), with
       d = diameter of a circle of ref_area. Positive damps. Pitch (and yaw) estimate:
       2 * sum(CN_i * ((x_i - com)/d)^2) over nose, fins, ... */
    double pitch_damping_coeff, roll_damping_coeff;
    /* Side-on (planform) area, m^2, and its centroid, m from nose. Adds crossflow
       drag, which dominates at large angle of attack (slow rail exit in wind) */
    double crossflow_area, crossflow_position;
    /* Swinging motor's reaction on the body, kg*m^2: motor inertia about its own CoM
       + motor_mass * l * (l + pivot to rocket CoM), l = pivot to motor CoM, + aft */
    double gimbal_inertia;

    /* Liquid-style engine instead of the solid motor: throttles and restarts.
       Used if engine_max_thrust > 0; `curve` and ignition_time then do nothing */
    double engine_max_thrust;                    /* N */
    double engine_min_throttle;                  /* 0 to 1; asking for less shuts it down */
    double engine_lag;                           /* s, time constant of the thrust */
    double exhaust_speed;                        /* m/s; propellant flow = thrust / this */
    /* Landing legs: four feet on flat ground. Used if leg_radius > 0; there is then
       no rail, and the run does not end by itself */
    double leg_radius;                           /* m from the axis to a foot */
    double leg_position;                         /* m from nose to the feet */
    /* Position sensor (motion capture or similar): CoM relative to its start.
       Used if nav_period > 0 */
    double nav_period, nav_noise, nav_speed_noise;   /* s, m, m/s */
} PhysicsConfig;

/* Finds or creates every row and sets starting values. 0 on success,
   nonzero if the config is nonsense (NaN, mass <= 0, unsorted curve, ...). */
int  physics_init(const char* cat, const PhysicsConfig* cfg);

/* Advances one sim_dt. Returns false when the run is over (or sim_dt or the
   state is not finite). apogee_reached tells a normal end from the others. */
bool physics_step(void);

/* The bound pointers, valid after physics_init */
const SimVars* physics_vars(void);

#endif
