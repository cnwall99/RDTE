#ifndef PHYSICS_H
#define PHYSICS_H

#include "ShMem.h"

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
    SIM_D(X,imu_accel_x) SIM_D(X,imu_accel_y) SIM_D(X,imu_accel_z) \
    SIM_D(X,imu_gyro_x) SIM_D(X,imu_gyro_y) SIM_D(X,imu_gyro_z) \
    SIM_D(X,baro_altitude) SIM_B(X,imu_valid) SIM_B(X,baro_valid) \
    SIM_U(X,imu_seq) SIM_U(X,baro_seq) \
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
    const ThrustPoint* curve;   /* starts at t=0, times increasing */
    size_t curve_len;
    double dry_mass, propellant_mass;            /* kg */
    double com_full, com_empty;                  /* m from nose */
    double inertia_roll_full, inertia_roll_empty;    /* kg*m^2 */
    double inertia_trans_full, inertia_trans_empty;  /* pitch and yaw */
    double gimbal_position;                      /* m from nose */
    double rail_length;                          /* m */
    double accel_noise, accel_bias;              /* m/s^2 */
    double gyro_noise, gyro_bias;                /* rad/s */
    double baro_noise;                           /* m */
    double imu_period, baro_period;              /* s */
    double max_tilt_to_pass;                     /* rad */
} PhysicsConfig;

/* Finds or creates every row and sets starting values. 0 on success. */
int  physics_init(const char* cat, const PhysicsConfig* cfg);

/* Advances one sim_dt. Returns false when the run is over. */
bool physics_step(void);

/* The bound pointers, valid after physics_init */
const SimVars* physics_vars(void);

#endif
