#include <stdio.h>
#include <stdlib.h>
#include "ShMem.h"

int oldmn(int argc, char** argv)
{
    int a = argc; char* b = *argv;
    char* pCat = openCat();

        /* ===== Simulation timing ===== */
    double*   sim_time        = createVariableReturnPointer(pCat, "sim_time", D);        // s
    double*   sim_dt          = createVariableReturnPointer(pCat, "sim_dt", D);          // s
    double*   ctrl_period     = createVariableReturnPointer(pCat, "ctrl_period", D);     // s
    double*   cmd_delay       = createVariableReturnPointer(pCat, "cmd_delay", D);       // s
    uint32_t* step_count      = createVariableReturnPointer(pCat, "step_count", UI);

    /* ===== True state: position, velocity, acceleration ===== */
    double* pos_x             = createVariableReturnPointer(pCat, "pos_x", D);           // m
    double* pos_y             = createVariableReturnPointer(pCat, "pos_y", D);
    double* pos_z             = createVariableReturnPointer(pCat, "pos_z", D);
    double* vel_x             = createVariableReturnPointer(pCat, "vel_x", D);           // m/s
    double* vel_y             = createVariableReturnPointer(pCat, "vel_y", D);
    double* vel_z             = createVariableReturnPointer(pCat, "vel_z", D);
    double* acc_x             = createVariableReturnPointer(pCat, "acc_x", D);           // m/s^2
    double* acc_y             = createVariableReturnPointer(pCat, "acc_y", D);
    double* acc_z             = createVariableReturnPointer(pCat, "acc_z", D);

    /* ===== True state: attitude and rotation ===== */
    double* quat_w            = createVariableReturnPointer(pCat, "quat_w", D);
    double* quat_x            = createVariableReturnPointer(pCat, "quat_x", D);
    double* quat_y            = createVariableReturnPointer(pCat, "quat_y", D);
    double* quat_z            = createVariableReturnPointer(pCat, "quat_z", D);
    double* rate_roll         = createVariableReturnPointer(pCat, "rate_roll", D);       // rad/s
    double* rate_pitch        = createVariableReturnPointer(pCat, "rate_pitch", D);
    double* rate_yaw          = createVariableReturnPointer(pCat, "rate_yaw", D);
    double* angacc_roll       = createVariableReturnPointer(pCat, "angacc_roll", D);     // rad/s^2
    double* angacc_pitch      = createVariableReturnPointer(pCat, "angacc_pitch", D);
    double* angacc_yaw        = createVariableReturnPointer(pCat, "angacc_yaw", D);

    /* ===== Mass properties ===== */
    double* mass_total        = createVariableReturnPointer(pCat, "mass_total", D);      // kg
    double* mass_propellant   = createVariableReturnPointer(pCat, "mass_propellant", D); // kg
    double* com_position      = createVariableReturnPointer(pCat, "com_position", D);    // m from nose
    double* inertia_roll      = createVariableReturnPointer(pCat, "inertia_roll", D);    // kg*m^2
    double* inertia_pitch     = createVariableReturnPointer(pCat, "inertia_pitch", D);
    double* inertia_yaw       = createVariableReturnPointer(pCat, "inertia_yaw", D);

    /* ===== Propulsion ===== */
    double* thrust            = createVariableReturnPointer(pCat, "thrust", D);          // N
    double* ignition_time     = createVariableReturnPointer(pCat, "ignition_time", D);   // s
    bool*   motor_burning     = createVariableReturnPointer(pCat, "motor_burning", B);
    double* gimbal_to_com     = createVariableReturnPointer(pCat, "gimbal_to_com", D);   // m
    double* misalign_pitch    = createVariableReturnPointer(pCat, "misalign_pitch", D);  // rad
    double* misalign_yaw      = createVariableReturnPointer(pCat, "misalign_yaw", D);

    //Write  to these as FCC?
    /* ===== Gimbal (commands are written by the controller) ===== */
    double* gimbal_cmd_pitch  = createVariableReturnPointer(pCat, "gimbal_cmd_pitch", D);
    double* gimbal_cmd_yaw    = createVariableReturnPointer(pCat, "gimbal_cmd_yaw", D);
    double* gimbal_act_pitch  = createVariableReturnPointer(pCat, "gimbal_act_pitch", D);
    double* gimbal_act_yaw    = createVariableReturnPointer(pCat, "gimbal_act_yaw", D);
    double* gimbal_max_angle  = createVariableReturnPointer(pCat, "gimbal_max_angle", D);  // rad
    double* gimbal_slew_rate  = createVariableReturnPointer(pCat, "gimbal_slew_rate", D);  // rad/s
    double* gimbal_lag        = createVariableReturnPointer(pCat, "gimbal_lag", D);        // s
    double* gimbal_backlash   = createVariableReturnPointer(pCat, "gimbal_backlash", D);   // rad
    double* gimbal_resolution = createVariableReturnPointer(pCat, "gimbal_resolution", D); // rad

    /* ===== Aerodynamics and environment ===== */
    double* airspeed          = createVariableReturnPointer(pCat, "airspeed", D);        // m/s
    double* angle_of_attack   = createVariableReturnPointer(pCat, "angle_of_attack", D); // rad
    double* sideslip          = createVariableReturnPointer(pCat, "sideslip", D);        // rad
    double* drag_coeff        = createVariableReturnPointer(pCat, "drag_coeff", D);
    double* normal_coeff      = createVariableReturnPointer(pCat, "normal_coeff", D);
    double* ref_area          = createVariableReturnPointer(pCat, "ref_area", D);        // m^2
    double* cop_position      = createVariableReturnPointer(pCat, "cop_position", D);    // m from nose
    double* wind_x            = createVariableReturnPointer(pCat, "wind_x", D);          // m/s, incl. gusts
    double* wind_y            = createVariableReturnPointer(pCat, "wind_y", D);
    double* wind_z            = createVariableReturnPointer(pCat, "wind_z", D);
    double* air_density       = createVariableReturnPointer(pCat, "air_density", D);     // kg/m^3
    double* gravity           = createVariableReturnPointer(pCat, "gravity", D);         // m/s^2

    /* ===== Sensors (what the controller reads) ===== */
    double* imu_accel_x       = createVariableReturnPointer(pCat, "imu_accel_x", D);
    double* imu_accel_y       = createVariableReturnPointer(pCat, "imu_accel_y", D);
    double* imu_accel_z       = createVariableReturnPointer(pCat, "imu_accel_z", D);
    double* imu_gyro_x        = createVariableReturnPointer(pCat, "imu_gyro_x", D);
    double* imu_gyro_y        = createVariableReturnPointer(pCat, "imu_gyro_y", D);
    double* imu_gyro_z        = createVariableReturnPointer(pCat, "imu_gyro_z", D);
    double* baro_altitude     = createVariableReturnPointer(pCat, "baro_altitude", D);   // m
    bool*   imu_valid         = createVariableReturnPointer(pCat, "imu_valid", B);
    bool*   baro_valid        = createVariableReturnPointer(pCat, "baro_valid", B);
    uint32_t* imu_seq         = createVariableReturnPointer(pCat, "imu_seq", UI);        // new sample count
    uint32_t* baro_seq        = createVariableReturnPointer(pCat, "baro_seq", UI);

    /* ===== Flight events ===== */
    bool* on_rail             = createVariableReturnPointer(pCat, "on_rail", B);
    bool* burnout             = createVariableReturnPointer(pCat, "burnout", B);
    bool* apogee_reached      = createVariableReturnPointer(pCat, "apogee_reached", B);

    /* ===== Test results ===== */
    double*   tilt_angle      = createVariableReturnPointer(pCat, "tilt_angle", D);      // rad
    double*   tilt_max        = createVariableReturnPointer(pCat, "tilt_max", D);
    double*   tilt_rms        = createVariableReturnPointer(pCat, "tilt_rms", D);
    double*   lateral_drift   = createVariableReturnPointer(pCat, "lateral_drift", D);   // m
    double*   time_saturated  = createVariableReturnPointer(pCat, "time_saturated", D);  // s
    bool*     test_passed     = createVariableReturnPointer(pCat, "test_passed", B);
    uint32_t* random_seed     = createVariableReturnPointer(pCat, "random_seed", UI);

    *quat_w = 1.0;       // identity attitude; all zeros is not a valid quaternion
    *gravity = 9.80665;

    printFirstRows(pCat, 100);
    closeCat();
    return 0;
}