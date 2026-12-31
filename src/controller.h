/* controller.h - the interface between flight software and the simulator.
 *
 * A controller sees ONLY what a real flight computer could know: its sensors,
 * its clock, and constants measured before the flight. It does not see true
 * tilt, true position or wind. Do not include physics.h in a controller.
 *
 * Body axes:  x = out of the nose (roll), y and z = out of the sides.
 * Signs:      a POSITIVE gimbal angle makes that axis rotate NEGATIVE.
 *             So to slow a positive gyro_pitch, command positive gimbal_pitch.
 */
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdbool.h>
#include <stddef.h>

typedef struct { double x, y; } Stop;      /* m from the pad */

/* Constants known before launch. Nominal values from rocket.c: the simulated
   rocket may differ from them, just as a real one would. */
typedef struct {
    double control_period;   /* s between update() calls */
    double gimbal_max;       /* rad, the gimbal's mechanical limit */
    double gimbal_arm;       /* m, gimbal pivot to center of mass at liftoff */
    double inertia;          /* kg*m^2, pitch and yaw, at liftoff */
    double thrust_average;   /* N, over the burn */
    double mass;             /* kg, at liftoff */
    double gravity;          /* m/s^2 */

    /* only for a vehicle that hops; otherwise 0 */
    double engine_max_thrust;     /* N at throttle 1 */
    double engine_min_throttle;   /* any less shuts the engine down */
    const Stop* stops;            /* where to land, in this order */
    int    stop_count;
} VehicleInfo;

/* Fresh every control tick. A sensor keeps its last value between samples. */
typedef struct {
    double time;             /* s since the flight computer was switched on */
    double dt;               /* s since the last update() */

    bool   imu_new;          /* a new IMU sample arrived since the last update() */
    double accel_x, accel_y, accel_z;           /* m/s^2, reads +9.8 on x on the pad */
    double gyro_roll, gyro_pitch, gyro_yaw;     /* rad/s, about body x, y, z */

    bool   baro_new;
    double baro_altitude;    /* m above the pad */

    /* Position sensor, only on a vehicle that hops. World axes; the center of mass,
       relative to where it started, so z is 0 when standing on the ground. */
    bool   nav_new;
    double nav_x, nav_y, nav_z;                 /* m */
    double nav_vx, nav_vy, nav_vz;              /* m/s */
} ControllerInput;

#define CONTROLLER_DEBUG 4

/* All zero when update() is called. */
typedef struct {
    double gimbal_pitch;     /* rad; the servo stops at its limit by itself */
    double gimbal_yaw;       /* rad */
    double throttle;         /* 0 = off to 1; ignored by a solid motor */
    double debug[CONTROLLER_DEBUG];   /* anything you want in the CSV log */
} ControllerOutput;

typedef struct {
    const char* name;            /* used on the command line */
    const char* description;
    size_t state_size;           /* sizeof your state struct, or 0 */

    /* `state` is your own memory. The harness sets it to all zeros before every
       flight, so nothing leaks from one flight to the next. Keep variables
       there, not in globals or statics. init may be NULL. */
    void (*init)(void* state, const VehicleInfo* vehicle);
    void (*update)(void* state, const ControllerInput* in, ControllerOutput* out);

    bool cheats;                 /* true = reads simulator truth, debugging only */
} Controller;

/* Every controller. After adding one here, add it to controllers/registry.c. */
extern const Controller my_controller;         /* "mine"  <- START HERE */
extern const Controller reference_controller;  /* "reference" */
extern const Controller hop_controller;        /* "hop", for the hopper vehicle */
extern const Controller no_controller;         /* "none" */
extern const Controller cheating_controller;   /* "CHEATS-with-truth" */

extern const Controller* const all_controllers[];   /* ends with NULL */

#endif
