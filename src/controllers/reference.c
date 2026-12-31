/* reference.c - a working example, using only the sensors.
 *
 * On the pad:  average the gyro to learn its bias, and the accelerometer to
 *              learn which way is up (the rail may lean).
 * In flight:   track which way is up by integrating the gyro, then steer with
 *              PD control: push against tilt (P), resist rotation (D).
 *
 * Known weakness: a constant push (crooked motor, wind) leaves a constant tilt,
 * because P only pushes back once there is tilt. An integral term would remove
 * it: a good exercise. Raising the gains also helps, but costs stability: see
 * what happens to the gimbal travel in slow-electronics.
 */
#include <math.h>
#include "controller.h"

typedef struct {
    double kp, kd;
    double gravity;
    double bias_sum[3], bias[3];
    double accel_sum[3];
    int    bias_samples;
    int    launch_samples;       /* high-acceleration samples in a row */
    bool   launched;
    double up[3];                /* the "up" direction, in body axes */
} State;

static void init(void* state, const VehicleInfo* vehicle)
{
    State* s = state;

    /* Choose gains from the response we want: a well-damped system that
       reacts at `speed`. `authority` is the rotation (rad/s^2) we get from one
       radian of gimbal. */
    const double speed = 8.0;        /* rad/s */
    const double damping = 1.0;      /* 1 = no overshoot, in theory */
    double authority = vehicle->thrust_average * vehicle->gimbal_arm / vehicle->inertia;
    s->kp = speed * speed / authority;
    s->kd = 2 * damping * speed / authority;

    s->gravity = vehicle->gravity;
    s->up[0] = 1;                    /* nose up, until measured */
}

static void on_pad(State* s, const ControllerInput* in)
{
    if (!in->imu_new) return;

    /* three samples in a row above 1.4 g means the motor is lit */
    s->launch_samples = in->accel_x > 1.4 * s->gravity ? s->launch_samples + 1 : 0;
    if (s->launch_samples >= 3) {
        s->launched = true;
        /* At rest the accelerometer points up. Its average is the starting direction. */
        double* a = s->accel_sum;
        double length = sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
        if (length > 0)
            for (int i = 0; i < 3; i++) s->up[i] = a[i] / length;
        return;
    }
    if (s->launch_samples > 0) return;

    double gyro[3] = { in->gyro_roll, in->gyro_pitch, in->gyro_yaw };
    double accel[3] = { in->accel_x, in->accel_y, in->accel_z };
    s->bias_samples++;
    for (int i = 0; i < 3; i++) {
        s->accel_sum[i] += accel[i];
        s->bias_sum[i] += gyro[i];
        s->bias[i] = s->bias_sum[i] / s->bias_samples;
    }
}

static void update(void* state, const ControllerInput* in, ControllerOutput* out)
{
    State* s = state;
    if (!s->launched) {
        on_pad(s, in);
        return;                      /* gimbal stays centered */
    }

    double wx = in->gyro_roll  - s->bias[0];
    double wy = in->gyro_pitch - s->bias[1];
    double wz = in->gyro_yaw   - s->bias[2];

    /* When the body turns, "up" appears to turn the other way: up' = up x w.
       Doing it with a direction instead of two angles stays correct when the
       rocket is also rolling. */
    double* u = s->up;
    double nx = u[0] + (u[1]*wz - u[2]*wy) * in->dt;
    double ny = u[1] + (u[2]*wx - u[0]*wz) * in->dt;
    double nz = u[2] + (u[0]*wy - u[1]*wx) * in->dt;
    double length = sqrt(nx*nx + ny*ny + nz*nz);
    u[0] = nx / length;  u[1] = ny / length;  u[2] = nz / length;

    /* u[1] and u[2] are 0 when the nose is vertical. */
    out->gimbal_pitch =  s->kp * u[2] + s->kd * wy;
    out->gimbal_yaw   = -s->kp * u[1] + s->kd * wz;

    out->debug[0] = atan2(hypot(u[1], u[2]), u[0]) * 57.29577951308232;  /* tilt, deg */
}

const Controller reference_controller = {
    .name = "reference",
    .description = "worked example: gyro-only attitude estimate + PD",
    .state_size = sizeof(State),
    .init = init,
    .update = update,
};
