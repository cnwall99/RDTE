/* my_controller.c
 *
 *   >>>>>>>>>>   START HERE: THIS IS YOUR CONTROLLER   <<<<<<<<<<
 *
 * Try it:       make run C=mine
 * One test:     make run T=crooked-motor C=mine
 * See a plot:   make plot T=crooked-motor C=mine
 *
 * Right now it only resists rotation. It has no idea which way is up, so once
 * the rocket has tipped, nothing brings it back. It is expected to fail some
 * tests. Your job is to fix that:
 *
 *   TODO 1  The gyro is slightly off even when nothing moves ("bias").
 *           Average it while the rocket sits on the pad, then subtract that.
 *   TODO 2  Notice liftoff: accel_x jumps well above 9.8 when the motor lights.
 *   TODO 3  From liftoff on, add up  rate * dt  to estimate the tilt angles.
 *   TODO 4  Add a term that pushes against the estimated tilt. Start with 0.5
 *           gimbal radians per radian of tilt; much more makes the gimbal shake.
 *   TODO 5  Adding up pitch and yaw separately goes wrong when the rocket also
 *           rolls (test rolling-in-wind). Track the "up" direction instead.
 *   TODO 6  The rail may lean (test back-to-vertical). On the pad the
 *           accelerometer tells you which way is up: start from that.
 *
 * reference.c is one worked answer. Everything you can read is in controller.h.
 */
#include "controller.h"

/* Variables that must survive from one update to the next. All zero at the
   start of every flight. */
typedef struct {
    double max_angle;
    double seconds_running;      /* example; replace with your own */
} State;

/* Called once before each flight. */
static void init(void* state, const VehicleInfo* vehicle)
{
    State* s = state;
    s->max_angle = vehicle->gimbal_max;
}

/* Called 100 times per second. Read `in`, write `out`. */
static void update(void* state, const ControllerInput* in, ControllerOutput* out)
{
    State* s = state;
    s->seconds_running += in->dt;

    const double KD = 0.15;      /* gimbal radians per rad/s of rotation */

    /* The signs are right: positive gimbal pushes the rotation negative. */
    out->gimbal_pitch = KD * in->gyro_pitch;
    out->gimbal_yaw   = KD * in->gyro_yaw;

    /* Shows up as columns debug0..debug3 in the CSV log. */
    out->debug[0] = s->seconds_running;
    out->debug[1] = out->gimbal_pitch / s->max_angle;   /* 1 = at the limit */
}

const Controller my_controller = {
    .name = "mine",
    .description = "YOUR controller, src/controllers/my_controller.c",
    .state_size = sizeof(State),
    .init = init,
    .update = update,
};
