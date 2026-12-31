/* cheats_with_truth.c
 *
 *   ##########################################################
 *   #  THIS CONTROLLER CHEATS. DO NOT COPY IT AND NEVER FLY IT. #
 *   ##########################################################
 *
 * It reads the simulator's true attitude, which no real rocket can do. Its one
 * use: if your controller fails a test and this passes, the problem is your
 * attitude estimate. If this fails too, look at the gains or the hardware.
 */
#include "controller.h"
#include "physics.h"        /* <- the cheat. Real controllers never include this. */

static void update(void* state, const ControllerInput* in, ControllerOutput* out)
{
    (void)state; (void)in;
    const SimVars* v = physics_vars();
    const double KP = 0.6, KD = 0.15;

    double w = *v->quat_w, x = *v->quat_x, y = *v->quat_y, z = *v->quat_z;
    double up_y = 2 * (y*z + w*x);          /* both 0 when the nose is vertical */
    double up_z = 1 - 2 * (x*x + y*y);

    out->gimbal_pitch =  KP * up_z + KD * *v->rate_pitch;
    out->gimbal_yaw   = -KP * up_y + KD * *v->rate_yaw;
}

const Controller cheating_controller = {
    .name = "CHEATS-with-truth",
    .description = "DEBUG ONLY: reads the true attitude, impossible in flight",
    .update = update,
    .cheats = true,
};
