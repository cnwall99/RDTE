/* none.c - the gimbal stays centered. Shows what the rocket does by itself. */
#include "controller.h"

static void update(void* state, const ControllerInput* in, ControllerOutput* out)
{
    (void)state; (void)in; (void)out;     /* out is already all zeros */
}

const Controller no_controller = {
    .name = "none",
    .description = "gimbal stays centered, for comparison",
    .update = update,
};
