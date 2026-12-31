/* registry.c - the list of controllers you can pick with --controller */
#include "controller.h"

const Controller* const all_controllers[] = {
    &my_controller,
    &reference_controller,
    &hop_controller,
    &no_controller,
    &cheating_controller,
    NULL
};
