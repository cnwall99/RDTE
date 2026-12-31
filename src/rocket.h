/* rocket.h - the vehicle being simulated. Edit the numbers in rocket.c. */
#ifndef ROCKET_H
#define ROCKET_H

#include "physics.h"

extern const PhysicsConfig rocket;

/* The same rocket with a throttled engine, legs and a position sensor: .vehicle = hopper */
PhysicsConfig hopper(void);

/* Aerodynamics and servo numbers. They live in the cat, so the harness calls
   this right after physics_init(). */
void rocket_set_vars(const SimVars* v);

#endif
