/* hop.c - lands on each stop in turn, for the hopper vehicle (test three-hops).
 *
 * Every tick, from the outside in:
 *   1. plan       where should I be now? A smooth path: up, across, down.
 *   2. position   how hard, and which way, must I push to be there?
 *   3. attitude   lean the nose that way, using the gimbal.
 * The throttle supplies how hard, the lean supplies which way.
 */
#include <math.h>
#include "controller.h"

typedef enum { STANDING, FLYING } Phase;
typedef struct { double x, y, z; } Vec;

typedef struct {
    VehicleInfo car;
    double authority;            /* rad/s^2 per radian of gimbal, per newton of thrust */

    /* attitude: the world axes as seen from the body, from the gyro */
    Vec    east, north, up;
    double bias_sum[3], bias[3], accel_sum[3];
    int    samples;

    Phase  phase;
    double phase_start;
    int    next_stop;
    Vec    pos, speed;           /* best estimate: meters from the pad, m/s */
    Vec    from;                 /* where this hop began */
    Vec    push;                 /* learned correction, m/s^2: wind, crooked motor, weight */
} State;

/* ---- how it flies ---- */
static const double PAD_TIME = 1.5;       /* s standing still before each hop */
static const double HEIGHT = 2.5;         /* m */
static const double UP_TIME = 2.0, DOWN_TIME = 2.5;
static const double FINAL_HEIGHT = 0.3;   /* m, from here on sink slowly... */
static const double FINAL_SPEED = 0.3;    /* m/s ...until the ground stops us */
static const double CROSS_SPEED = 0.9;    /* m/s, average. A 3 m hop then needs 9 deg of lean */
static const double MAX_LEAN = 0.25;      /* rad */

static const double POSITION_SPEED = 1.3; /* rad/s: attitude must be several times */
static const double ATTITUDE_SPEED = 8.0; /* faster, since position works through it */
static const double HEIGHT_SPEED = 3.0;   /* the throttle acts directly: can be quicker */

static double dot(Vec a, Vec b)   { return a.x*b.x + a.y*b.y + a.z*b.z; }
static Vec    cross(Vec a, Vec b) { return (Vec){ a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x }; }
static Vec    scale(Vec a, double k) { return (Vec){ a.x*k, a.y*k, a.z*k }; }
static Vec    unit(Vec a)         { return scale(a, 1 / sqrt(dot(a, a))); }
static double clamp(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

/* Goes from 0 to 1 while t goes from 0 to T, starting and ending at rest.
   p, v, a: position, speed, acceleration */
static void glide(double t, double T, double* p, double* v, double* a)
{
    double s = clamp(t / T, 0, 1);
    *p = s*s*s * (10 - 15*s + 6*s*s);
    *v = 30 * s*s * (1 - s)*(1 - s) / T;
    *a = 60 * s * (1 - s) * (1 - 2*s) / (T*T);
}

static void init(void* state, const VehicleInfo* vehicle)
{
    State* s = state;
    s->car = *vehicle;
    s->authority = vehicle->gimbal_arm / vehicle->inertia;
}

/* Standing still: learn the gyro bias, and the first time also which way is up.
   Assumes the rocket was set down with body y toward world +y. */
static void stand(State* s, const ControllerInput* in)
{
    if (!in->imu_new) return;
    double gyro[3]  = { in->gyro_roll, in->gyro_pitch, in->gyro_yaw };
    double accel[3] = { in->accel_x, in->accel_y, in->accel_z };
    s->samples++;
    for (int i = 0; i < 3; i++) {
        s->bias_sum[i]  += gyro[i];
        s->accel_sum[i] += accel[i];
        s->bias[i] = s->bias_sum[i] / s->samples;
    }
    s->up    = unit((Vec){ s->accel_sum[0], s->accel_sum[1], s->accel_sum[2] });
    s->east  = unit(cross((Vec){ 0, 1, 0 }, s->up));
    s->north = cross(s->up, s->east);
}

/* When the body turns, the world appears to turn the other way */
static void track_attitude(State* s, const ControllerInput* in, Vec rate)
{
    s->up    = unit((Vec){ s->up.x + cross(s->up, rate).x * in->dt,
                           s->up.y + cross(s->up, rate).y * in->dt,
                           s->up.z + cross(s->up, rate).z * in->dt });
    Vec turn = cross(s->east, rate);
    Vec east = { s->east.x + turn.x * in->dt, s->east.y + turn.y * in->dt, s->east.z + turn.z * in->dt };
    s->north = unit(cross(s->up, east));
    s->east  = cross(s->north, s->up);
}

/* Where am I, and how fast? The position sensor is right on average but noisy, the
   accelerometer is smooth but drifts away. So follow the accelerometer and let each
   position sample pull the answer a little. Feeding the raw samples to the gimbal
   makes it shake. */
static void track_position(State* s, const ControllerInput* in)
{
    Vec feel = { in->accel_x, in->accel_y, in->accel_z };
    s->speed.x += dot(feel, s->east) * in->dt;
    s->speed.y += dot(feel, s->north) * in->dt;
    s->speed.z += (dot(feel, s->up) - s->car.gravity) * in->dt;
    s->pos.x += s->speed.x * in->dt;
    s->pos.y += s->speed.y * in->dt;
    s->pos.z += s->speed.z * in->dt;
    if (!in->nav_new) return;
    const double PULL = 0.08;
    s->pos.x += PULL * (in->nav_x - s->pos.x);  s->speed.x += PULL * (in->nav_vx - s->speed.x);
    s->pos.y += PULL * (in->nav_y - s->pos.y);  s->speed.y += PULL * (in->nav_vy - s->speed.y);
    s->pos.z += PULL * (in->nav_z - s->pos.z);  s->speed.z += PULL * (in->nav_vz - s->speed.z);
}

static void update(void* state, const ControllerInput* in, ControllerOutput* out)
{
    State* s = state;
    double waited = in->time - s->phase_start;
    out->debug[0] = s->next_stop + 1;

    if (s->phase == STANDING && s->next_stop == 0) stand(s, in);
    Vec rate = { in->gyro_roll - s->bias[0], in->gyro_pitch - s->bias[1], in->gyro_yaw - s->bias[2] };
    if (s->phase == FLYING || s->next_stop > 0) track_attitude(s, in, rate);
    if (s->samples > 0) track_position(s, in);

    if (s->phase == STANDING) {
        if (waited < PAD_TIME || s->next_stop >= s->car.stop_count) return;      /* engine off */
        s->phase = FLYING;
        s->phase_start = in->time;
        s->from = s->pos;
        waited = 0;
    }

    /* 1. plan */
    Stop to = s->car.stops[s->next_stop];
    double dx = to.x - s->from.x, dy = to.y - s->from.y;
    double cross_start = 0.4 * UP_TIME;
    double cross_time  = fmax(hypot(dx, dy) / CROSS_SPEED, UP_TIME);
    double down_start  = fmax(cross_start + cross_time - 0.5 * DOWN_TIME, UP_TIME);
    double p, v, a;
    glide(waited - cross_start, cross_time, &p, &v, &a);
    Vec want = { s->from.x + p*dx, s->from.y + p*dy, 0 }, want_v = { v*dx, v*dy, 0 }, want_a = { a*dx, a*dy, 0 };
    if (waited < down_start) {
        glide(waited, UP_TIME, &p, &v, &a);
        want.z = p*HEIGHT;  want_v.z = v*HEIGHT;  want_a.z = a*HEIGHT;
    } else {
        double drop = HEIGHT - FINAL_HEIGHT, late = waited - down_start - DOWN_TIME;
        glide(waited - down_start, DOWN_TIME, &p, &v, &a);
        want.z = HEIGHT - p*drop;  want_v.z = -v*drop;  want_a.z = -a*drop;
        if (late > 0) { want.z -= FINAL_SPEED * late;  want_v.z = -FINAL_SPEED; }

        /* near the ground, the plan is below it and we no longer sink: landed */
        if (late > 0 && s->pos.z < 0.08 && want.z < s->pos.z - 0.1 && fabs(s->speed.z) < 0.15) {
            s->phase = STANDING;
            s->phase_start = in->time;
            s->next_stop++;
            return;                                                              /* engine off */
        }
    }

    /* 2. position: PID around the plan */
    const double W = POSITION_SPEED, H = HEIGHT_SPEED;
    Vec miss = { want.x - s->pos.x, want.y - s->pos.y, want.z - s->pos.z };
    if (waited > 0.5 && want.z > 0.1) {                 /* not while the ground holds us */
        s->push.x = clamp(s->push.x + 0.2*W*W*W * miss.x * in->dt, -1.5, 1.5);
        s->push.y = clamp(s->push.y + 0.2*W*W*W * miss.y * in->dt, -1.5, 1.5);
        s->push.z = clamp(s->push.z + 0.2*H*H*H * miss.z * in->dt, -3, 3);
    }
    Vec force = {                                       /* per kg */
        want_a.x + W*W*miss.x + 2*W*(want_v.x - s->speed.x) + s->push.x,
        want_a.y + W*W*miss.y + 2*W*(want_v.y - s->speed.y) + s->push.y,
        want_a.z + H*H*miss.z + 2*H*(want_v.z - s->speed.z) + s->push.z + s->car.gravity };
    force.z = fmax(force.z, 0.4 * s->car.gravity);
    double side = hypot(force.x, force.y), most = force.z * tan(MAX_LEAN);
    if (side > most) { force.x *= most / side;  force.y *= most / side; }

    /* the same force in body axes; the nose is body x */
    Vec f = { force.x*s->east.x + force.y*s->north.x + force.z*s->up.x,
              force.x*s->east.y + force.y*s->north.y + force.z*s->up.y,
              force.x*s->east.z + force.y*s->north.z + force.z*s->up.z };
    out->throttle = clamp(f.x * s->car.mass / s->car.engine_max_thrust, s->car.engine_min_throttle, 1);

    /* 3. attitude: turn the nose onto f. Positive gimbal turns the body negative */
    Vec aim = unit(f);
    const double A = ATTITUDE_SPEED;
    double power = s->authority * out->throttle * s->car.engine_max_thrust;
    out->gimbal_pitch = (A*A *  aim.z + 2*A*rate.y) / power;
    out->gimbal_yaw   = (A*A * -aim.y + 2*A*rate.z) / power;

    out->debug[1] = want.x;
    out->debug[2] = want.y;
    out->debug[3] = want.z;
}

const Controller hop_controller = {
    .name = "hop",
    .description = "flies the hopper vehicle to each stop and lands (needs a test with .stops)",
    .state_size = sizeof(State),
    .init = init,
    .update = update,
};
