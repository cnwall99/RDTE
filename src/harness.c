/* harness.c - flies tests and judges them. You should not need to edit this
 * to write a test (tests.c) or a controller (controllers/my_controller.c). */
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "harness.h"
#include "rocket.h"

#define DEG 0.017453292519943295
#define MAX_FLIGHT_TIME 60.0        /* s after ignition */
#define DEFAULT_IGNITION 1.0
#define DEFAULT_MAX_TILT 10.0
#define DEFAULT_MISS 0.5
#define DEFAULT_TOUCHDOWN 1.0

/* The random part of one flight. All zero for an ordinary test. */
typedef struct {
    double misalign_pitch_deg, misalign_yaw_deg;
    double wind_x, wind_y;
    double tilt_x_deg, tilt_y_deg;
    double com_y_mm, com_z_mm;
    double thrust_factor, lag_factor;
    double gyro_bias_dps[3], roll_nm;
} Draw;

/* What happened in one flight */
typedef struct {
    const char* broken;             /* not NULL: no valid result, and why */
    double tilt_max_deg, tilt_rms_deg, saturation_s, travel_deg, drift_m, apogee_m, rail_exit_mps;
    int landings;
    double miss_m, touchdown_mps, hop_height_m;     /* the worst of all landings */
} Flight;

static double or_default(double value, double normal) { return value != 0 ? value : normal; }

/* ---------- random draws ---------- */
static uint64_t random_bits(uint64_t* state)            /* splitmix64 */
{
    uint64_t z = (*state += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

static double random_uniform(uint64_t* state)           /* strictly inside (0,1) */
{
    return ((double)(random_bits(state) >> 12) + 0.5) / 4503599627370496.0;
}

static double random_normal(uint64_t* state)            /* sigma 1, within +-3 */
{
    for (;;) {
        double a = random_uniform(state), b = random_uniform(state);
        double x = sqrt(-2 * log(a)) * cos(6.283185307179586 * b);
        if (fabs(x) <= 3) return x;
    }
}

static Draw draw_conditions(const Test* t, uint32_t seed)
{
    Draw d = { .thrust_factor = 1, .lag_factor = 1 };
    if (t->flights <= 1) return d;

    /* Everything is drawn every time, in a fixed order, so changing one spread
       does not reshuffle the others. */
    const Spread* s = &t->spread;
    uint64_t r = seed;
    d.misalign_pitch_deg = s->misalign_deg * random_normal(&r);
    d.misalign_yaw_deg   = s->misalign_deg * random_normal(&r);
    d.wind_x             = s->wind_mps * random_normal(&r);
    d.wind_y             = s->wind_mps * random_normal(&r);
    d.tilt_x_deg         = s->launch_tilt_deg * random_normal(&r);
    d.tilt_y_deg         = s->launch_tilt_deg * random_normal(&r);
    d.com_y_mm           = s->com_offset_mm * random_normal(&r);
    d.com_z_mm           = s->com_offset_mm * random_normal(&r);
    d.thrust_factor      = 1 + s->thrust_percent / 100 * random_normal(&r);
    d.lag_factor         = 1 + s->servo_lag_percent / 100 * random_normal(&r);
    d.gyro_bias_dps[0]   = s->gyro_bias_dps * random_normal(&r);
    d.roll_nm            = s->roll_disturbance_nm * random_normal(&r);
    d.gyro_bias_dps[1]   = s->gyro_bias_dps * random_normal(&r);
    d.gyro_bias_dps[2]   = s->gyro_bias_dps * random_normal(&r);
    if (d.lag_factor < 0) d.lag_factor = 0;
    return d;
}

/* ---------- setting up a flight ---------- */
static double motor_impulse(const PhysicsConfig* k)
{
    double sum = 0;
    for (size_t i = 1; i < k->curve_len; i++)
        sum += 0.5 * (k->curve[i].thrust + k->curve[i-1].thrust)
                   * (k->curve[i].t - k->curve[i-1].t);
    return sum;
}

/* Puts the test's conditions into the simulation. NULL on success. */
static const char* set_up(const char* cat, const Test* t, const Draw* d, uint32_t seed)
{
    PhysicsConfig cfg = t->vehicle ? t->vehicle() : rocket;

    double lean = t->launch_tilt_deg, toward = t->launch_azimuth_deg * DEG;
    double lean_x = lean * cos(toward) + d->tilt_x_deg;
    double lean_y = lean * sin(toward) + d->tilt_y_deg;
    cfg.launch_tilt    = hypot(lean_x, lean_y) * DEG;
    cfg.launch_azimuth = cfg.launch_tilt > 0 ? atan2(lean_y, lean_x) : 0;

    cfg.thrust_scale = or_default(t->thrust_scale, or_default(cfg.thrust_scale, 1)) * d->thrust_factor;
    cfg.com_offset_y += (t->com_offset_y_mm + d->com_y_mm) / 1000;
    cfg.com_offset_z += (t->com_offset_z_mm + d->com_z_mm) / 1000;
    const double* bias = t->gyro_bias_dps;
    bool own_bias = bias[0] != 0 || bias[1] != 0 || bias[2] != 0;
    for (int i = 0; i < 3; i++)
        cfg.gyro_bias[i] = (own_bias ? bias[i] * DEG : cfg.gyro_bias[i]) + d->gyro_bias_dps[i] * DEG;
    cfg.gyro_noise = or_default(t->gyro_noise_dps * DEG, cfg.gyro_noise);
    cfg.max_tilt_to_pass = or_default(t->limits.max_tilt_deg, DEFAULT_MAX_TILT) * DEG;
    if (t->setup) t->setup(&cfg);

    if (physics_init(cat, &cfg) != 0) return "physics_init rejected the rocket or the test's values";

    const SimVars* v = physics_vars();
    rocket_set_vars(v);
    *v->ignition_time     = or_default(t->ignition_time_s, DEFAULT_IGNITION);
    *v->misalign_pitch    = (t->misalign_pitch_deg + d->misalign_pitch_deg) * DEG;
    *v->misalign_yaw      = (t->misalign_yaw_deg + d->misalign_yaw_deg) * DEG;
    *v->wind_x            = t->wind_x_mps + d->wind_x;
    *v->wind_y            = t->wind_y_mps + d->wind_y;
    *v->wind_ref_height   = t->wind_ref_height_m;
    *v->gust_sigma        = t->gust_mps;
    *v->gust_length       = t->gust_length_m;
    *v->roll_disturbance  = t->roll_disturbance_nm + d->roll_nm;
    *v->gimbal_lag        = or_default(t->servo_lag_s, *v->gimbal_lag) * d->lag_factor;
    *v->gimbal_slew_rate  = or_default(t->servo_slew_dps * DEG, *v->gimbal_slew_rate);
    *v->cmd_delay         = or_default(t->servo_delay_s, *v->cmd_delay);
    *v->gimbal_backlash   = or_default(t->servo_backlash_deg * DEG, *v->gimbal_backlash);
    *v->gimbal_max_angle  = or_default(t->gimbal_max_deg * DEG, *v->gimbal_max_angle);

    uint64_t mix = ~(uint64_t)seed;      /* noise unrelated to the draws above */
    *v->random_seed = (uint32_t)random_bits(&mix) | 1;

    /* physics_init has checked its own config; these come from rocket_set_vars */
    const double vars[] = { *v->ctrl_period, *v->cmd_delay, *v->gimbal_max_angle, *v->gimbal_slew_rate,
        *v->gimbal_lag, *v->gimbal_backlash, *v->gimbal_resolution, *v->drag_coeff, *v->normal_coeff,
        *v->ref_area, *v->cop_position, *v->air_density, *v->gravity, *v->ignition_time };
    for (size_t i = 0; i < sizeof vars / sizeof *vars; i++)
        if (!isfinite(vars[i]) || vars[i] < 0) return "rocket_set_vars in rocket.c set a negative or NaN value";
    if (*v->ctrl_period < *v->sim_dt) return "ctrl_period is shorter than sim_dt";
    if (*v->cmd_delay > 4095 * *v->sim_dt) return "the servo delay is longer than physics.c can simulate";
    return NULL;
}

/* ---------- the controller side ---------- */

/* From rocket.c, not from the test: a controller does not know its rocket is
   having a bad day. The test's gimbal limit is the exception, it is a design
   choice rather than an error. */
static VehicleInfo vehicle_info(const SimVars* v, const Test* t)
{
    PhysicsConfig k = t->vehicle ? t->vehicle() : rocket;
    return (VehicleInfo){
        .control_period = *v->ctrl_period,
        .gimbal_max     = *v->gimbal_max_angle,
        .gimbal_arm     = k.gimbal_position - k.com_full,
        .inertia        = k.inertia_trans_full,
        .thrust_average = k.engine_max_thrust > 0 ? k.engine_max_thrust
                        : motor_impulse(&k) / k.curve[k.curve_len - 1].t,
        .mass           = k.dry_mass + k.propellant_mass,
        .gravity        = *v->gravity,
        .engine_max_thrust   = k.engine_max_thrust,
        .engine_min_throttle = k.engine_min_throttle,
        .stops = t->stop_count ? t->stops : NULL,
        .stop_count = t->stop_count,
    };
}

/* The only place simulator values cross over to flight software. */
static ControllerInput read_sensors(const SimVars* v, double last_time,
                                    uint32_t* imu_seen, uint32_t* baro_seen,
                                    uint32_t* nav_seen)
{
    ControllerInput in = {
        .time = *v->sim_time,
        .dt   = *v->sim_time - last_time,
        .imu_new  = *v->imu_seq != *imu_seen,
        .accel_x = *v->imu_accel_x, .accel_y = *v->imu_accel_y, .accel_z = *v->imu_accel_z,
        .gyro_roll = *v->imu_gyro_x, .gyro_pitch = *v->imu_gyro_y, .gyro_yaw = *v->imu_gyro_z,
        .baro_new = *v->baro_seq != *baro_seen,
        .baro_altitude = *v->baro_altitude,
        .nav_new = *v->nav_seq != *nav_seen,
        .nav_x = *v->nav_x, .nav_y = *v->nav_y, .nav_z = *v->nav_z,
        .nav_vx = *v->nav_vx, .nav_vy = *v->nav_vy, .nav_vz = *v->nav_vz,
    };
    *nav_seen  = *v->nav_seq;
    *imu_seen  = *v->imu_seq;
    *baro_seen = *v->baro_seq;
    return in;
}

/* ---------- CSV log, one row per control tick ---------- */
static void log_header(FILE* f)
{
    fprintf(f, "time_s,altitude_m,x_m,y_m,vertical_speed_mps,tilt_deg,"
               "roll_rate_dps,pitch_rate_dps,yaw_rate_dps,"
               "cmd_pitch_deg,cmd_yaw_deg,gimbal_pitch_deg,gimbal_yaw_deg,"
               "thrust_n,wind_x_mps,wind_y_mps,"
               "gyro_roll_dps,gyro_pitch_dps,gyro_yaw_dps,"
               "accel_x_mps2,accel_y_mps2,accel_z_mps2,baro_m,on_rail,"
               "quat_w,quat_x,quat_y,quat_z,speed_mps,airspeed_mps,angle_of_attack_deg,"
               "mass_kg,propellant_kg,gimbal_max_deg,misalign_pitch_deg,misalign_yaw_deg,"
               "throttle_cmd,throttle,on_ground,stop,stop_x_m,stop_y_m");
    for (int i = 0; i < CONTROLLER_DEBUG; i++) fprintf(f, ",debug%d", i);
    fputc('\n', f);
}

static void log_row(FILE* f, const SimVars* v, const ControllerOutput* out, const Test* t, int landings)
{
    fprintf(f, "%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,", *v->sim_time,
            *v->pos_z, *v->pos_x, *v->pos_y, *v->vel_z, *v->tilt_angle / DEG);
    fprintf(f, "%.3f,%.3f,%.3f,", *v->rate_roll / DEG, *v->rate_pitch / DEG, *v->rate_yaw / DEG);
    fprintf(f, "%.3f,%.3f,%.3f,%.3f,", *v->gimbal_cmd_pitch / DEG, *v->gimbal_cmd_yaw / DEG,
            *v->gimbal_act_pitch / DEG, *v->gimbal_act_yaw / DEG);
    fprintf(f, "%.3f,%.3f,%.3f,", *v->thrust, *v->wind_now_x, *v->wind_now_y);
    fprintf(f, "%.3f,%.3f,%.3f,", *v->imu_gyro_x / DEG, *v->imu_gyro_y / DEG, *v->imu_gyro_z / DEG);
    fprintf(f, "%.3f,%.3f,%.3f,%.3f,%d", *v->imu_accel_x, *v->imu_accel_y, *v->imu_accel_z,
            *v->baro_altitude, *v->on_rail);
    fprintf(f, ",%.6f,%.6f,%.6f,%.6f,", *v->quat_w, *v->quat_x, *v->quat_y, *v->quat_z);
    fprintf(f, "%.3f,%.3f,%.3f,",
            sqrt(*v->vel_x * *v->vel_x + *v->vel_y * *v->vel_y + *v->vel_z * *v->vel_z), *v->airspeed,
            acos(cos(*v->angle_of_attack) * cos(*v->sideslip)) / DEG);   /* total, pitch and yaw */
    fprintf(f, "%.4f,%.4f,%.3f,%.3f,%.3f", *v->mass_total, *v->mass_propellant,
            *v->gimbal_max_angle / DEG, *v->misalign_pitch / DEG, *v->misalign_yaw / DEG);
    /* the stop it is heading for, counted from 1; 0 = this test has none */
    int next = landings < t->stop_count ? landings : t->stop_count - 1;
    Stop stop = next >= 0 ? t->stops[next] : (Stop){0};
    fprintf(f, ",%.3f,%.3f,%d,%d,%.3f,%.3f", *v->throttle_cmd, *v->throttle_act, *v->on_ground,
            next + 1, stop.x, stop.y);
    for (int i = 0; i < CONTROLLER_DEBUG; i++) fprintf(f, ",%.6g", out->debug[i]);
    fputc('\n', f);
}

/* ---------- hops ---------- */
#define STILL_TIME 0.3              /* s standing with the engine off, at most rocking a little = landed */
#define MIN_HOP 0.3                 /* m; less than this is not a hop */
#define TIPPED_OVER 45.0            /* deg */

typedef struct { double peak, sink, still_since, done_at; bool was_down; } Hop;

/* Watches for landings, one call per step. False once the last one is over. */
static bool watch_hops(const SimVars* v, const Test* t, Hop* h, Flight* f)
{
    double now = *v->sim_time;
    bool down = *v->on_ground;
    if (*v->tilt_angle > TIPPED_OVER * DEG) f->broken = "tipped over";
    if (*v->pos_z > h->peak) h->peak = *v->pos_z;
    if (h->peak >= MIN_HOP && down && !h->was_down) h->sink = fmax(h->sink, -*v->vel_z);
    h->was_down = down;

    double speed = sqrt(*v->vel_x * *v->vel_x + *v->vel_y * *v->vel_y + *v->vel_z * *v->vel_z);
    if (!down || *v->thrust > 0 || speed > 0.1) h->still_since = now;
    if (h->peak >= MIN_HOP && now - h->still_since >= STILL_TIME && f->landings < t->stop_count) {
        Stop s = t->stops[f->landings];
        f->miss_m        = fmax(f->miss_m, hypot(*v->pos_x - s.x, *v->pos_y - s.y));
        f->touchdown_mps = fmax(f->touchdown_mps, h->sink);
        f->hop_height_m  = f->landings ? fmin(f->hop_height_m, h->peak) : h->peak;
        f->landings++;
        h->peak = h->sink = 0;
        h->done_at = now;
    }
    return f->landings < t->stop_count || now < h->done_at + 1;    /* it must also stay there */
}

/* ---------- one flight ---------- */
static Flight fly(const char* cat, const Test* t, const Controller* c, uint32_t seed, FILE* log)
{
    Flight f = {0};
    Draw draw = draw_conditions(t, seed);
    if ((f.broken = set_up(cat, t, &draw, seed))) return f;
    const SimVars* v = physics_vars();

    void* state = calloc(1, c->state_size ? c->state_size : 1);
    if (!state) { f.broken = "out of memory"; return f; }
    VehicleInfo info = vehicle_info(v, t);
    if (c->init) c->init(state, &info);
    if (log) log_header(log);

    uint32_t imu_seen = 0, baro_seen = 0, nav_seen = 0;
    Hop hop = { .was_down = true };
    bool hops = t->stop_count > 0;
    double last_time = -*v->ctrl_period;
    double end_time = *v->ignition_time + MAX_FLIGHT_TIME;
    long tick = 0;
    bool running = true, was_on_rail = *v->on_rail;

    while (running && !f.broken) {
        if (t->every_step) t->every_step(v);

        /* tick * period, not a running sum, so the timing cannot drift */
        if (*v->sim_time + 0.5 * *v->sim_dt >= (double)tick * *v->ctrl_period) {
            ControllerInput in = read_sensors(v, last_time, &imu_seen, &baro_seen, &nav_seen);
            ControllerOutput out = {0};
            c->update(state, &in, &out);
            if (!isfinite(out.gimbal_pitch) || !isfinite(out.gimbal_yaw)
                || !isfinite(out.throttle)) {
                f.broken = "the controller returned NaN or infinity";
                break;
            }
            *v->gimbal_cmd_pitch = out.gimbal_pitch;
            *v->gimbal_cmd_yaw   = out.gimbal_yaw;
            *v->throttle_cmd     = out.throttle;
            if (log) log_row(log, v, &out, t, f.landings);
            last_time = in.time;
            tick++;
        }

        double was_pitch = *v->gimbal_act_pitch, was_yaw = *v->gimbal_act_yaw;
        running = physics_step();
        if (!*v->on_rail && *v->motor_burning)
            f.travel_deg += (fabs(*v->gimbal_act_pitch - was_pitch) + fabs(*v->gimbal_act_yaw - was_yaw)) / DEG;

        if (was_on_rail && !*v->on_rail) {
            was_on_rail = false;
            f.rail_exit_mps = sqrt(*v->vel_x * *v->vel_x + *v->vel_y * *v->vel_y
                                 + *v->vel_z * *v->vel_z);
        }
        f.apogee_m = fmax(f.apogee_m, *v->pos_z);
        if (hops && !watch_hops(v, t, &hop, &f)) running = false;
        if (!isfinite(*v->pos_z) || !isfinite(*v->tilt_angle))
            f.broken = "the simulation blew up (NaN)";
        else if (running && !(*v->sim_time <= end_time))
            f.broken = hops ? "did not land on every stop within the time limit"
                            : "no apogee within the time limit";
    }
    free(state);

    if (!f.broken && was_on_rail)             f.broken = "never left the rail";
    else if (!f.broken && !hops && !*v->apogee_reached) f.broken = "the simulation stopped before apogee";

    f.tilt_max_deg = *v->tilt_max / DEG;
    f.tilt_rms_deg = *v->tilt_rms / DEG;
    f.saturation_s = *v->time_saturated;
    f.drift_m      = *v->lateral_drift;
    if (!hops) f.apogee_m = *v->pos_z;
    return f;
}

/* ---------- judging a flight ---------- */
typedef struct { const char *name, *unit; double actual, limit; bool is_minimum; } Check;
#define CHECKS 11

static void list_checks(const Limits* l, const Flight* f, Check out[CHECKS])
{
    bool hopped = f->landings > 0;
    Check all[CHECKS] = {
        { "max tilt",        "deg", f->tilt_max_deg,  or_default(l->max_tilt_deg, DEFAULT_MAX_TILT), false },
        { "RMS tilt",        "deg", f->tilt_rms_deg,  l->max_tilt_rms_deg,  false },
        { "time at gimbal limit", "s", f->saturation_s, l->max_saturation_s, false },
        { "gimbal travel",   "deg", f->travel_deg,   l->max_gimbal_travel_deg, false },
        { "drift",           "m",   f->drift_m,       l->max_drift_m,       false },
        { "apogee",          "m",   f->apogee_m,      l->min_apogee_m,      true  },
        { "apogee",          "m",   f->apogee_m,      l->max_apogee_m,      false },
        { "rail exit speed", "m/s", f->rail_exit_mps, l->min_rail_exit_mps, true  },
        { "worst landing miss", "m", f->miss_m, hopped ? or_default(l->max_landing_miss_m, DEFAULT_MISS) : 0, false },
        { "hardest touchdown", "m/s", f->touchdown_mps, hopped ? or_default(l->max_touchdown_mps, DEFAULT_TOUCHDOWN) : 0, false },
        { "lowest hop",      "m",   f->hop_height_m,  l->min_hop_height_m,  true  },
    };
    memcpy(out, all, sizeof all);
}

static bool violated(const Check* k)
{
    if (k->limit == 0) return false;                    /* not checked */
    bool good = k->is_minimum ? k->actual >= k->limit : k->actual <= k->limit;
    return !good;                                       /* so that NaN counts as bad */
}

/* How close to (or past) its limits a flight came: above 1 = failed. */
static double badness(const Limits* l, const Flight* f)
{
    if (f->broken) return INFINITY;
    Check k[CHECKS];
    double worst = 0;
    list_checks(l, f, k);
    for (int i = 0; i < CHECKS; i++) {
        if (k[i].limit == 0) continue;
        double ratio = k[i].is_minimum ? k[i].limit / fmax(k[i].actual, 1e-9)
                                       : k[i].actual / k[i].limit;
        worst = fmax(worst, ratio);
    }
    return worst;
}

static bool flight_ok(const Limits* l, const Flight* f)
{
    if (f->broken) return false;
    Check k[CHECKS];
    list_checks(l, f, k);
    for (int i = 0; i < CHECKS; i++)
        if (violated(&k[i])) return false;
    return true;
}

/* ---------- printing ---------- */
static void print_flight(const Limits* l, const Flight* f)
{
    if (f->broken) {
        printf("      BROKEN FLIGHT: %s\n", f->broken);
        if (f->landings) printf("      landings before that: %d\n", f->landings);
        return;
    }
    printf("      tilt max %.1f / rms %.1f deg, at gimbal limit %.2f s, gimbal travel %.0f deg,\n      ",
           f->tilt_max_deg, f->tilt_rms_deg, f->saturation_s, f->travel_deg);
    if (!f->landings) printf("rail exit %.1f m/s, ", f->rail_exit_mps);
    printf("%s %.1f m, drift %.1f m\n", f->landings ? "highest" : "apogee", f->apogee_m, f->drift_m);
    if (f->landings)
        printf("      %d landings: worst miss %.2f m, hardest touchdown %.2f m/s, lowest hop %.1f m\n",
               f->landings, f->miss_m, f->touchdown_mps, f->hop_height_m);

    Check k[CHECKS];
    list_checks(l, f, k);
    for (int i = 0; i < CHECKS; i++)
        if (violated(&k[i]))
            printf("      LIMIT BROKEN: %s was %.2f %s, must be %s %.2f %s\n", k[i].name,
                   k[i].actual, k[i].unit, k[i].is_minimum ? "at least" : "at most",
                   k[i].limit, k[i].unit);
}

static void print_draw(const Draw* d)
{
    printf("      random part of this flight: motor crooked %+.2f/%+.2f deg, wind %+.1f/%+.1f m/s,\n"
           "        rail lean %+.1f/%+.1f deg, com offset %+.1f/%+.1f mm, thrust x%.2f, "
           "servo lag x%.2f,\n        gyro bias %+.2f/%+.2f/%+.2f deg/s, roll torque %+.4f N*m\n",
           d->misalign_pitch_deg, d->misalign_yaw_deg, d->wind_x, d->wind_y,
           d->tilt_x_deg, d->tilt_y_deg, d->com_y_mm, d->com_z_mm,
           d->thrust_factor, d->lag_factor,
           d->gyro_bias_dps[0], d->gyro_bias_dps[1], d->gyro_bias_dps[2], d->roll_nm);
}

static void print_title(const char* verdict, const Test* t, const Controller* c)
{
    printf("%-5s %s  [%s]\n      %s\n", verdict, t->name, c->name, t->purpose);
    if (c->cheats)
        printf("      WARNING: this controller CHEATS (reads the true attitude). Not a valid result.\n");
}

/* ---------- running a test ---------- */
#define PATH_SIZE 256

/* Leaves the file name in `path`. False if it could not be written. */
static bool fly_with_log(const char* cat, const Test* t, const Controller* c, uint32_t seed,
                         Flight* result, char path[PATH_SIZE])
{
    mkdir("build", 0777);
    mkdir("build/logs", 0777);
    snprintf(path, PATH_SIZE, "build/logs/%s__%s.csv", t->name, c->name);
    FILE* log = fopen(path, "w");
    if (!log) { perror(path); return false; }
    *result = fly(cat, t, c, seed, log);
    bool ok = !ferror(log);
    if (fclose(log) != 0) ok = false;
    if (!ok) fprintf(stderr, "could not write %s\n", path);
    return ok;
}

static Verdict run_monte_carlo(const char* cat, const Test* t, const Controller* c,
                               bool want_log, uint32_t first_seed)
{
    int passed = 0, broken = 0;
    uint32_t worst_seed = first_seed;
    double worst_badness = -1;
    Flight worst = {0};

    for (int i = 0; i < t->flights; i++) {
        uint32_t seed = first_seed + (uint32_t)i;
        Flight f = fly(cat, t, c, seed, NULL);
        if (flight_ok(&t->limits, &f)) passed++;
        if (f.broken) broken++;
        double b = badness(&t->limits, &f);
        if (b > worst_badness) { worst_badness = b; worst = f; worst_seed = seed; }
    }

    double percent = 100.0 * passed / t->flights;
    double needed  = or_default(t->min_pass_percent, 100);
    bool enough = percent >= needed;
    Verdict verdict = t->should_fail ? (!enough && !broken ? TEST_FAILED_AS_EXPECTED : TEST_FAILED)
                                     : (enough ? TEST_PASSED : TEST_FAILED);

    print_title(verdict == TEST_PASSED ? "PASS" : verdict == TEST_FAILED ? "FAIL" : "XFAIL", t, c);
    printf("      %d of %d flights passed (%.1f%%), need %s%.1f%%", passed, t->flights, percent,
           t->should_fail ? "fewer than " : "", needed);
    if (broken) printf(", %d broken", broken);
    printf("\n      worst flight, seed %u:\n", worst_seed);
    print_flight(&t->limits, &worst);
    printf("      fly it again: ./build/sim --seed %u --log --controller %s %s\n",
           worst_seed, c->name, t->name);
    if (want_log) {
        char path[PATH_SIZE];
        if (!fly_with_log(cat, t, c, worst_seed, &worst, path)) return TEST_FAILED;
        printf("      log of that flight: %s\n", path);
    }
    return verdict;
}

/* A mistake in the test itself must not look like a flight result.
   Returns what is wrong, or NULL. */
static const char* find_mistake(const Test* t)
{
    static char text[96];
    const Spread* s = &t->spread;
    const Limits* l = &t->limits;
#define FIELD(owner, name) { #name, owner->name }
    const struct { const char* name; double value; } not_negative[] = {
        FIELD(t, wind_ref_height_m), FIELD(t, gust_mps), FIELD(t, gust_length_m),
        FIELD(t, thrust_scale), FIELD(t, servo_lag_s), FIELD(t, servo_slew_dps),
        FIELD(t, servo_delay_s), FIELD(t, servo_backlash_deg), FIELD(t, gimbal_max_deg),
        FIELD(t, gyro_noise_dps), FIELD(t, ignition_time_s), FIELD(t, min_pass_percent),
        FIELD(l, max_tilt_deg), FIELD(l, max_tilt_rms_deg), FIELD(l, max_saturation_s),
        FIELD(l, max_gimbal_travel_deg), FIELD(l, max_drift_m), FIELD(l, min_apogee_m),
        FIELD(l, max_apogee_m), FIELD(l, min_rail_exit_mps),
        FIELD(l, max_landing_miss_m), FIELD(l, max_touchdown_mps), FIELD(l, min_hop_height_m),
        FIELD(s, misalign_deg), FIELD(s, wind_mps), FIELD(s, launch_tilt_deg),
        FIELD(s, com_offset_mm), FIELD(s, thrust_percent), FIELD(s, servo_lag_percent),
        FIELD(s, gyro_bias_dps), FIELD(s, roll_disturbance_nm),
    }, finite[] = {
        FIELD(t, misalign_pitch_deg), FIELD(t, misalign_yaw_deg), FIELD(t, com_offset_y_mm),
        FIELD(t, com_offset_z_mm), FIELD(t, wind_x_mps), FIELD(t, wind_y_mps),
        FIELD(t, launch_tilt_deg), FIELD(t, launch_azimuth_deg), FIELD(t, roll_disturbance_nm),
        FIELD(t, gyro_bias_dps[0]), FIELD(t, gyro_bias_dps[1]), FIELD(t, gyro_bias_dps[2]),
    };
#undef FIELD
    for (size_t i = 0; i < sizeof not_negative / sizeof *not_negative; i++)
        if (!isfinite(not_negative[i].value) || not_negative[i].value < 0) {
            snprintf(text, sizeof text, "%s must be a number, 0 or more", not_negative[i].name);
            return text;
        }
    for (size_t i = 0; i < sizeof finite / sizeof *finite; i++)
        if (!isfinite(finite[i].value)) {
            snprintf(text, sizeof text, "%s is not a number", finite[i].name);
            return text;
        }

    if (t->stop_count < 0 || t->stop_count > MAX_STOPS) return "stop_count must be from 0 to 8";
    for (int i = 0; i < MAX_STOPS; i++) {
        if (!isfinite(t->stops[i].x) || !isfinite(t->stops[i].y)) return "a stop is not a number";
        if (i >= t->stop_count && (t->stops[i].x != 0 || t->stops[i].y != 0))
            return "there are more .stops than .stop_count says";
    }
    bool can_land = t->vehicle && t->vehicle().leg_radius > 0 && t->vehicle().engine_max_thrust > 0;
    if (t->stop_count > 0 && !can_land) return "stops need .vehicle = hopper";
    if (t->stop_count == 0 && can_land) return "a vehicle that lands needs .stops and .stop_count";
    if (t->stop_count == 0 && (l->max_landing_miss_m > 0 || l->max_touchdown_mps > 0 || l->min_hop_height_m > 0))
        return "landing limits do nothing without .stops";

    bool spread = s->misalign_deg > 0 || s->wind_mps > 0 || s->launch_tilt_deg > 0
               || s->com_offset_mm > 0 || s->thrust_percent > 0 || s->servo_lag_percent > 0
               || s->gyro_bias_dps > 0 || s->roll_disturbance_nm > 0;
    if (t->flights < 0)                     return "flights is negative";
    if (t->flights <= 1 && spread)          return "spread does nothing without .flights = 2 or more";
    if (t->flights <= 1 && t->min_pass_percent > 0)
        return "min_pass_percent does nothing without .flights = 2 or more";
    if (t->min_pass_percent > 100)          return "min_pass_percent must be from 0 to 100";
    if (t->should_fail && !t->controller)   return "should_fail needs a fixed .controller";
    return NULL;
}

Verdict run_test(const char* cat, const Test* t, const RunOptions* o)
{
    const Controller* c = t->controller ? t->controller
                        : o->controller ? o->controller : &reference_controller;
    uint32_t seed = o->seed ? o->seed : t->seed ? t->seed : 1;

    const char* mistake = find_mistake(t);
    if (mistake) {
        print_title("FAIL", t, c);
        printf("      MISTAKE IN THE TEST: %s\n", mistake);
        return TEST_FAILED;
    }

    if (t->flights > 1 && !o->seed)
        return run_monte_carlo(cat, t, c, o->log, seed);

    Flight f;
    char path[PATH_SIZE];
    if (!o->log) f = fly(cat, t, c, seed, NULL);
    else if (!fly_with_log(cat, t, c, seed, &f, path)) {
        print_title("FAIL", t, c);
        return TEST_FAILED;
    }

    bool ok = flight_ok(&t->limits, &f);
    if (!f.broken) *physics_vars()->test_passed = ok;   /* for anyone watching the cat */

    /* should_fail on a Monte Carlo test is about the pass rate, not one flight */
    bool should_fail = t->should_fail && t->flights <= 1;
    Verdict verdict = should_fail ? (!ok && !f.broken ? TEST_FAILED_AS_EXPECTED : TEST_FAILED)
                                  : (ok ? TEST_PASSED : TEST_FAILED);

    print_title(verdict == TEST_PASSED ? "PASS" : verdict == TEST_FAILED ? "FAIL" : "XFAIL", t, c);
    if (t->flights > 1) {
        Draw d = draw_conditions(t, seed);
        printf("      one flight of a Monte Carlo test, seed %u\n", seed);
        print_draw(&d);
    }
    print_flight(&t->limits, &f);
    if (o->log) printf("      log: %s\n", path);
    if (should_fail && !f.broken)
        printf(verdict == TEST_FAILED_AS_EXPECTED
               ? "      This was expected: the test shows the problem is real.\n"
               : "      This test expects a limit to be broken, and none was.\n");
    return verdict;
}
