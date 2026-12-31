#include <math.h>
#include <string.h>
#include "physics.h"

#define PI 3.14159265358979323846
#define DELAY_SLOTS 4096     /* longest cmd_delay is 4095 steps */
#define SHEAR_EXP (1.0/7.0)  /* power-law wind profile, open flat ground */
#define SHEAR_MIN_H 0.5      /* m; keeps some wind on the pad */
#define CROSSFLOW_CD 1.1     /* cylinder side-on; OpenRocket's body-lift K */
#define GUST_DT 0.01         /* s between gust updates, so runs match at any smaller sim_dt */
#define GUST_LENGTH 50.0     /* m; about the MIL-F-8785C low-altitude Lu, Lv at 7 m height */

/* Feet: spring, damper and friction. Stiffness follows from the vehicle's weight */
#define LEG_SAG 0.003        /* m the legs give under the full weight */
#define LEG_DAMPING 0.7      /* fraction of critical */
#define LEG_FRICTION 0.6
#define LEG_SLIP 0.1         /* m/s; friction builds up to full below this speed */

static SimVars v;
static PhysicsConfig c;

/* internal state */
static bool ready, started;
static double total_impulse;                  /* of the unscaled curve */
static double motor_angle[2];                 /* actuator before backlash */
static double gimbal_rate[2];
static double delay_buf[DELAY_SLOTS][3];      /* pitch, yaw, throttle */
static double rail_axis[3];
static double gust[3], next_gust, last_gust;
static double engine_thrust, propellant_used, step_start;    /* throttled engine only */
static double next_imu, next_baro, next_nav, tilt_sq_sum, flight_time;
static uint64_t sensor_rng, gust_rng;         /* separate, so gusts don't change sensor noise */

typedef struct { double p[3], vel[3], q[4], w[3]; } State;          /* 13 doubles */
_Static_assert(sizeof(State) == 13 * sizeof(double), "no padding");
typedef struct {
    double thrust;
    double mass, com, ix, iy, iz;
    double jet_damping;                       /* N*m per rad/s, pitch and yaw */
} Vehicle;

const SimVars* physics_vars(void) { return &v; }

/* ---------- cat access ---------- */
static void* bind(const char* cat, const char* name, TYPES type)
{
    Row* rows = (Row*)cat;
    for (size_t i = 0; i < CAT_SIZE_MB / sizeof(Row) && rows[i].varName[0]; i++)
        if (strcmp(rows[i].varName, name) == 0) {
            if (rows[i].type != type) return NULL;
            memset(&rows[i].value, 0, sizeof rows[i].value);
            return &rows[i].value;
        }
    return createVariableReturnPointer(cat, name, type);
}

/* ---------- math helpers ---------- */
static double clamp(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

static double uniform(uint64_t* s)       /* (0,1), splitmix64: any seed is a good seed */
{
    uint64_t z = (*s += 0x9E3779B97F4A7C15u);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9u;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBu;
    return ((double)((z ^ (z >> 31)) >> 12) + 0.5) / 4503599627370496.0;   /* 2^52 */
}

static double gauss(uint64_t* s, double sigma)
{
    double a = uniform(s), b = uniform(s);
    return sigma * sqrt(-2.0 * log(a)) * cos(2.0 * PI * b);
}

/* body -> world */
static void rotate(const double q[4], const double a[3], double out[3])
{
    double w = q[0], x = q[1], y = q[2], z = q[3];
    out[0] = (1-2*(y*y+z*z))*a[0] + 2*(x*y-w*z)*a[1]   + 2*(x*z+w*y)*a[2];
    out[1] = 2*(x*y+w*z)*a[0]     + (1-2*(x*x+z*z))*a[1] + 2*(y*z-w*x)*a[2];
    out[2] = 2*(x*z-w*y)*a[0]     + 2*(y*z+w*x)*a[1]   + (1-2*(x*x+y*y))*a[2];
}

/* world -> body */
static void unrotate(const double q[4], const double a[3], double out[3])
{
    double conj[4] = { q[0], -q[1], -q[2], -q[3] };
    rotate(conj, a, out);
}

static double dot(const double a[3], const double b[3])
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static void add_cross(const double a[3], const double b[3], double out[3])   /* out += a x b */
{
    out[0] += a[1]*b[2] - a[2]*b[1];
    out[1] += a[2]*b[0] - a[0]*b[2];
    out[2] += a[0]*b[1] - a[1]*b[0];
}

/* ---------- models ---------- */
/* Unscaled curve: thrust, and impulse delivered so far, t seconds after ignition */
static double curve_at(double t, double* impulse)
{
    double sum = 0;
    *impulse = 0;
    if (t < 0) return 0;
    for (size_t i = 1; i < c.curve_len; i++) {
        const ThrustPoint *a = &c.curve[i-1], *b = &c.curve[i];
        if (t < b->t) {
            double F = a->thrust + (b->thrust - a->thrust) * (t - a->t) / (b->t - a->t);
            *impulse = sum + 0.5 * (a->thrust + F) * (t - a->t);
            return F;
        }
        sum += 0.5 * (a->thrust + b->thrust) * (b->t - a->t);
    }
    *impulse = sum;
    return 0;
}

/* Propellant burns in proportion to impulse delivered */
static Vehicle vehicle_at(double t)
{
    double F, f, burn;                        /* thrust, propellant left (0 to 1), -df/dt */
    if (c.engine_max_thrust > 0) {
        double flow = engine_thrust / c.exhaust_speed;       /* constant over a step */
        F = engine_thrust;
        f = clamp(1 - (propellant_used + flow * (t - step_start)) / c.propellant_mass, 0, 1);
        burn = flow / c.propellant_mass;
    } else {
        double used;
        F = curve_at(t - *v.ignition_time, &used);
        f = clamp(1.0 - used / total_impulse, 0, 1);
        burn = F / total_impulse;
    }
    double d_trans = c.inertia_trans_full - c.inertia_trans_empty;
    Vehicle m;
    m.thrust = F * (c.engine_max_thrust <= 0 && c.thrust_scale > 0 ? c.thrust_scale : 1);
    m.mass = c.dry_mass + f * c.propellant_mass;
    m.com  = c.com_empty + f * (c.com_full - c.com_empty);
    m.ix   = c.inertia_roll_empty  + f * (c.inertia_roll_full - c.inertia_roll_empty);
    m.iy   = c.inertia_trans_empty + f * d_trans;
    m.iz   = m.iy;

    /* exhaust carries off mdot*L^2*rate; the lost inertia gives back dI/dt*rate.
       Roll is left out: it needs the grain and nozzle radii and is a few %/s */
    double L = c.gimbal_position - m.com;
    m.jet_damping = burn * (c.propellant_mass * L*L - d_trans);
    return m;
}

static double air_density_at(double z)   /* ISA troposphere, relative to the pad */
{
    return *v.air_density * pow(clamp(1 - 2.25577e-5 * z, 0.75, 1.1), 4.2559);
}

static void wind_at(double z, double out[3])
{
    double k = 1, ref = *v.wind_ref_height;
    if (ref > 0) k = pow((z > SHEAR_MIN_H ? z : SHEAR_MIN_H) / ref, SHEAR_EXP);
    out[0] = k * *v.wind_x + gust[0];
    out[1] = k * *v.wind_y + gust[1];
    out[2] =     *v.wind_z + gust[2];
}

/* First-order (Dryden longitudinal form) on every axis, frozen field swept at
   the airspeed. Exact discretization: rms does not depend on the update rate. */
static void update_gust(double t)
{
    if (t + 1e-9 < next_gust) return;
    double sigma = *v.gust_sigma > 0 ? *v.gust_sigma : 0;
    double len = *v.gust_length > 0 ? *v.gust_length : GUST_LENGTH;
    double speed = *v.airspeed > 1 ? *v.airspeed : 1;
    double keep = started ? exp(-speed * (t - last_gust) / len) : 0;
    for (int i = 0; i < 3; i++)
        gust[i] = keep * gust[i] + gauss(&gust_rng, sigma * sqrt(1 - keep*keep));
    last_gust = t;
    next_gust = (floor(t / GUST_DT + 1e-6) + 1) * GUST_DT;
}

/* Pushes of the ground on the feet: adds to F (world) and M (body). True if touching */
static bool ground_contact(const State* s, const Vehicle* m, double F[3], double M[3])
{
    double weight = (c.dry_mass + c.propellant_mass) * *v.gravity;
    double k = weight / LEG_SAG / 4;                               /* N/m per foot */
    double damper = 2 * LEG_DAMPING * sqrt(4 * k * weight / *v.gravity) / 4;
    double ground = LEG_SAG - (c.leg_position - c.com_full);       /* so z = 0 is at rest */
    bool touching = false;

    for (int i = 0; i < 4; i++) {
        double angle = (i + 0.5) * PI / 2;
        double foot[3] = { m->com - c.leg_position, c.leg_radius * cos(angle), c.leg_radius * sin(angle) };
        double at[3], spin[3] = { 0, 0, 0 }, vel[3];
        rotate(s->q, foot, at);
        double depth = ground - (s->p[2] + at[2]);
        if (depth <= 0) continue;
        add_cross(s->w, foot, spin);
        rotate(s->q, spin, vel);
        for (int j = 0; j < 3; j++) vel[j] += s->vel[j];

        double push = fmax(k * depth - damper * vel[2], 0);        /* the ground never pulls */
        double grip = LEG_FRICTION * push / fmax(hypot(vel[0], vel[1]), LEG_SLIP);
        double f_world[3] = { -grip * vel[0], -grip * vel[1], push }, f_body[3];
        unrotate(s->q, f_world, f_body);
        add_cross(foot, f_body, M);
        for (int j = 0; j < 3; j++) F[j] += f_world[j];
        touching = true;
    }
    return touching;
}

static State derivative(const State* s, double t, bool rail)
{
    State d;
    Vehicle m = vehicle_at(t);
    double p = s->w[0], q = s->w[1], rr = s->w[2];

    /* thrust, body frame. Arms run from the CoM to where each force acts */
    double T  = m.thrust;
    double dp = *v.gimbal_act_pitch + *v.misalign_pitch;
    double dy = *v.gimbal_act_yaw   + *v.misalign_yaw;
    double F[3] = { T*cos(dp)*cos(dy), T*cos(dp)*sin(dy), -T*sin(dp) };
    double M[3] = { *v.roll_disturbance, -m.jet_damping * q, -m.jet_damping * rr };
    double arm[3] = { m.com - c.gimbal_position, -c.com_offset_y, -c.com_offset_z };
    add_cross(arm, F, M);

    /* aerodynamics: attached flow, linear in sin(alpha), plus optional crossflow
       drag. With crossflow on, the attached part fades as cos(alpha) */
    double wind[3], rel_w[3], r[3];
    wind_at(s->p[2], wind);
    for (int i = 0; i < 3; i++) rel_w[i] = s->vel[i] - wind[i];
    unrotate(s->q, rel_w, r);
    double V = sqrt(dot(r, r)), side = hypot(r[1], r[2]);
    double half_rho = 0.5 * air_density_at(s->p[2]);
    double A = *v.ref_area;
    double kn = half_rho * A * *v.normal_coeff * (c.crossflow_area > 0 ? fabs(r[0]) : V);
    double kc = half_rho * CROSSFLOW_CD * c.crossflow_area * side;
    double Fn[3] = { -half_rho * A * *v.drag_coeff * V * r[0], -kn*r[1], -kn*r[2] };
    double Fc[3] = { 0, -kc*r[1], -kc*r[2] };
    arm[0] = m.com - *v.cop_position;
    add_cross(arm, Fn, M);
    arm[0] = m.com - c.crossflow_position;
    add_cross(arm, Fc, M);
    for (int i = 0; i < 3; i++) F[i] += Fn[i] + Fc[i];

    double damp = half_rho * V * A * (4 * A / PI) / 2;     /* rho V^2/2 * A * d * d/(2V) */
    M[0] -= damp * c.roll_damping_coeff  * p;
    M[1] -= damp * c.pitch_damping_coeff * q;
    M[2] -= damp * c.pitch_damping_coeff * rr;

    double a[3];
    rotate(s->q, F, a);
    if (c.leg_radius > 0) *v.on_ground = ground_contact(s, &m, a, M);
    for (int i = 0; i < 3; i++) a[i] /= m.mass;
    a[2] -= *v.gravity;

    d.w[0] = (M[0] - (m.iz - m.iy)*q*rr) / m.ix;
    d.w[1] = (M[1] - (m.ix - m.iz)*rr*p) / m.iy;
    d.w[2] = (M[2] - (m.iy - m.ix)*p*q)  / m.iz;

    if (rail) {                              /* motion only along the rail */
        double along = dot(a, rail_axis), travel = dot(s->p, rail_axis);
        if (travel <= 0 && along < 0) along = 0;       /* resting on the pad */
        for (int i = 0; i < 3; i++) { a[i] = along * rail_axis[i]; d.w[i] = 0; }
    }

    for (int i = 0; i < 3; i++) { d.p[i] = s->vel[i]; d.vel[i] = a[i]; }

    double w = s->q[0], x = s->q[1], y = s->q[2], z = s->q[3];
    d.q[0] = 0.5*(-x*p - y*q - z*rr);
    d.q[1] = 0.5*( w*p + y*rr - z*q);
    d.q[2] = 0.5*( w*q - x*rr + z*p);
    d.q[3] = 0.5*( w*rr + x*q - y*p);
    return d;
}

static State add(const State* s, const State* d, double h)
{
    State out;
    const double *a = (const double*)s, *b = (const double*)d;
    double *o = (double*)&out;
    for (int i = 0; i < 13; i++) o[i] = a[i] + h * b[i];
    return out;
}

static void actuator(int axis, double cmd, double dt, double* out)
{
    double lim = *v.gimbal_max_angle, res = *v.gimbal_resolution;
    double target = clamp(isfinite(cmd) ? cmd : 0, -lim, lim);
    if (res > 0) target = clamp(round(target / res) * res, -lim, lim);

    double lag = *v.gimbal_lag, before = *out;
    double step = (target - motor_angle[axis]) * (lag > 0 ? 1 - exp(-dt / lag) : 1);
    double max_step = *v.gimbal_slew_rate * dt;
    motor_angle[axis] += clamp(step, -max_step, max_step);

    double half = *v.gimbal_backlash / 2;     /* output moves once slack is taken up */
    *out = clamp(*out, motor_angle[axis] - half, motor_angle[axis] + half);
    *out = clamp(*out, -lim, lim);

    gimbal_rate[axis] = (*out - before) / dt;
}

static void engine(double cmd, double dt)
{
    double full = c.engine_max_thrust * (c.thrust_scale > 0 ? c.thrust_scale : 1);
    double throttle = isfinite(cmd) ? fmin(cmd, 1) : 0;
    if (throttle <= 0 || throttle < c.engine_min_throttle) throttle = 0;
    if (propellant_used >= c.propellant_mass) throttle = engine_thrust = 0;
    engine_thrust += (throttle * full - engine_thrust) * (c.engine_lag > 0 ? 1 - exp(-dt / c.engine_lag) : 1);
    if (throttle == 0 && engine_thrust < 0.01 * full) engine_thrust = 0;       /* fully off */
    *v.throttle_act = engine_thrust / full;
}

/* Within 1% of the largest angle the servo can be told to hold */
static bool at_limit(int axis)
{
    double lim = *v.gimbal_max_angle, res = *v.gimbal_resolution;
    double top = res > 0 ? fmin(round(lim / res) * res, lim) : lim;
    return top > 0 && fabs(motor_angle[axis]) >= 0.99 * top;
}

static double measure(double truth, double bias, double noise, double range, double res)
{
    double x = truth + bias + gauss(&sensor_rng, noise);
    if (res > 0) x = round(x / res) * res;
    return range > 0 ? clamp(x, -range, range) : x;
}

static void sensors(double t, const double q[4])
{
    if (t + 1e-9 >= next_imu) {
        double f_w[3] = { *v.acc_x, *v.acc_y, *v.acc_z + *v.gravity }, f[3];
        double w[3] = { *v.rate_roll, *v.rate_pitch, *v.rate_yaw };
        double al[3] = { *v.angacc_roll, *v.angacc_pitch, *v.angacc_yaw };
        unrotate(q, f_w, f);                  /* specific force: +g along the nose at rest */
        if (c.imu_position > 0) {             /* + al x r + w x (w x r) */
            double r[3] = { *v.com_position - c.imu_position, -c.com_offset_y, -c.com_offset_z };
            double wr[3] = { 0, 0, 0 };
            add_cross(w, r, wr);
            add_cross(al, r, f);
            add_cross(w, wr, f);
        }
        double* accel[3] = { v.imu_accel_x, v.imu_accel_y, v.imu_accel_z };
        double* gyro[3]  = { v.imu_gyro_x, v.imu_gyro_y, v.imu_gyro_z };
        for (int i = 0; i < 3; i++)
            *accel[i] = measure(f[i], c.accel_bias[i], c.accel_noise, c.accel_range, c.accel_resolution);
        for (int i = 0; i < 3; i++)
            *gyro[i] = measure(w[i], c.gyro_bias[i], c.gyro_noise, c.gyro_range, c.gyro_resolution);
        *v.imu_valid = true;
        (*v.imu_seq)++;
        next_imu += c.imu_period;
    }
    if (t + 1e-9 >= next_baro) {
        *v.baro_altitude = *v.pos_z + gauss(&sensor_rng, c.baro_noise);
        *v.baro_valid = true;
        (*v.baro_seq)++;
        next_baro += c.baro_period;
    }
    if (c.nav_period > 0 && t + 1e-9 >= next_nav) {
        *v.nav_x  = *v.pos_x + gauss(&sensor_rng, c.nav_noise);
        *v.nav_y  = *v.pos_y + gauss(&sensor_rng, c.nav_noise);
        *v.nav_z  = *v.pos_z + gauss(&sensor_rng, c.nav_noise);
        *v.nav_vx = *v.vel_x + gauss(&sensor_rng, c.nav_speed_noise);
        *v.nav_vy = *v.vel_y + gauss(&sensor_rng, c.nav_speed_noise);
        *v.nav_vz = *v.vel_z + gauss(&sensor_rng, c.nav_speed_noise);
        (*v.nav_seq)++;
        next_nav += c.nav_period;
    }
}

/* ---------- public ---------- */
static bool config_ok(const PhysicsConfig* k)
{
    const double positive[] = {
        k->dry_mass, k->inertia_roll_full, k->inertia_roll_empty,
        k->inertia_trans_full, k->inertia_trans_empty, k->imu_period, k->baro_period };
    const double not_negative[] = {
        k->propellant_mass, k->com_full, k->com_empty, k->gimbal_position, k->rail_length,
        k->accel_noise, k->gyro_noise, k->baro_noise, k->max_tilt_to_pass, k->thrust_scale,
        k->imu_position, k->accel_range, k->gyro_range, k->accel_resolution, k->gyro_resolution,
        k->pitch_damping_coeff, k->roll_damping_coeff, k->crossflow_area, k->crossflow_position,
        k->gimbal_inertia, k->engine_max_thrust, k->engine_min_throttle, k->engine_lag,
        k->exhaust_speed, k->leg_radius, k->leg_position,
        k->nav_period, k->nav_noise, k->nav_speed_noise };
    const double any[] = {
        k->accel_bias[0], k->accel_bias[1], k->accel_bias[2],
        k->gyro_bias[0], k->gyro_bias[1], k->gyro_bias[2], k->launch_tilt, k->launch_azimuth,
        k->com_offset_y, k->com_offset_z };

    for (size_t i = 0; i < sizeof positive / sizeof *positive; i++)
        if (!isfinite(positive[i]) || positive[i] <= 0) return false;
    for (size_t i = 0; i < sizeof not_negative / sizeof *not_negative; i++)
        if (!isfinite(not_negative[i]) || not_negative[i] < 0) return false;
    for (size_t i = 0; i < sizeof any / sizeof *any; i++)
        if (!isfinite(any[i])) return false;
    if (fabs(k->launch_tilt) >= PI/2) return false;

    if (k->engine_max_thrust > 0 && !(k->exhaust_speed > 0 && k->propellant_mass > 0)) return false;
    if (k->engine_min_throttle > 1) return false;
    if (k->leg_radius > 0 && k->leg_position <= fmax(k->com_full, k->com_empty)) return false;

    if (!k->curve || k->curve_len < 2 || k->curve[0].t != 0) return false;
    for (size_t i = 0; i < k->curve_len; i++) {
        if (!isfinite(k->curve[i].t) || !isfinite(k->curve[i].thrust)) return false;
        if (k->curve[i].thrust < 0) return false;
        if (i > 0 && k->curve[i].t <= k->curve[i-1].t) return false;
    }
    return true;
}

int physics_init(const char* cat, const PhysicsConfig* cfg)
{
    ready = started = false;
    if (!cat || !cfg || !config_ok(cfg)) return -1;
    c = *cfg;

#define SIM_BIND(n, ctype, tag) if (!(v.n = bind(cat, #n, tag))) return -1;
    SIM_VARS(SIM_BIND)
#undef SIM_BIND

    total_impulse = 0;
    for (size_t i = 1; i < c.curve_len; i++)
        total_impulse += 0.5 * (c.curve[i].thrust + c.curve[i-1].thrust)
                             * (c.curve[i].t - c.curve[i-1].t);
    if (!isfinite(total_impulse) || total_impulse <= 0) return -1;

    engine_thrust = propellant_used = step_start = next_nav = 0;
    next_imu = next_baro = next_gust = last_gust = tilt_sq_sum = flight_time = 0;
    memset(motor_angle, 0, sizeof motor_angle);
    memset(gimbal_rate, 0, sizeof gimbal_rate);
    memset(gust, 0, sizeof gust);
    memset(delay_buf, 0, sizeof delay_buf);

    /* defaults: change these after init to run other scenarios */
    *v.sim_dt = 0.001;          *v.ctrl_period = 0.01;    *v.cmd_delay = 0.005;
    *v.ignition_time = 0.5;
    /* nose straight up, then leaned by launch_tilt toward launch_azimuth */
    double h = sqrt(0.5), ct = cos(c.launch_tilt / 2), st = sin(c.launch_tilt / 2);
    double tx = -st * sin(c.launch_azimuth), ty = st * cos(c.launch_azimuth);
    *v.quat_w = h * (ct + ty);  *v.quat_x = h * tx;
    *v.quat_y = h * (ty - ct);  *v.quat_z = -h * tx;
    *v.tilt_angle = fabs(c.launch_tilt);
    *v.gravity = 9.80665;       *v.air_density = 1.225;
    *v.gimbal_max_angle = 5 * PI/180;
    *v.gimbal_slew_rate = 200 * PI/180;
    *v.gimbal_lag = 0.02;
    *v.gimbal_backlash = 0.2 * PI/180;
    *v.gimbal_resolution = 0.1 * PI/180;
    *v.drag_coeff = 0.6;        *v.normal_coeff = 8.0;
    *v.ref_area = 0.0045;       *v.cop_position = 0.55;
    *v.gust_length = GUST_LENGTH;
    *v.random_seed = 12345;

    Vehicle m = vehicle_at(0);
    *v.mass_total = m.mass;     *v.mass_propellant = c.propellant_mass;
    *v.com_position = m.com;    *v.gimbal_to_com = c.gimbal_position - m.com;
    *v.inertia_roll = m.ix;     *v.inertia_pitch = m.iy;  *v.inertia_yaw = m.iz;
    *v.on_rail = c.leg_radius <= 0;
    *v.on_ground = c.leg_radius > 0;

    ready = true;
    return 0;
}

bool physics_step(void)
{
    if (!ready) return false;
    double dt = *v.sim_dt, t = *v.sim_time;
    if (!(dt > 0) || !isfinite(dt)) return false;

    State s = { { *v.pos_x, *v.pos_y, *v.pos_z }, { *v.vel_x, *v.vel_y, *v.vel_z },
                { *v.quat_w, *v.quat_x, *v.quat_y, *v.quat_z },
                { *v.rate_roll, *v.rate_pitch, *v.rate_yaw } };
    bool rail = *v.on_rail;

    if (!started) {              /* now, so settings changed after init count */
        const double nose[3] = { 1, 0, 0 };
        rotate(s.q, nose, rail_axis);
        sensor_rng = *v.random_seed;
        gust_rng = *v.random_seed ^ 0x5DEECE66D0000000u;
    }
    update_gust(t);
    started = true;

    /* command delay line, then actuators */
    uint32_t n = *v.step_count;
    delay_buf[n % DELAY_SLOTS][0] = *v.gimbal_cmd_pitch;
    delay_buf[n % DELAY_SLOTS][1] = *v.gimbal_cmd_yaw;
    delay_buf[n % DELAY_SLOTS][2] = *v.throttle_cmd;
    double slots = fmin(fmax(round(*v.cmd_delay / dt), 0), DELAY_SLOTS - 1);   /* NaN -> 0 */
    uint32_t back = (uint32_t)slots;
    double cmd_p = 0, cmd_y = 0, cmd_t = 0;
    if (n >= back) {
        cmd_p = delay_buf[(n - back) % DELAY_SLOTS][0];
        cmd_y = delay_buf[(n - back) % DELAY_SLOTS][1];
        cmd_t = delay_buf[(n - back) % DELAY_SLOTS][2];
    }
    double rate_was[2] = { gimbal_rate[0], gimbal_rate[1] };
    actuator(0, cmd_p, dt, v.gimbal_act_pitch);
    actuator(1, cmd_y, dt, v.gimbal_act_yaw);
    step_start = t;
    if (c.engine_max_thrust > 0) engine(cmd_t, dt);

    /* tail-wags-dog: spinning the motor up one way kicks the body the other way.
       Applied as an impulse, so it is not in angacc or the accelerometer */
    if (rail) {
        s.w[0] = s.w[1] = s.w[2] = 0;
    } else {
        Vehicle m = vehicle_at(t);
        s.w[1] -= c.gimbal_inertia / m.iy * (gimbal_rate[0] - rate_was[0]);
        s.w[2] -= c.gimbal_inertia / m.iz * (gimbal_rate[1] - rate_was[1]);
    }

    /* RK4. Gimbal angle and gust are held over the step */
    State k1 = derivative(&s,  t,        rail);  State s2 = add(&s, &k1, dt/2);
    State k2 = derivative(&s2, t + dt/2, rail);  State s3 = add(&s, &k2, dt/2);
    State k3 = derivative(&s3, t + dt/2, rail);  State s4 = add(&s, &k3, dt);
    State k4 = derivative(&s4, t + dt,   rail);

    State out = add(&s, &k1, dt/6);
    out = add(&out, &k2, dt/3);
    out = add(&out, &k3, dt/3);
    out = add(&out, &k4, dt/6);

    double norm = sqrt(out.q[0]*out.q[0] + out.q[1]*out.q[1] + out.q[2]*out.q[2] + out.q[3]*out.q[3]);
    for (int i = 0; i < 4; i++) out.q[i] /= norm;

    t += dt;

    if (rail) {                  /* slid back down onto the pad: stop there */
        double travel = dot(out.p, rail_axis);
        if (travel <= 0)
            for (int i = 0; i < 3; i++) { out.p[i] -= travel * rail_axis[i]; out.vel[i] = 0; }
    }

    if (c.engine_max_thrust > 0) {
        propellant_used += engine_thrust / c.exhaust_speed * dt;
        step_start = t;
    }

    /* write truth back */
    State end = derivative(&out, t, rail);
    *v.sim_time = t;            (*v.step_count)++;
    *v.pos_x = out.p[0];        *v.pos_y = out.p[1];        *v.pos_z = out.p[2];
    *v.vel_x = out.vel[0];      *v.vel_y = out.vel[1];      *v.vel_z = out.vel[2];
    *v.acc_x = end.vel[0];      *v.acc_y = end.vel[1];      *v.acc_z = end.vel[2];
    *v.quat_w = out.q[0];       *v.quat_x = out.q[1];
    *v.quat_y = out.q[2];       *v.quat_z = out.q[3];
    *v.rate_roll = out.w[0];    *v.rate_pitch = out.w[1];   *v.rate_yaw = out.w[2];
    *v.angacc_roll = end.w[0];  *v.angacc_pitch = end.w[1]; *v.angacc_yaw = end.w[2];

    Vehicle m = vehicle_at(t);
    *v.mass_total = m.mass;
    *v.mass_propellant = m.mass - c.dry_mass;
    *v.com_position = m.com;    *v.gimbal_to_com = c.gimbal_position - m.com;
    *v.inertia_roll = m.ix;     *v.inertia_pitch = m.iy;    *v.inertia_yaw = m.iz;

    double since = t - *v.ignition_time;
    *v.thrust = m.thrust;
    *v.motor_burning = *v.thrust > 0;
    *v.burnout = c.engine_max_thrust > 0 ? propellant_used >= c.propellant_mass
                                         : since >= c.curve[c.curve_len-1].t;

    double wind[3], r[3];
    wind_at(out.p[2], wind);
    *v.wind_now_x = wind[0];    *v.wind_now_y = wind[1];    *v.wind_now_z = wind[2];
    double rel_w[3] = { out.vel[0] - wind[0], out.vel[1] - wind[1], out.vel[2] - wind[2] };
    unrotate(out.q, rel_w, r);
    *v.airspeed = sqrt(dot(r, r));
    bool moving = *v.airspeed > 1.0;
    *v.angle_of_attack = moving ? atan2(r[2], r[0]) : 0;
    *v.sideslip = moving ? asin(clamp(r[1] / *v.airspeed, -1, 1)) : 0;

    double travel = dot(out.p, rail_axis);
    if (*v.on_rail && travel > 0 && travel >= c.rail_length) *v.on_rail = false;

    sensors(t, out.q);

    /* results */
    double nose_b[3] = { 1, 0, 0 }, nose_w[3];
    rotate(out.q, nose_b, nose_w);
    *v.tilt_angle = acos(clamp(nose_w[2], -1, 1));
    *v.lateral_drift = hypot(out.p[0], out.p[1]);
    if (!*v.on_rail && *v.motor_burning) {   /* gimbal only has control while thrusting */
        flight_time += dt;
        tilt_sq_sum += *v.tilt_angle * *v.tilt_angle * dt;
        *v.tilt_rms = sqrt(tilt_sq_sum / flight_time);
        if (*v.tilt_angle > *v.tilt_max) *v.tilt_max = *v.tilt_angle;
        if (at_limit(0) || at_limit(1))
            *v.time_saturated += dt;
    }

    for (int i = 0; i < 13; i++)              /* diverged: stop, never a pass */
        if (!isfinite(((const double*)&out)[i])) return false;
    if (c.leg_radius > 0) return true;        /* can land and fly again: the caller decides */
    if (!*v.on_rail && *v.vel_z <= 0) {
        *v.apogee_reached = true;
        *v.test_passed = *v.tilt_max <= c.max_tilt_to_pass;
        return false;
    }
    return !(*v.on_rail && *v.burnout);       /* never left the rail */
}
