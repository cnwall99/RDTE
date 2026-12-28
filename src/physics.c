#include <math.h>
#include <string.h>
#include "physics.h"

#define PI 3.14159265358979323846
#define DELAY_SLOTS 4096

static SimVars v;
static PhysicsConfig c;

/* internal state */
static double impulse_used, total_impulse;
static double motor_angle[2];                 /* actuator before backlash */
static double delay_buf[DELAY_SLOTS][2];
static double rail_axis[3];
static double next_imu, next_baro, tilt_sq_sum, flight_time;
static uint32_t rng;

typedef struct { double p[3], vel[3], q[4], w[3]; } State;          /* 13 doubles */
_Static_assert(sizeof(State) == 13 * sizeof(double), "no padding");
typedef struct { double mass, com, ix, iy, iz; } Mass;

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

static double uniform(void)              /* (0,1), xorshift32 */
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return (rng + 0.5) / 4294967296.0;
}

static double gauss(double sigma)
{
    double a = uniform(), b = uniform();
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

/* ---------- models ---------- */
static double thrust_at(double t)        /* t = seconds since ignition */
{
    if (t < 0 || c.curve_len < 2 || t >= c.curve[c.curve_len-1].t) return 0;
    for (size_t i = 1; i < c.curve_len; i++)
        if (t < c.curve[i].t) {
            const ThrustPoint *a = &c.curve[i-1], *b = &c.curve[i];
            return a->thrust + (b->thrust - a->thrust) * (t - a->t) / (b->t - a->t);
        }
    return 0;
}

static Mass mass_now(void)
{
    double f = clamp(1.0 - impulse_used / total_impulse, 0, 1);   /* propellant left */
    Mass m;
    m.mass = c.dry_mass + f * c.propellant_mass;
    m.com  = c.com_empty + f * (c.com_full - c.com_empty);
    m.ix   = c.inertia_roll_empty  + f * (c.inertia_roll_full  - c.inertia_roll_empty);
    m.iy   = c.inertia_trans_empty + f * (c.inertia_trans_full - c.inertia_trans_empty);
    m.iz   = m.iy;
    return m;
}

static State derivative(const State* s, double t, const Mass* m, bool rail)
{
    State d;
    double T  = thrust_at(t - *v.ignition_time);
    double dp = *v.gimbal_act_pitch + *v.misalign_pitch;
    double dy = *v.gimbal_act_yaw   + *v.misalign_yaw;

    /* thrust force and moment, body frame */
    double F[3] = { T*cos(dp)*cos(dy), T*cos(dp)*sin(dy), -T*sin(dp) };
    double L = c.gimbal_position - m->com;
    double M[3] = { 0, L*F[2], -L*F[1] };

    /* aerodynamics */
    double rel_w[3] = { s->vel[0] - *v.wind_x, s->vel[1] - *v.wind_y, s->vel[2] - *v.wind_z };
    double r[3];
    unrotate(s->q, rel_w, r);
    double V = sqrt(r[0]*r[0] + r[1]*r[1] + r[2]*r[2]);
    if (V > 1e-3) {
        double QA = 0.5 * *v.air_density * V*V * *v.ref_area;
        double Fa[3] = { -QA * *v.drag_coeff * r[0]/V,   /* sign follows airflow */
                         -QA * *v.normal_coeff * r[1]/V,
                         -QA * *v.normal_coeff * r[2]/V };
        double x_cp = m->com - *v.cop_position;
        M[1] += -x_cp * Fa[2];
        M[2] +=  x_cp * Fa[1];
        for (int i = 0; i < 3; i++) F[i] += Fa[i];
    }

    double a[3];
    rotate(s->q, F, a);
    for (int i = 0; i < 3; i++) a[i] /= m->mass;
    a[2] -= *v.gravity;

    double p = s->w[0], q = s->w[1], rr = s->w[2];
    d.w[0] = (M[0] - (m->iz - m->iy)*q*rr) / m->ix;
    d.w[1] = (M[1] - (m->ix - m->iz)*rr*p) / m->iy;
    d.w[2] = (M[2] - (m->iy - m->ix)*p*q)  / m->iz;

    if (rail) {                              /* motion only along the rail */
        double along = a[0]*rail_axis[0] + a[1]*rail_axis[1] + a[2]*rail_axis[2];
        double travel = s->p[0]*rail_axis[0] + s->p[1]*rail_axis[1] + s->p[2]*rail_axis[2];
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
    if (res > 0) target = round(target / res) * res;

    double lag = *v.gimbal_lag > dt ? *v.gimbal_lag : dt;
    double step = (target - motor_angle[axis]) * (1 - exp(-dt / lag));
    double max_step = *v.gimbal_slew_rate * dt;
    motor_angle[axis] += clamp(step, -max_step, max_step);

    double half = *v.gimbal_backlash / 2;     /* output moves once slack is taken up */
    *out = clamp(*out, motor_angle[axis] - half, motor_angle[axis] + half);
    *out = clamp(*out, -lim, lim);
}

static void sensors(double t, const double q[4])
{
    if (t + 1e-9 >= next_imu) {
        double f_w[3] = { *v.acc_x, *v.acc_y, *v.acc_z + *v.gravity }, f[3];
        unrotate(q, f_w, f);
        *v.imu_accel_x = f[0] + c.accel_bias + gauss(c.accel_noise);
        *v.imu_accel_y = f[1] + c.accel_bias + gauss(c.accel_noise);
        *v.imu_accel_z = f[2] + c.accel_bias + gauss(c.accel_noise);
        *v.imu_gyro_x = *v.rate_roll  + c.gyro_bias + gauss(c.gyro_noise);
        *v.imu_gyro_y = *v.rate_pitch + c.gyro_bias + gauss(c.gyro_noise);
        *v.imu_gyro_z = *v.rate_yaw   + c.gyro_bias + gauss(c.gyro_noise);
        *v.imu_valid = true;
        (*v.imu_seq)++;
        next_imu += c.imu_period;
    }
    if (t + 1e-9 >= next_baro) {
        *v.baro_altitude = *v.pos_z + gauss(c.baro_noise);
        *v.baro_valid = true;
        (*v.baro_seq)++;
        next_baro += c.baro_period;
    }
}

/* ---------- public ---------- */
int physics_init(const char* cat, const PhysicsConfig* cfg)
{
    if (!cat || !cfg || cfg->curve_len < 2) return -1;
    c = *cfg;

#define SIM_BIND(n, ctype, tag) if (!(v.n = bind(cat, #n, tag))) return -1;
    SIM_VARS(SIM_BIND)
#undef SIM_BIND

    total_impulse = 0;
    for (size_t i = 1; i < c.curve_len; i++)
        total_impulse += 0.5 * (c.curve[i].thrust + c.curve[i-1].thrust)
                             * (c.curve[i].t - c.curve[i-1].t);
    if (total_impulse <= 0) return -1;

    impulse_used = next_imu = next_baro = tilt_sq_sum = flight_time = 0;
    motor_angle[0] = motor_angle[1] = 0;
    memset(delay_buf, 0, sizeof delay_buf);

    /* defaults: change these after init to run other scenarios */
    *v.sim_dt = 0.001;          *v.ctrl_period = 0.01;    *v.cmd_delay = 0.005;
    *v.ignition_time = 0.5;
    *v.quat_w = sqrt(0.5);      *v.quat_y = -sqrt(0.5);   /* nose straight up */
    *v.gravity = 9.80665;       *v.air_density = 1.225;
    *v.gimbal_max_angle = 5 * PI/180;
    *v.gimbal_slew_rate = 200 * PI/180;
    *v.gimbal_lag = 0.02;
    *v.gimbal_backlash = 0.2 * PI/180;
    *v.gimbal_resolution = 0.1 * PI/180;
    *v.drag_coeff = 0.6;        *v.normal_coeff = 8.0;
    *v.ref_area = 0.0045;       *v.cop_position = 0.55;
    *v.random_seed = 12345;

    Mass m = mass_now();
    *v.mass_total = m.mass;     *v.mass_propellant = c.propellant_mass;
    *v.com_position = m.com;    *v.gimbal_to_com = c.gimbal_position - m.com;
    *v.inertia_roll = m.ix;     *v.inertia_pitch = m.iy;  *v.inertia_yaw = m.iz;
    *v.on_rail = true;

    double q[4] = { *v.quat_w, 0, *v.quat_y, 0 }, nose[3] = { 1, 0, 0 };
    rotate(q, nose, rail_axis);
    rng = 0;                    /* seeded on first step */
    return 0;
}

bool physics_step(void)
{
    double dt = *v.sim_dt, t = *v.sim_time;
    if (dt <= 0) return false;
    if (rng == 0) rng = *v.random_seed ? *v.random_seed : 1;

    /* command delay line, then actuators */
    uint32_t n = *v.step_count;
    delay_buf[n % DELAY_SLOTS][0] = *v.gimbal_cmd_pitch;
    delay_buf[n % DELAY_SLOTS][1] = *v.gimbal_cmd_yaw;
    double slots = clamp(round(*v.cmd_delay / dt), 0, DELAY_SLOTS - 1);
    uint32_t back = (uint32_t)slots;
    double cmd_p = 0, cmd_y = 0;
    if (n >= back) {
        cmd_p = delay_buf[(n - back) % DELAY_SLOTS][0];
        cmd_y = delay_buf[(n - back) % DELAY_SLOTS][1];
    }
    actuator(0, cmd_p, dt, v.gimbal_act_pitch);
    actuator(1, cmd_y, dt, v.gimbal_act_yaw);

    /* RK4 */
    State s = { { *v.pos_x, *v.pos_y, *v.pos_z }, { *v.vel_x, *v.vel_y, *v.vel_z },
                { *v.quat_w, *v.quat_x, *v.quat_y, *v.quat_z },
                { *v.rate_roll, *v.rate_pitch, *v.rate_yaw } };
    Mass m = mass_now();
    bool rail = *v.on_rail;

    State k1 = derivative(&s,  t,        &m, rail);  State s2 = add(&s, &k1, dt/2);
    State k2 = derivative(&s2, t + dt/2, &m, rail);  State s3 = add(&s, &k2, dt/2);
    State k3 = derivative(&s3, t + dt/2, &m, rail);  State s4 = add(&s, &k3, dt);
    State k4 = derivative(&s4, t + dt,   &m, rail);

    State out = add(&s, &k1, dt/6);
    out = add(&out, &k2, dt/3);
    out = add(&out, &k3, dt/3);
    out = add(&out, &k4, dt/6);

    double norm = sqrt(out.q[0]*out.q[0] + out.q[1]*out.q[1] + out.q[2]*out.q[2] + out.q[3]*out.q[3]);
    for (int i = 0; i < 4; i++) out.q[i] /= norm;

    /* burn propellant */
    impulse_used += thrust_at(t + dt/2 - *v.ignition_time) * dt;
    t += dt;

    /* write truth back */
    State end = derivative(&out, t, &m, rail);
    *v.sim_time = t;            (*v.step_count)++;
    *v.pos_x = out.p[0];        *v.pos_y = out.p[1];        *v.pos_z = out.p[2];
    *v.vel_x = out.vel[0];      *v.vel_y = out.vel[1];      *v.vel_z = out.vel[2];
    *v.acc_x = end.vel[0];      *v.acc_y = end.vel[1];      *v.acc_z = end.vel[2];
    *v.quat_w = out.q[0];       *v.quat_x = out.q[1];
    *v.quat_y = out.q[2];       *v.quat_z = out.q[3];
    *v.rate_roll = out.w[0];    *v.rate_pitch = out.w[1];   *v.rate_yaw = out.w[2];
    *v.angacc_roll = end.w[0];  *v.angacc_pitch = end.w[1]; *v.angacc_yaw = end.w[2];

    m = mass_now();
    *v.mass_total = m.mass;
    *v.mass_propellant = m.mass - c.dry_mass;
    *v.com_position = m.com;    *v.gimbal_to_com = c.gimbal_position - m.com;
    *v.inertia_roll = m.ix;     *v.inertia_pitch = m.iy;    *v.inertia_yaw = m.iz;

    double since = t - *v.ignition_time;
    *v.thrust = thrust_at(since);
    *v.motor_burning = *v.thrust > 0;
    *v.burnout = since >= c.curve[c.curve_len-1].t;

    double rel_w[3] = { *v.vel_x - *v.wind_x, *v.vel_y - *v.wind_y, *v.vel_z - *v.wind_z }, r[3];
    unrotate(out.q, rel_w, r);
    *v.airspeed = sqrt(r[0]*r[0] + r[1]*r[1] + r[2]*r[2]);
    bool moving = *v.airspeed > 1.0;
    *v.angle_of_attack = moving ? atan2(r[2], r[0]) : 0;
    *v.sideslip = moving ? asin(clamp(r[1] / *v.airspeed, -1, 1)) : 0;

    double travel = out.p[0]*rail_axis[0] + out.p[1]*rail_axis[1] + out.p[2]*rail_axis[2];
    if (*v.on_rail && travel >= c.rail_length) *v.on_rail = false;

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
        double edge = *v.gimbal_max_angle - *v.gimbal_resolution - *v.gimbal_backlash;
        if ((fabs(*v.gimbal_act_pitch) >= edge || fabs(*v.gimbal_act_yaw) >= edge))
            *v.time_saturated += dt;
    }

    if (!*v.on_rail && *v.vel_z <= 0) {
        *v.apogee_reached = true;
        *v.test_passed = *v.tilt_max <= c.max_tilt_to_pass;
        return false;
    }
    return !(*v.on_rail && *v.burnout);       /* never left the rail */
}
