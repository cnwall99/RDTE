/* physics_check.c - regression checks for src/physics.c. Run: make check
 *
 * Every expected value comes from a closed form, a table or an integrator in
 * this file, never from physics.c. It uses its own made-up rocket, so editing
 * rocket.c cannot break it, and private memory, so it can run beside a flight.
 */
#include <float.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "physics.h"

#define PI  3.14159265358979323846
#define DEG (PI / 180)
#define G   9.80665

static char* cat;
static const SimVars* v;
static int checks, failures;
static const char* section = "";

static void check(bool ok, const char* what, ...)
{
    checks++;
    if (ok) return;
    failures++;
    va_list args;
    va_start(args, what);
    printf("FAIL  %s: ", section);
    vprintf(what, args);
    putchar('\n');
    va_end(args);
}

static void near(const char* what, double got, double want, double tolerance)
{
    check(fabs(got - want) <= tolerance, "%s = %.8g, expected %.8g +- %.2g", what, got, want, tolerance);
}

static void near_pct(const char* what, double got, double want, double percent)
{
    near(what, got, want, fabs(want) * percent / 100);
}

/* ---------- a simple rocket ---------- */
#define T0   20.0       /* N, constant */
#define MASS 1.0
#define IT   0.05       /* pitch and yaw inertia */
#define IR   0.001
#define COM  0.40
#define ARM  0.30       /* gimbal to CoM */

static const ThrustPoint flat[] = { {0, T0}, {4, T0} };

/* Constant mass, no noise, long rail */
static PhysicsConfig simple(void)
{
    return (PhysicsConfig){
        .curve = flat, .curve_len = 2, .dry_mass = MASS,
        .com_full = COM, .com_empty = COM,
        .inertia_roll_full = IR, .inertia_roll_empty = IR,
        .inertia_trans_full = IT, .inertia_trans_empty = IT,
        .gimbal_position = COM + ARM, .rail_length = 1,
        .imu_period = 0.001, .baro_period = 0.001, .max_tilt_to_pass = 1,
    };
}

/* Vacuum, perfect servo, motor off for good */
static void start(const PhysicsConfig* c)
{
    if (physics_init(cat, c) != 0) { printf("physics_init refused a good config (%s)\n", section); exit(1); }
    v = physics_vars();
    *v->air_density = 0;
    *v->gimbal_lag = *v->gimbal_backlash = *v->gimbal_resolution = *v->cmd_delay = 0;
    *v->gimbal_slew_rate = 1e9;
    *v->ignition_time = 1e6;
}

/* Skips the rail: in the air, nose up, climbing at vz */
static void start_flying(const PhysicsConfig* c, double vz)
{
    start(c);
    *v->on_rail = false;
    *v->vel_z = vz;
}

static void steps(int n) { while (n-- > 0) physics_step(); }

/* body -> world, as q a q*, written out with cross products */
static void to_world(const double a[3], double out[3])
{
    double w = *v->quat_w, u[3] = { *v->quat_x, *v->quat_y, *v->quat_z };
    double c[3] = { u[1]*a[2]-u[2]*a[1], u[2]*a[0]-u[0]*a[2], u[0]*a[1]-u[1]*a[0] };
    double d[3] = { u[1]*c[2]-u[2]*c[1], u[2]*c[0]-u[0]*c[2], u[0]*c[1]-u[1]*c[0] };
    for (int i = 0; i < 3; i++) out[i] = a[i] + 2*(w*c[i] + d[i]);
}

/* ---------- rigid body ---------- */
static void ballistic(void)
{
    section = "vacuum ballistic";
    PhysicsConfig c = simple();
    start_flying(&c, 50);
    *v->vel_x = 3; *v->vel_y = -2;
    steps(4000);
    near("x", *v->pos_x, 12, 1e-8);
    near("y", *v->pos_y, -8, 1e-8);
    near("z", *v->pos_z, 200 - 0.5*G*16, 1e-8);
    near("vz", *v->vel_z, 50 - 4*G, 1e-8);
    near("free-fall accelerometer", fabs(*v->imu_accel_x) + fabs(*v->imu_accel_y) + fabs(*v->imu_accel_z), 0, 1e-9);
    while (physics_step()) {}
    near("apogee", *v->pos_z, 2500 / (2*G), 1e-4);
    near("time of apogee", *v->sim_time, 50 / G, 0.0011);
    check(*v->apogee_reached, "apogee not flagged");
}

static void torque_free(void)
{
    section = "torque-free spin";
    PhysicsConfig c = simple();
    c.inertia_roll_full = c.inertia_roll_empty = 0.02;
    start_flying(&c, 1000);
    double p = 15, q = 2, r = -1, h0[3], h[3];
    *v->rate_roll = p; *v->rate_pitch = q; *v->rate_yaw = r;
    to_world((double[]){ 0.02*p, IT*q, IT*r }, h0);
    double e0 = 0.02*p*p + IT*(q*q + r*r);
    steps(5000);
    /* Euler's equations, axisymmetric: (q, r) turns at p*(It-Ir)/It */
    double a = p * (IT - 0.02) / IT * 5;
    near("roll rate", *v->rate_roll, p, 1e-9);
    near("pitch rate", *v->rate_pitch, q*cos(a) + r*sin(a), 1e-6);
    near("yaw rate", *v->rate_yaw, r*cos(a) - q*sin(a), 1e-6);
    p = *v->rate_roll; q = *v->rate_pitch; r = *v->rate_yaw;
    to_world((double[]){ 0.02*p, IT*q, IT*r }, h);
    for (int i = 0; i < 3; i++) near("angular momentum in world axes", h[i], h0[i], 1e-6);
    near("energy", 0.02*p*p + IT*(q*q + r*r), e0, 1e-8);
}

/* ---------- moments ---------- */
static void moments(void)
{
    section = "thrust moments";
    const double d = 3 * DEG, side = T0 * sin(d), e = 0.002;
    PhysicsConfig c = simple();
    /* The gimbal is behind the CoM: thrust turned about +y pushes the tail to
       body -z, which turns the nose the other way, about -y. Same for z. */
    for (int how = 0; how < 2; how++) {           /* by command, by misalignment */
        start_flying(&c, 10); *v->ignition_time = 0;
        *(how ? v->misalign_pitch : v->gimbal_cmd_pitch) = d;
        steps(100);
        near("pitch angacc", *v->angacc_pitch, -side*ARM/IT, 1e-9);
        near("pitch rate after 0.1 s", *v->rate_pitch, -side*ARM/IT*0.1, 1e-9);
        near("tilt after 0.1 s", *v->tilt_angle, side*ARM/IT*0.005, 1e-7);
        double nose[3];
        to_world((double[]){1, 0, 0}, nose);
        check(nose[0] < -0.01, "negative pitch must tip the nose to world -x");   /* y cross z = +x */
        near("yaw stays 0", *v->rate_yaw, 0, 1e-12);

        start_flying(&c, 10); *v->ignition_time = 0;
        *(how ? v->misalign_yaw : v->gimbal_cmd_yaw) = d;
        steps(100);
        near("yaw angacc", *v->angacc_yaw, -side*ARM/IT, 1e-9);
        to_world((double[]){1, 0, 0}, nose);
        check(nose[1] < -0.01, "negative yaw must tip the nose to world -y");
        near("pitch stays 0", *v->rate_pitch, 0, 1e-12);
    }
    /* A CoM displaced to +y leaves the thrust pushing on its -y side, so the
       nose turns toward +y: +yaw. Displaced to +z: nose toward +z, -pitch. */
    c.com_offset_y = e;
    start_flying(&c, 10); *v->ignition_time = 0; steps(1);
    near("yaw from CoM +y", *v->angacc_yaw, T0*e/IT, 1e-9);
    c.com_offset_y = 0; c.com_offset_z = e;
    start_flying(&c, 10); *v->ignition_time = 0; steps(1);
    near("pitch from CoM +z", *v->angacc_pitch, -T0*e/IT, 1e-9);
    *v->gimbal_cmd_yaw = d; *v->rate_pitch = *v->rate_yaw = 0; steps(1);
    near("roll from CoM +z and yaw gimbal", *v->angacc_roll, side*e/IR, 1e-6);
    c = simple();
    start_flying(&c, 10); *v->roll_disturbance = 0.001; steps(1000);
    near("roll from disturbance torque", *v->rate_roll, 1.0, 1e-9);
}

/* A gimbal command must follow the body round when it is rolled */
static void rolled(void)
{
    section = "rolled 90 degrees";
    PhysicsConfig c = simple();
    start_flying(&c, 10);
    *v->rate_roll = 90 * DEG;
    steps(1000);
    *v->rate_roll = 0; *v->ignition_time = *v->sim_time; *v->gimbal_cmd_pitch = -3 * DEG;
    steps(100);
    /* Rolling 90 deg takes body y to where body z was, world -x. Turning about
       world -x moves the nose along (-x) x z = +y. */
    double nose[3];
    to_world((double[]){1, 0, 0}, nose);
    near("nose y", nose[1], T0*sin(3*DEG)*ARM/IT*0.005, 1e-5);
    near("nose x", nose[0], 0, 1e-9);
}

static void gimbal_reaction(void)
{
    section = "gimbal reaction";
    /* No outside torque: It*rate + Ig*gimbal_rate is conserved, so the body
       swings the opposite way to the motor and stops when the motor stops. */
    PhysicsConfig c = simple();
    c.gimbal_inertia = 0.001;
    start_flying(&c, 100);
    *v->gimbal_slew_rate = 2;
    *v->gimbal_cmd_pitch = 0.08; *v->gimbal_cmd_yaw = -0.08;
    steps(20);
    near("pitch rate while slewing", *v->rate_pitch, -0.001/IT*2, 1e-9);
    near("yaw rate while slewing", *v->rate_yaw, 0.001/IT*2, 1e-9);
    steps(100);
    near("rate after stopping", *v->rate_pitch, 0, 1e-9);
    near("net angle", *v->tilt_angle, 0.001/IT*0.08*sqrt(2), 1e-6);
}

/* ---------- thrust, mass, rail ---------- */
static void rail(void)
{
    section = "rail";
    for (int lean = 0; lean <= 10; lean += 10) {
        PhysicsConfig c = simple();
        c.launch_tilt = lean * DEG; c.launch_azimuth = 90 * DEG;
        start(&c); *v->ignition_time = 0.1;
        *v->misalign_pitch = 0.01;
        steps(50);
        near("resting height", *v->pos_z, 0, 0);
        near("pad accel_x", *v->imu_accel_x, G * cos(lean*DEG), 1e-9);
        near("pad accel_y, leaning to +y", *v->imu_accel_y, -G * sin(lean*DEG), 1e-9);
        near("pad accel_z", *v->imu_accel_z, 0, 1e-9);
        while (*v->on_rail && physics_step()) {}
        double a = T0*cos(0.01)/MASS - G*cos(lean*DEG);
        near("exit speed", hypot(*v->vel_y, *v->vel_z), sqrt(2*a*1), a*0.0011);
        near("exit direction", atan2(*v->vel_y, *v->vel_z), lean*DEG, 1e-9);
        near("no rotation on the rail", *v->rate_pitch, 0, 0);
    }
    PhysicsConfig c = simple();
    c.launch_tilt = 10 * DEG;                         /* toward world +x = body -z */
    start(&c); steps(1);
    near("pad accel_z, leaning to +x", *v->imu_accel_z, G * sin(10*DEG), 1e-9);

    static const ThrustPoint feeble[] = { {0, 5}, {1, 5} };
    c = simple(); c.curve = feeble;
    start(&c); *v->ignition_time = 0;
    while (physics_step()) {}
    check(*v->on_rail && *v->pos_z == 0 && !*v->apogee_reached, "thrust below weight must stay on the pad");
}

static void rocket_equation(void)
{
    section = "rocket equation";
    PhysicsConfig c = simple();
    const double mp = 0.4, tb = 4, m0 = MASS + mp, k = mp / tb, ve = T0 / k;
    c.propellant_mass = mp;
    start(&c); *v->ignition_time = 0;
    steps(2000);
    near("mass half way", *v->mass_total, MASS + mp/2, 1e-9);
    near("accel_x half way", *v->imu_accel_x, T0 / (MASS + mp/2), 1e-6);
    steps(2000);
    near("burnout mass", *v->mass_total, MASS, 1e-9);
    near("burnout speed", *v->vel_z, ve*log(m0/MASS) - G*tb, 0.011);
    near("burnout height", *v->pos_z, ve*(tb - MASS/k*log(m0/MASS)) - 0.5*G*tb*tb, 0.03);

    section = "burn with drag vs own integrator";
    static const ThrustPoint curve[] = { {0, 0}, {0.1, 40}, {0.5, 20}, {2, 18}, {2.4, 0} };
    c.curve = curve; c.curve_len = 5; c.propellant_mass = 0.1;
    c.com_full = 0.42; c.inertia_trans_full = 0.06;
    start(&c); *v->ignition_time = 0;
    *v->air_density = 1.2; *v->drag_coeff = 0.5; *v->ref_area = 0.01; *v->normal_coeff = 0;
    double impulse = 0.5*0.1*40 + 0.4*30 + 1.5*19 + 0.5*0.4*18;
    double h = 0, u = 0, used = 0, dt = 1e-5;
    for (int i = 0; i < 240000; i++) {
        double t = (i + 0.5) * dt;
        double F = t < 0.1 ? 400*t : t < 0.5 ? 40 - 50*(t-0.1) : t < 2 ? 20 - (t-0.5)*4/3 : 45*(2.4-t);
        double m = MASS + 0.1 * (1 - used/impulse);
        double rho = 1.2 * pow(1 - 0.0065*h/288.15, 4.2559);
        double a = F/m - G - 0.5*rho*0.5*0.01*u*u/m;
        if (h <= 0 && a < 0) a = 0;
        h += u*dt + 0.5*a*dt*dt; u += a*dt; used += F*dt;
    }
    steps(50);
    near("thrust between points", *v->thrust, 20, 1e-6);
    steps(2351);          /* one extra: 2400 rounded steps may stop just short of 2.4 s */
    near("speed", *v->vel_z, u, 0.02);
    near("height", *v->pos_z, h + 0.001*u, 0.01);
    near("com moved", *v->com_position, COM, 1e-6);
    check(*v->burnout, "burnout not flagged");
}

static void jet_damping(void)
{
    section = "jet damping";
    /* d(I w)/dt = -mdot L^2 w, with I = I0 - k t. Separable:
       w = w0 (I/I0)^((mdot L^2 - k)/k) */
    PhysicsConfig c = simple();
    const double mp = 0.4, i0 = IT + 0.01, k = 0.01/4, mdot = mp/4;
    c.propellant_mass = mp; c.inertia_trans_full = i0;
    start_flying(&c, 100); *v->ignition_time = 0;
    *v->rate_pitch = 1; *v->rate_yaw = -0.5;
    steps(3000);
    double want = pow((i0 - 3*k)/i0, (mdot*ARM*ARM - k)/k);
    near("inertia", *v->inertia_pitch, i0 - 3*k, 1e-9);
    near("pitch rate", *v->rate_pitch, want, 1e-4);
    near("yaw rate", *v->rate_yaw, -0.5*want, 1e-4);
}

/* ---------- aerodynamics ---------- */
#define RHO 1.2
#define AREA 0.01
#define CN  6.0
#define COP 0.55

static void start_aero(const PhysicsConfig* c, double speed, double alpha)   /* flow from +y side */
{
    start_flying(c, speed * cos(alpha));
    *v->vel_y = speed * sin(alpha);
    *v->gravity = 0;
    *v->air_density = RHO; *v->ref_area = AREA; *v->normal_coeff = CN;
    *v->drag_coeff = 0; *v->cop_position = COP;
}

static void aero_forces(void)
{
    section = "aerodynamic forces";
    PhysicsConfig c = simple();
    const double V = 30, q = 0.5*RHO*V*V, a = 5*DEG;
    start_aero(&c, V, 0); *v->drag_coeff = 0.7; *v->sim_dt = 1e-6; steps(1);
    near_pct("drag", -*v->acc_z, q*AREA*0.7/MASS, 0.01);

    /* moving toward +y: the air pushes the tail to -y, so the nose turns to +y,
       into the motion: +yaw */
    start_aero(&c, V, a); *v->sim_dt = 1e-6; steps(1);
    near_pct("normal force", *v->acc_y, -q*AREA*CN*sin(a)/MASS, 0.01);
    near_pct("restoring moment", *v->angacc_yaw, q*AREA*CN*sin(a)*(COP-COM)/IT, 0.01);
    near("sideslip", *v->sideslip, a, 1e-5);

    start_aero(&c, V, 0); *v->vel_x = V*tan(a); *v->sim_dt = 1e-6; steps(1);
    check(*v->angacc_pitch > 1, "moving to world +x must give positive pitch (nose to +x)");
    start_aero(&c, V, 0); *v->wind_x = 3; *v->sim_dt = 1e-6; steps(1);
    check(*v->acc_x > 0, "wind blowing toward +x must push toward +x");
    check(*v->angacc_pitch < 0, "wind toward +x must weathercock the nose to -x");

    section = "large angle of attack";
    c.crossflow_area = 0.08; c.crossflow_position = 0.45;
    double before = 0;
    for (int deg = 0; deg <= 180; deg += 5) {
        double al = deg*DEG, s = sin(al), co = fabs(cos(al));
        start_aero(&c, V, al); *v->drag_coeff = 0.7; *v->sim_dt = 1e-7; steps(1);
        /* slender-body normal force, sin(2a)/2, plus Cd = 1.1 on the side area */
        double Fn = q*AREA*CN*s*co, Fc = q*1.1*0.08*s*s;
        near("side force", *v->acc_y, -(Fn + Fc)/MASS, 1e-3 + 1e-4*q*0.08);
        near("axial force", *v->acc_z, -q*AREA*0.7*cos(al)/MASS, 1e-3);
        near("moment", *v->angacc_yaw, (Fn*(COP-COM) + Fc*0.05)/IT, 2e-2);
        check(*v->acc_y * *v->vel_y + *v->acc_z * *v->vel_z < 0, "air adds energy at %d deg", deg);
        if (deg) check(fabs(*v->acc_y - before) < 6, "side force jumps at %d deg", deg);
        before = *v->acc_y;
    }
}

static void aero_dynamics(void)
{
    section = "static stability oscillation";
    PhysicsConfig c = simple();
    c.dry_mass = 1e7;                     /* so the flight path stays straight */
    const double V = 30, q = 0.5*RHO*V*V;
    start_aero(&c, V, 0);
    /* start tilted 2 deg about yaw, at rest */
    *v->quat_w = *v->quat_z = 0; *v->quat_x = 0;
    double half = 1*DEG, s = sqrt(0.5);
    *v->quat_w = s*cos(half); *v->quat_y = -s*cos(half);    /* upright, then yaw by 2*half */
    *v->quat_x = -s*sin(half); *v->quat_z = s*sin(half);
    double last = 0, first = 0; int crossings = 0;
    for (int i = 0; i < 20000 && crossings < 11; i++) {
        double was = *v->rate_yaw;
        *v->pos_z = 0;                    /* stay in air of constant density */
        steps(1);
        if (i > 0 && was * *v->rate_yaw < 0) {
            last = *v->sim_time - 0.001 + 0.001 * was / (was - *v->rate_yaw);
            if (!crossings++) first = last;
        }
    }
    near_pct("period", (last - first)/5, 2*PI/sqrt(q*AREA*CN*(COP-COM)/IT), 0.1);

    section = "aerodynamic damping";
    /* moment = -C * q A d * (rate d / 2V), d^2 = 4A/pi */
    c = simple(); c.dry_mass = 1e7; c.pitch_damping_coeff = 200; c.roll_damping_coeff = 3;
    start_aero(&c, V, 0); *v->normal_coeff = 0;
    *v->rate_pitch = 0.1; *v->rate_yaw = -0.2; steps(500);
    double rate = q*AREA*(4*AREA/PI)/(2*V);
    near_pct("pitch rate", *v->rate_pitch, 0.1*exp(-200*rate/IT*0.5), 0.2);
    near_pct("yaw rate", *v->rate_yaw, -0.2*exp(-200*rate/IT*0.5), 0.2);
    start_aero(&c, V, 0); *v->normal_coeff = 0; *v->rate_roll = 5; steps(100);
    near_pct("roll rate", *v->rate_roll, 5*exp(-3*rate/IR*0.1), 0.1);
}

static void atmosphere(void)
{
    section = "atmosphere";
    PhysicsConfig c = simple();
    /* US Standard Atmosphere 1976 table */
    const double table[][2] = { {0, 1.2250}, {1000, 1.1117}, {2000, 1.0066}, {3000, 0.90925} };
    for (int i = 0; i < 4; i++) {
        start_aero(&c, 100, 0); *v->air_density = 1.225; *v->drag_coeff = 1;
        *v->pos_z = table[i][0]; *v->sim_dt = 1e-6; steps(1);
        near_pct("density", -*v->acc_z * MASS / (0.5*1e4*AREA), table[i][1], 0.05);
    }
    section = "wind profile";
    const double z[] = { 5, 10, 40, 100 };
    for (int i = 0; i < 4; i++) {
        start_flying(&c, 1); *v->wind_x = 4; *v->wind_y = -2; *v->wind_ref_height = 10;
        *v->pos_z = z[i]; *v->sim_dt = 1e-6; steps(1);
        near_pct("wind x", *v->wind_now_x, 4*pow(z[i]/10, 1.0/7), 0.01);
        near_pct("wind y", *v->wind_now_y, -2*pow(z[i]/10, 1.0/7), 0.01);
        *v->wind_ref_height = 0; steps(1);
        near("uniform wind", *v->wind_now_x, 4, 1e-12);
    }
    section = "gusts";
    /* First-order process: rms sigma, correlation exp(-V*lag/length) */
    enum { N = 200000, LAG = 10 };
    static double g[N][3];
    for (int coarse = 0; coarse < 2; coarse++) {
        start_flying(&c, 20);
        *v->sim_dt = coarse ? 0.01 : 0.005; *v->gravity = 0;
        *v->gust_sigma = 0.5; *v->gust_length = 2;
        double sum[3] = {0}, sq[3] = {0}, lagged[3] = {0}, mixed = 0;
        for (int i = 0; i < N; i++) {
            *v->pos_z = 0; steps(coarse ? 1 : 2);
            g[i][0] = *v->wind_now_x; g[i][1] = *v->wind_now_y; g[i][2] = *v->wind_now_z;
            for (int k = 0; k < 3; k++) {
                sum[k] += g[i][k]; sq[k] += g[i][k]*g[i][k];
                if (i >= LAG) lagged[k] += g[i][k]*g[i-LAG][k];
            }
            mixed += g[i][0]*g[i][1];
        }
        for (int k = 0; k < 3; k++) {
            near("mean", sum[k]/N, 0, 0.02);
            near("rms", sqrt(sq[k]/N), 0.5, 0.015);
            near("correlation at 0.1 s", lagged[k]/sq[k], exp(-1), 0.03);
        }
        near("x and y unrelated", mixed/sqrt(sq[0]*sq[1]), 0, 0.03);
    }
}

/* ---------- hardware ---------- */
static void actuator(void)
{
    section = "actuator";
    PhysicsConfig c = simple();
    start_flying(&c, 100); *v->cmd_delay = 0.007; *v->gimbal_cmd_pitch = 0.05; *v->gimbal_cmd_yaw = -0.02;
    steps(7); near("still during the delay", *v->gimbal_act_pitch, 0, 0);
    steps(1); near("moves after the delay", *v->gimbal_act_pitch, 0.05, 1e-12);
    near("yaw too", *v->gimbal_act_yaw, -0.02, 1e-12);

    /* a ramp, so that reading one step too new or too old shows */
    start_flying(&c, 100); *v->cmd_delay = 0.007;
    for (int i = 0; i < 50; i++) { *v->gimbal_cmd_yaw = 0.001*i; *v->gimbal_cmd_pitch = -0.001*i; steps(1); }
    near("delayed ramp, yaw", *v->gimbal_act_yaw, 0.001*(49 - 7), 1e-12);
    near("delayed ramp, pitch", *v->gimbal_act_pitch, -0.001*(49 - 7), 1e-12);

    start_flying(&c, 100); *v->gimbal_lag = 0.05; *v->gimbal_cmd_pitch = 0.05;
    steps(50);  near("63% after one lag", *v->gimbal_act_pitch, 0.05*(1-exp(-1)), 1e-6);
    steps(100); near("95% after three", *v->gimbal_act_pitch, 0.05*(1-exp(-3)), 1e-6);

    start_flying(&c, 100); *v->gimbal_slew_rate = 0.5; *v->gimbal_cmd_yaw = -0.08;
    steps(100); near("slew limit", *v->gimbal_act_yaw, -0.05, 1e-9);

    start_flying(&c, 100); *v->gimbal_max_angle = 0.06; *v->gimbal_cmd_pitch = 1; *v->gimbal_cmd_yaw = -1;
    steps(1); near("stop", *v->gimbal_act_pitch, 0.06, 1e-12); near("stop", *v->gimbal_act_yaw, -0.06, 1e-12);

    start_flying(&c, 100); *v->gimbal_resolution = 0.01; *v->gimbal_cmd_pitch = 0.034;
    steps(1); near("rounded to a servo step", *v->gimbal_act_pitch, 0.03, 1e-12);
    *v->gimbal_cmd_pitch = 0.037; steps(1); near("rounded up", *v->gimbal_act_pitch, 0.04, 1e-12);

    /* the output trails the servo by half the slack in either direction */
    start_flying(&c, 100); *v->gimbal_backlash = 0.004; *v->gimbal_cmd_pitch = 0.03;
    steps(1); near("backlash going up", *v->gimbal_act_pitch, 0.028, 1e-12);
    *v->gimbal_cmd_pitch = 0.0265; steps(1); near("inside the slack", *v->gimbal_act_pitch, 0.028, 1e-12);
    *v->gimbal_cmd_pitch = 0.02; steps(1); near("backlash going down", *v->gimbal_act_pitch, 0.022, 1e-12);

    section = "time at limit";
    start_flying(&c, 100); *v->ignition_time = 0; *v->gimbal_cmd_yaw = 1;
    steps(250); *v->gimbal_cmd_yaw = 0; steps(250);
    near("seconds", *v->time_saturated, 0.25, 1e-9);
}

static void imu(void)
{
    section = "IMU position";
    PhysicsConfig c = simple();
    c.imu_position = 0.1;                                    /* 0.3 m ahead of the CoM */
    start_flying(&c, 100); *v->rate_yaw = 4; steps(1);
    near("centripetal", *v->imu_accel_x, -16*0.3, 1e-9);
    near("gyro", *v->imu_gyro_z, 4, 1e-9);
    start_flying(&c, 100); *v->ignition_time = 0; *v->gimbal_cmd_yaw = -3*DEG; *v->gimbal_cmd_pitch = -3*DEG;
    steps(1);
    double F = T0*sin(3*DEG), al = F*ARM/IT;                 /* +yaw swings the nose to +y, +pitch to -z */
    near("accel_y", *v->imu_accel_y, -F*cos(3*DEG)/MASS + al*cos(3*DEG)*0.3, 1e-3);
    near("accel_z", *v->imu_accel_z, F/MASS - al*0.3, 1e-3);

    section = "sensor errors";
    c = simple();
    c.gyro_noise = 0.02; c.accel_noise = 0.3; c.baro_noise = 0.7;
    const double gb[3] = { 0.1, -0.05, 0.2 }, ab[3] = { -0.2, 0.1, 0.3 };      /* different on each axis */
    memcpy(c.gyro_bias, gb, sizeof gb); memcpy(c.accel_bias, ab, sizeof ab);
    start(&c);
    enum { N = 100000 };
    double s[7] = {0}, sq[7] = {0};
    for (int i = 0; i < N; i++) {
        steps(1);
        double x[7] = { *v->imu_gyro_x - gb[0], *v->imu_gyro_y - gb[1], *v->imu_gyro_z - gb[2],
                        *v->imu_accel_x - G - ab[0], *v->imu_accel_y - ab[1], *v->imu_accel_z - ab[2], *v->baro_altitude };
        for (int k = 0; k < 7; k++) { s[k] += x[k]; sq[k] += x[k]*x[k]; }
    }
    const double sigma[7] = { 0.02, 0.02, 0.02, 0.3, 0.3, 0.3, 0.7 };
    for (int k = 0; k < 7; k++) {
        near("mean error", s[k]/N, 0, 5*sigma[k]/sqrt(N));
        near_pct("noise", sqrt(sq[k]/N), sigma[k], 1.5);
    }
    c = simple(); c.gyro_range = 5; c.gyro_resolution = 0.25; c.accel_range = 8; c.imu_period = 0.01;
    start_flying(&c, 100); *v->rate_roll = 20; *v->rate_pitch = 1.1; steps(1);
    near("gyro range", *v->imu_gyro_x, 5, 0); near("gyro resolution", *v->imu_gyro_y, 1.0, 1e-12);
    start(&c); steps(1000);
    near("accelerometer range", *v->imu_accel_x, 8, 0);
    check(*v->imu_seq == 101, "imu sample count %u, expected 101", *v->imu_seq);
}

/* ---------- numerics and bookkeeping ---------- */
typedef struct { double x[8]; } Result;

/* Everything switched on; no feedback, so errors are not hidden by a controller */
static Result messy_flight(double dt, uint32_t seed, bool gusts)
{
    static const ThrustPoint curve[] = { {0, 0}, {0.1, 30}, {0.3, 20}, {2.4, 18}, {2.6, 0} };
    PhysicsConfig c = simple();
    c.curve = curve; c.curve_len = 5; c.propellant_mass = 0.1; c.com_full = 0.42;
    c.inertia_trans_full = 0.055; c.com_offset_y = 0.0005; c.launch_tilt = 0.03; c.launch_azimuth = 1;
    c.pitch_damping_coeff = 100; c.crossflow_area = 0.05; c.crossflow_position = 0.45;
    c.gimbal_inertia = 0.0005; c.gyro_noise = 0.01; c.imu_position = 0.2;
    physics_init(cat, &c);
    v = physics_vars();
    *v->sim_dt = dt; *v->random_seed = seed; *v->ignition_time = 0.2;
    *v->wind_x = 2; *v->wind_ref_height = 10; *v->gust_sigma = gusts ? 1 : 0;
    *v->misalign_pitch = 0.004; *v->roll_disturbance = 0.0005;
    while (*v->sim_time < 2.5 - dt/2) {
        *v->gimbal_cmd_yaw = 0.01 * sin(5 * floor(*v->sim_time*100 + 1e-6)/100);
        physics_step();
    }
    return (Result){{ *v->pos_x, *v->pos_y, *v->pos_z, *v->quat_x, *v->quat_z,
                      *v->rate_pitch, *v->imu_gyro_y, *v->wind_now_x }};
}

static void numerics(void)
{
    section = "time step";
    Result fine = messy_flight(0.0001, 7, true), normal = messy_flight(0.001, 7, true);
    for (int i = 0; i < 3; i++) near("position, 1 ms vs 0.1 ms", normal.x[i], fine.x[i], 0.1);
    for (int i = 3; i < 5; i++) near("attitude, 1 ms vs 0.1 ms", normal.x[i], fine.x[i], 0.003);

    section = "repeatability";
    Result a = messy_flight(0.001, 7, true), other = messy_flight(0.001, 8, true);
    check(memcmp(&a, &normal, sizeof a) == 0, "same seed gave another flight");
    check(a.x[0] != other.x[0] && a.x[6] != other.x[6], "a new seed changed nothing");
    Result calm = messy_flight(0.001, 7, false);
    for (int i = 0; i < 3; i++) messy_flight(0.001, 9, true);
    Result again = messy_flight(0.001, 7, false);
    check(memcmp(&calm, &again, sizeof calm) == 0, "left-overs from an earlier flight");

    section = "bad configs";
    PhysicsConfig c;
#define REFUSE(change) c = simple(); change; check(physics_init(cat, &c) != 0, "accepted " #change)
    REFUSE(c.dry_mass = 0);
    REFUSE(c.dry_mass = NAN);
    REFUSE(c.inertia_trans_empty = -1);
    REFUSE(c.imu_period = 0);
    REFUSE(c.gyro_bias[2] = INFINITY);
    REFUSE(c.com_offset_y = NAN);
    REFUSE(c.curve = NULL);
    REFUSE(c.curve_len = 1);
    static const ThrustPoint back[] = { {0, 1}, {2, 1}, {1, 1} };
    REFUSE((c.curve = back, c.curve_len = 3));
    check(!physics_step(), "stepping after a refused init must fail");

    section = "NaN";
    c = simple(); start_flying(&c, 50); *v->air_density = 1.2; *v->wind_x = NAN;
    bool running = physics_step();
    check(!running && !*v->test_passed && !*v->apogee_reached, "a NaN flight must stop without passing");
}

/* A vehicle on legs with a throttled engine: 20 N, 1000 m/s, 0.5 kg of propellant */
static PhysicsConfig lander(void)
{
    PhysicsConfig c = simple();
    c.propellant_mass = 0.5;
    c.engine_max_thrust = 20; c.exhaust_speed = 1000; c.engine_min_throttle = 0.2;
    c.leg_radius = 0.2; c.leg_position = COM + 0.4;
    return c;
}

static void hopping(void)
{
    section = "standing on legs";
    PhysicsConfig c = lander();
    start(&c); steps(2000);
    near("height", *v->pos_z, 0, 1e-6); near("tilt", *v->tilt_angle, 0, 1e-6);
    near("accelerometer", *v->imu_accel_x, G, 1e-4);
    check(*v->on_ground && !*v->on_rail, "should be on the ground, not on a rail");

    /* tips over once the CoM is outside the feet: they are 0.2 cos 45 deg out on each side,
       0.4 below, so at atan(0.1414 / 0.4) = 19.5 deg */
    c.launch_tilt = 15*DEG; start(&c); steps(4000);
    check(*v->tilt_angle < 1*DEG, "15 deg lean should fall back upright, is %.1f deg", *v->tilt_angle/DEG);
    c.launch_tilt = 25*DEG; start(&c); steps(4000);
    check(*v->tilt_angle > 45*DEG, "25 deg lean should tip over, is %.1f deg", *v->tilt_angle/DEG);

    section = "drop onto legs";
    c = lander(); start(&c); *v->pos_z = 0.5;
    double fastest = 0;
    while (*v->sim_time < 3) { steps(1); if (*v->vel_z < fastest) fastest = *v->vel_z; }
    near_pct("impact speed", -fastest, sqrt(2*G*0.5), 1.0);
    near("rests at", *v->pos_z, 0, 1e-5);

    section = "sliding";                       /* stops within v^2 / (2 mu g), mu = 0.6 */
    c = lander(); c.leg_position = COM + 0.05; start(&c); *v->vel_x = 1; steps(3000);
    near_pct("distance", *v->pos_x, 1 / (2*0.6*G), 15);

    section = "throttled engine";
    c = lander(); start(&c); *v->pos_z = 100; *v->throttle_cmd = 0.9; steps(2000);
    /* rocket equation at constant thrust */
    double flow = 18.0 / 1000, m0 = MASS + 0.5, m1 = m0 - 2*flow;
    near("mass", *v->mass_total, m1, 1e-9);
    near("speed", *v->vel_z, 1000*log(m0/m1) - 2*G, 1e-3);
    *v->throttle_cmd = 0.1; steps(1);
    near("below the minimum it shuts down", *v->thrust, 0, 0);
    *v->throttle_cmd = 0.5; steps(1);
    near("restart", *v->thrust, 10, 1e-9);
    *v->throttle_cmd = 5; steps(1);
    near("throttle above 1", *v->thrust, 20, 1e-9);
    steps(26000);
    near("tank empty", *v->mass_total, MASS, 1e-9); near("no thrust when empty", *v->thrust, 0, 0);
    c.engine_lag = 0.1; start(&c); *v->throttle_cmd = 1; steps(100);
    near_pct("thrust after one lag", *v->thrust, 20*(1 - exp(-1)), 0.1);

    section = "position sensor";
    c = lander(); c.nav_period = 0.02; start(&c); *v->pos_x = 3; *v->pos_y = -2; steps(1000);
    near("x", *v->nav_x, 3, 1e-6); near("y", *v->nav_y, -2, 1e-6);
    check(*v->nav_seq == 51, "nav sample count %u, expected 51", *v->nav_seq);

    section = "refused hopper configs";
    c = lander(); c.exhaust_speed = 0;       check(physics_init(cat, &c) != 0, "no exhaust speed");
    c = lander(); c.propellant_mass = 0;     check(physics_init(cat, &c) != 0, "no propellant");
    c = lander(); c.leg_position = 0.1;      check(physics_init(cat, &c) != 0, "feet above the CoM");
    c = lander(); c.engine_min_throttle = 2; check(physics_init(cat, &c) != 0, "minimum throttle 2");
}

int main(void)
{
    cat = calloc(1, CAT_SIZE_MB);          /* untouched pages cost nothing */
    if (!cat) { puts("out of memory"); return 1; }

    ballistic();
    torque_free();
    moments();
    rolled();
    gimbal_reaction();
    rail();
    rocket_equation();
    jet_damping();
    aero_forces();
    aero_dynamics();
    atmosphere();
    actuator();
    imu();
    numerics();
    hopping();

    printf("physics: %d checks, %d failed\n", checks, failures);
    free(cat);
    return failures ? 1 : 0;
}
