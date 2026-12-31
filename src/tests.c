/* tests.c - THE TESTS. Add yours at the top of the table.
 *
 * Copy an entry, rename it, change the numbers, run:  make run T=your-name
 * Say only what differs from a perfect day. Every field is explained in
 * harness.h; README.md has a walkthrough.
 *
 * Entries without .controller fly whichever controller you pick with C=...
 */
#include "harness.h"
#include "rocket.h"

const Test tests[] = {

    /* ---------- YOUR TESTS GO HERE ---------- */

    {
        .name = "my-first-test",
        .purpose = "Slightly crooked motor and a light breeze: does it stay upright?",
        .misalign_pitch_deg = 0.3,
        .wind_x_mps = 1,
        .limits = { .max_tilt_deg = 10, .max_gimbal_travel_deg = 20 },
    },

    /* ---------- without control: is there a problem to solve? ---------- */

    {
        .name = "calm-no-control",
        .purpose = "Perfect rocket, no wind, no control: should go straight up",
        .controller = &no_controller,
        .limits = { .max_tilt_deg = 1, .max_drift_m = 2 },
    },
    {
        .name = "crooked-no-control",
        .purpose = "How bad is a 0.5 degree crooked motor with no control?",
        .controller = &no_controller,
        .misalign_pitch_deg = 0.5,
        .should_fail = true,
    },

    /* ---------- one disturbance at a time ----------
     * Correcting a 0.5 degree error takes 1 or 2 degrees of gimbal travel. The limit
     * of 20 leaves room for noise, but not for a gimbal that keeps shaking. */

    {
        .name = "calm",
        .purpose = "Does the controller leave a perfect flight alone?",
        .limits = { .max_tilt_deg = 2, .max_saturation_s = 0.01, .min_rail_exit_mps = 5,
                    .max_gimbal_travel_deg = 20 },
    },
    {
        .name = "crooked-motor",
        .purpose = "Can the controller correct a 0.5 degree crooked motor?",
        .misalign_pitch_deg = 0.5,
        .limits = { .max_tilt_deg = 5, .max_saturation_s = 0.2,
                    .max_gimbal_travel_deg = 20 },
    },
    {
        .name = "crooked-both-axes",
        .purpose = "Are pitch and yaw both handled, with the right signs?",
        .misalign_pitch_deg = 0.5,
        .misalign_yaw_deg = -0.5,
        .limits = { .max_tilt_deg = 5, .max_saturation_s = 0.2,
                    .max_gimbal_travel_deg = 20 },
    },
    {
        .name = "wind",
        .purpose = "Does it cope with a steady 3 m/s wind and a crooked motor?",
        .misalign_pitch_deg = 0.5,
        .wind_x_mps = 3,
    },
    {
        .name = "gusty-wind",
        .purpose = "Wind that grows with height, plus gusts",
        .wind_x_mps = 2,
        .wind_ref_height_m = 10,
        .gust_mps = 1,
    },
    {
        .name = "leaning-rail",
        .purpose = "The rail leans 3 degrees: does it stay within 10 of vertical?",
        .launch_tilt_deg = 3,
        .launch_azimuth_deg = 45,
    },
    {
        .name = "off-center-mass",
        .purpose = "Center of mass 2 mm off the thrust line",
        .com_offset_y_mm = 2,
        .limits = { .max_tilt_deg = 5 },
    },
    {
        .name = "rolling",
        .purpose = "Does it still steer correctly while the rocket spins?",
        .misalign_pitch_deg = 0.5,
        .roll_disturbance_nm = 0.001,
    },
    {
        .name = "weak-motor",
        .purpose = "Motor 15% weak: still fast enough at the rail exit, still upright?",
        .thrust_scale = 0.85,
        .misalign_pitch_deg = 0.5,
        .limits = { .max_tilt_deg = 10, .min_rail_exit_mps = 4 },
    },
    {
        .name = "slow-servo",
        .purpose = "What if the gimbal reacts 5 times slower than planned?",
        .misalign_pitch_deg = 0.5,
        .misalign_yaw_deg = 0.5,
        .wind_x_mps = 3,
        .servo_lag_s = 0.1,
    },

    /* ---------- hard cases ----------
     * The limits come from what the flight needs, not from what the reference
     * controller manages. "reference" FAILS the one marked (reference fails):
     * that is a real weakness, so do not loosen the limit. */

    {
        /* Cheap gyros are off by a few deg/s. Uncorrected, 3 deg/s adds up to about
           10 deg of false tilt in a 3.4 s burn. Corrected on the pad, almost nothing
           is left, so the limit is the same as for crooked-motor. */
        .name = "gyro-bias",
        .purpose = "Gyro off by 3 deg/s and noisy: is the bias measured and removed?",
        .misalign_pitch_deg = 0.5,
        .gyro_bias_dps = { 3, -3, 2 },
        .gyro_noise_dps = 0.5,
        .limits = { .max_tilt_deg = 5 },
    },
    {
        /* Uses half the gimbal travel on both axes just to fly straight. There is
           enough left, so reaching the stop for long means a poor controller. */
        .name = "very-crooked-motor",
        .purpose = "Motor 2.5 degrees off on both axes, half the gimbal's travel",
        .misalign_pitch_deg = 2.5,
        .misalign_yaw_deg = -2.5,
        .limits = { .max_tilt_deg = 10, .max_saturation_s = 0.3 },
    },
    {
        /* The wind turns the nose the same way as the crooked motor. At the stop,
           2 deg of travel is left against the wind: scarce. Tripling the
           reference gains does pass, but leaves too little stability margin to fly.
           If your rocket can see this, fix the motor mount or add gimbal travel.
           No saturation limit: it is meant to saturate. */
        .name = "out-of-travel",
        .purpose = "Motor 3 degrees off plus 5 m/s wind: gimbal at its stop (reference fails)",
        .misalign_yaw_deg = 3,
        .wind_y_mps = 5,
    },
    {
        /* Same limit as crooked-both-axes: slower hardware is no excuse. Lag plus
           delay is about 70 ms here; a controller with too much gain oscillates,
           which shows as gimbal travel: 16 deg for the reference, 130 or more once
           its gains are 1.5 times higher and the loop is no longer stable. */
        .name = "slow-electronics",
        .purpose = "Servo lag 40 ms and delay 30 ms: does the controller start to oscillate?",
        .misalign_pitch_deg = 0.5,
        .misalign_yaw_deg = -0.5,
        .servo_lag_s = 0.04,
        .servo_delay_s = 0.03,
        .limits = { .max_tilt_deg = 5, .max_saturation_s = 0.2,
                    .max_gimbal_travel_deg = 60 },
    },
    {
        /* Two full turns during the burn while the wind keeps pushing one way, so
           a tilt estimate that ignores roll ends up steering in the wrong direction. */
        .name = "rolling-in-wind",
        .purpose = "Spinning, crooked motor and 4 m/s wind: is roll included in the estimate?",
        .misalign_yaw_deg = 1,
        .wind_y_mps = 4,
        .roll_disturbance_nm = 0.002,
    },
    {
        /* leaning-rail only asks for less than 10 deg, which holding the rail's
           direction also achieves. This asks to come back: standing up from 5 deg
           within about 1 s gives an RMS near 2 over the burn; never doing so, 5. */
        .name = "back-to-vertical",
        .purpose = "Rail leans 5 degrees: does the rocket stand up again?",
        .launch_tilt_deg = 5,
        .launch_azimuth_deg = 30,
        .limits = { .max_tilt_deg = 7, .max_tilt_rms_deg = 2.5 },
    },
    {
        /* A rough day that is still inside the usual 9 m/s launch limit. The gusts
           arrive while the rocket is slow, when they matter most. */
        .name = "rough-day",
        .purpose = "100 flights in 4 m/s wind with strong gusts and a crooked motor",
        .flights = 100,
        .min_pass_percent = 95,
        .misalign_pitch_deg = 0.5,
        .wind_x_mps = 4,
        .wind_ref_height_m = 10,
        .gust_mps = 1.5,
        .spread = { .misalign_deg = 0.25, .gyro_bias_dps = 1, .thrust_percent = 5 },
    },

    /* ---------- hopping ----------
     * An imaginary vehicle with a throttle, legs and a position sensor: see hopper()
     * in rocket.c. To fly your own hop controller, change .controller here. */

    {
        /* A landing 0.5 m off is about one leg span; the legs of a small rocket take
           about 1 m/s. The height makes sure it hops instead of sliding along. The
           engine runs for about 35 s: 500 deg of gimbal travel is 15 deg/s, busy but
           not shaking. The controller copes with about 3 m/s of wind; at 5 it tips. */
        .name = "three-hops",
        .purpose = "Three 3 m hops along the ground, then one flight back to the pad",
        .vehicle = hopper,
        .controller = &hop_controller,
        .stops = { {3, 0}, {6, 0}, {9, 0}, {0, 0} },
        .stop_count = 4,
        .misalign_pitch_deg = 0.5,
        .wind_y_mps = 1,
        .gust_mps = 0.3,
        .limits = { .max_tilt_deg = 20, .max_landing_miss_m = 0.5, .max_touchdown_mps = 1,
                    .min_hop_height_m = 1.5, .max_drift_m = 0.5,
                    .max_gimbal_travel_deg = 500 },
    },

    /* ---------- everything at once, many times ---------- */

    {
        .name = "monte-carlo",
        .purpose = "200 flights with realistic random errors: how often is it OK?",
        .flights = 200,
        .min_pass_percent = 95,
        .gust_mps = 0.5,
        .spread = {
            .misalign_deg = 0.25,
            .wind_mps = 1,
            .launch_tilt_deg = 0.5,
            .com_offset_mm = 1,
            .thrust_percent = 5,
            .servo_lag_percent = 20,
            .gyro_bias_dps = 0.5,
            .roll_disturbance_nm = 0.0003,
        },
    },
};

const int test_count = sizeof tests / sizeof tests[0];
