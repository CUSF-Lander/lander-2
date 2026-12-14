#include <stdio.h>
#include <inttypes.h>
#include <ctype.h>
#include <cmath>
#include <string.h>
#include "Kf_symbolic.hpp"
//#include <esp_system.h> // Include for esp_cpu_get_load
#include <esp_heap_caps.h>
#include "globalvars.hpp"
#include "imu_init.hpp"
#include "i2c/servo.hpp"
#include "i2c/i2c_setup.hpp"
#include "motor_init.hpp"
#include "i2c/bmp390.hpp"
#include "espnow_init.hpp"
#include "current_sense.hpp"
#include "config.hpp"
#include "comms/comm.h"
#include "comms/uart.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/i2c.h"

static const char* TAG = "Main";

// Incremented by bmp390_task on every successful barometer read. The state
// estimator runs at 100 Hz but the barometer at 2 Hz, so a repeated sample
// must not be re-applied as if it were new data.
static std::atomic<uint32_t> baro_sample_count(0);

// Callback for GPS RTK corrections
void on_correction_received(const uint8_t* data, size_t len, const uint8_t* src_mac) {
    //ESP_LOGI(TAG, "Received correction data from GS (%u bytes)", (unsigned)len);
    Uart::send_correction(data, len);
}

// Clamp v to [lo, hi]
static inline float limit_f(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}


char pmem[512] = {0}; // Buffer to store the CPU usage data


// RTOS Task to log the current stats of the data from the IMU every 500ms
void measure_datarate(void *pvParameters)
{   
    while (1) {
        size_t free_heap_size = esp_get_free_heap_size(); // check the amount of ram left

        //check CPU Usage
        /*uint32_t cpu_usage_core_0 = 0;
        uint32_t cpu_usage_core_1 = 0;
        esp_cpu_get_load(ESP_CPU_MAIN, &cpu_usage_core_0); // ESP_CPU_MAIN is Core 0
        esp_cpu_get_load(ESP_CPU_APP, &cpu_usage_core_1);  // ESP_CPU_APP is Core 1*/

        /*if (timestamps.size() != 0) {
            latest_timestamp = timestamps.back();
        } else {
            latest_timestamp = 0;
        }*/

        //ESP_LOGI(TAG, "ABOUT TO PRINT");
        /*vTaskGetRunTimeStats(pmem);
        ESP_LOGI(TAG, "CPU Usage: %s", pmem);*/
        
        //original logging message with vectors
        //ESP_LOGI(TAG, "Seconds since boot (s): %lld, Vector Sizes: Euler: %d, AngVel: %d, Grav: %d, AngAccel: %d, LinAcc: %d, Free Heap Size %u", (latest_timestamp/1000000), euler_data.size(), velocity_data.size(), gravity_data.size(), ang_accel_data.size(),lin_accel_data.size(), free_heap_size);

        // snapshot globals
        portENTER_CRITICAL(&global_spinlock);
        uint64_t t_now = latest_timestamp;
        int32_t ec = euler_counter;
        auto pos = latest_position;
        auto euler = latest_euler_data;
        auto ang_vel = latest_ang_velocity_data;
        auto vel = latest_velocity;
        auto grav = latest_gravity_data;
        auto ang_accel = latest_ang_accel_data;
        auto lin_accel = latest_lin_accel_data;
        portEXIT_CRITICAL(&global_spinlock);

        //logging message with latest data
        if (!estop_triggered) {
            ESP_LOGI(TAG, "Seconds since boot (s): %llu, euler datapoints %" PRId32 ", Latest Pos: (x: %.2f y: %.2f z: %.2f), Latest Euler Angle: (x (roll): %.2f y (pitch): %.2f z (yaw): %.2f)[deg], Latest Angular Velocity: (x: %.2f y: %.2f z: %.2f)[rad/s], Latest Linear Velocity: (x: %.2f y: %.2f z: %.2f) [m/s], Latest Gravity: (x: %.2f y: %.2f z: %.2f)[m/s^2], Latest Angular Accel: (x: %.2f y: %.2f z: %.2f)[m/s^2], Latest Linear Accel: (x: %.2f y: %.2f z: %.2f)[m/s^2], Free Heap Size %" PRIu32, \
                (t_now/1000000), ec, pos.x, pos.y, pos.z, \
                euler.x, euler.y, euler.z, \
                ang_vel.x, ang_vel.y, ang_vel.z, \
                vel.x, vel.y, vel.z, \
                grav.x, grav.y, grav.z, \
                ang_accel.x, ang_accel.y, ang_accel.z, \
                lin_accel.x, lin_accel.y, lin_accel.z, free_heap_size);
        }

        //todo: error not handled when vector size is 0
        //ESP_LOGI(TAG, "Last Euler Angle: (x (roll): %.2f y (pitch): %.2f z (yaw): %.2f)[deg]", euler_data.back().x, euler_data.back().y, euler_data.back().z);
        //ESP_LOGI(TAG, "Linear Accel: (x: %.2f y: %.2f z: %.2f)[m/s^2]", lin_accel_data.back().x, lin_accel_data.back().y, lin_accel_data.back().z);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// Kalman filter state estimation task: 100Hz (10ms period)
//
// State vector X (18x1), row-major index:
//   [0=x,  1=y,  2=z,  3=roll, 4=pitch, 5=yaw,       (position / attitude, m / rad)
//    6=vx, 7=vy, 8=vz, 9=wx,  10=wy,   11=wz,         (velocity / ang-rate, m/s / rad/s)
//    12=ax,13=ay,14=az,15=αx,  16=αy,  17=αz]         (accel / ang-accel, m/s² / rad/s²)
//
// Control input U (4x1): [a1 (gimbal1), a2 (gimbal2), wt1 (motor1), wt2 (motor2)]
//
// Measurement vector Z:
//   without GPS (10x1): [roll,pitch,yaw, ax_world,ay_world,az_world, wx,wy,wz, baro_alt]
//   with    GPS (13x1): same + [gps_x, gps_y, gps_z]
//
// Z[3..5] hold world-frame linear accel (BNO08x linear_accelerometer is
// already gravity-free, matching H rows 3-5).
//
// H structure:
//   H_imu (9×18)  — dynamic, linearised around current state (from update_kalman_matrices)
//   H_nogps(10×18) — H_imu rows 0-8 + fixed baro row (→ z, col 2)
//   H_gps (13×18) — H_nogps rows 0-9 + fixed GPS rows (→ x,y,z, cols 0,1,2)
//
// Kalman equations:
//   Xpre = A*X + B*U
//   X    = Xpre + Kf*(Z - H*Xpre)
void state_estimation(void *pvParameters)
{
    constexpr uint32_t dt_ms = 10;
    constexpr float deg2rad = static_cast<float>(M_PI / 180.0);
    constexpr float rad2deg = static_cast<float>(180.0 / M_PI);

    // Divergence guard bounds. The filter uses constant, pre-computed gains
    // with no covariance propagation and no innovation gating, and the state is
    // 32-bit float, so a bad measurement or a long dropout can make the double
    // integration run away (bench logs show positions of 1e30 m). Anything
    // beyond these limits is not a physical state of this vehicle.
    constexpr float POSITION_LIMIT_M   = 10000.0f;
    constexpr float VELOCITY_LIMIT_MPS = 1000.0f;
    constexpr float ATTITUDE_LIMIT_RAD = 4.0f * static_cast<float>(M_PI);

    // -------------------------------------------------------------------------
    // Vehicle physical constants — from David's Simulink model (07/08/2026)
    // -------------------------------------------------------------------------
    constexpr float KT   = 0.021f;   // thrust coefficient        [N/(rad/s)²]
    constexpr float KM   = 0.00105f;   // motor torque coefficient  [N·m/(rad/s)²]
    constexpr float ARM  = 0.1f;   // gimbal moment arm         [m]
    constexpr float MASS = 1.0f;   // vehicle mass              [kg]
    constexpr float GRAV = 9.81f;  // gravitational acceleration [m/s²]
    constexpr float JX   = 0.1f;   // moment of inertia x       [kg·m²]
    constexpr float JY   = 0.1f;   // moment of inertia y       [kg·m²]
    constexpr float JZ   = 0.3f;   // moment of inertia z       [kg·m²]


    // -------------------------------------------------------------------------
    // State vector — zero-initialised, persists across iterations
    // -------------------------------------------------------------------------
    static float X[18] = {0};

    // -------------------------------------------------------------------------
    // Dynamic matrices (rebuilt each iteration via update_kalman_matrices)
    // dspm::Mat uses heap storage; static ensures single allocation at task start.
    // -------------------------------------------------------------------------
    static dspm::Mat A(18, 18);
    static dspm::Mat B(18,  4);
    static dspm::Mat H_imu(9, 18);

    // -------------------------------------------------------------------------
    // H_nogps (10×18): H_imu rows 0-8 (copied each loop) + fixed baro row 9
    // H_gps   (13×18): H_nogps rows 0-9 (copied each loop) + fixed GPS rows 10-12
    // Fixed rows are set once here; memcpy inside the loop only touches rows 0-8/0-9.
    // -------------------------------------------------------------------------
    static float H_nogps_full[10 * 18] = {0};
    static float H_gps_full[13 * 18]   = {0};

    // Baro row (row 9 in both): altitude → z (state col 2)
    H_nogps_full[9 * 18 + 2] = 1.0f;
    H_gps_full  [9 * 18 + 2] = 1.0f;
    // GPS rows (rows 10-12 in H_gps_full): direct x, y, z position measurements
    H_gps_full[10 * 18 + 0] = 1.0f;  // GPS x → state col 0
    H_gps_full[11 * 18 + 1] = 1.0f;  // GPS y → state col 1
    H_gps_full[12 * 18 + 2] = 1.0f;  // GPS z → state col 2

    // -------------------------------------------------------------------------
    // Kf_nogps (18×10) and Kf_gps (18×13) — fixed Kalman gains, row-major
    // -------------------------------------------------------------------------
    static const float Kf_nogps[18 * 10] = {
       -0.0f,     0.00763f, -0.0f,     0.00025f,  0.0f,     -0.0f,     0.0f,     -0.00016f,  0.0f,     -0.0f,
       -0.00763f, -0.0f,     0.0f,      0.0f,      0.00025f, -0.0f,     0.00016f,  0.0f,     -0.0f,      0.0f,
        0.0f,      0.0f,    -0.0f,     -0.0f,     -0.0f,      0.0f,    -0.0f,     -0.0f,       0.0f,     0.01593f,
        0.00759f, -0.0f,     0.0f,     -0.0f,     -0.00024f, -0.0f,     0.00764f, -0.0f,       0.0f,      0.0f,
       -0.0f,      0.00759f, 0.0f,      0.00024f, -0.0f,     -0.0f,     0.0f,      0.00764f, -0.0f,      0.0f,
        0.0f,      0.0f,     0.00869f,  0.0f,      0.0f,      0.0f,    -0.0f,      0.0f,      0.00765f, -0.0f,
        0.0f,      0.00783f, 0.0f,      0.00025f, -0.0f,     -0.0f,    -0.0f,     -0.0001f,  -0.0f,      0.0f,
       -0.00783f, -0.0f,    -0.0f,      0.0f,      0.00025f,  0.0f,     0.0001f,  -0.0f,       0.0f,     -0.0f,
        0.0f,     -0.0f,    -0.0f,      0.0f,     -0.0f,      0.0f,    -0.0f,     -0.0f,     -0.0f,     0.01295f,
        0.00599f,  0.0f,    -0.0f,      0.0f,     -0.00011f, -0.0f,     0.43945f,  0.0f,     -0.0f,     -0.0f,
       -0.0f,      0.00599f, 0.0f,      0.00011f,  0.0f,     -0.0f,     0.0f,      0.43945f, -0.0f,     -0.0f,
        0.0f,     -0.0f,     0.00599f, -0.0f,     -0.0f,      0.0f,    -0.0f,     -0.0f,      0.43946f,  0.0f,
       -0.0f,      0.00805f, 0.0f,      0.89113f, -0.0f,      0.0f,     0.0f,      0.00451f, -0.0f,     -0.0f,
       -0.00805f, -0.0f,     0.0f,     -0.0f,      0.89113f, -0.0f,    -0.00451f,  0.0f,     -0.0f,     -0.0f,
       -0.0f,     -0.0f,     0.0f,      0.0f,     -0.0f,      0.89087f, -0.0f,    -0.0f,       0.0f,      0.0f,
        0.0f,      0.0f,     0.0f,     -0.0f,     -0.0f,     -0.0f,    -0.0f,     -0.0f,     -0.0f,      0.0f,
        0.0f,      0.0f,    -0.0f,     -0.0f,     -0.0f,      0.0f,     0.0f,     -0.0f,     -0.0f,      0.0f,
       -0.0f,      0.0f,    -0.0f,      0.0f,      0.0f,      0.0f,     0.0f,      0.0f,     -0.0f,      0.0f
    };

    static const float Kf_gps[18 * 13] = {
       -0.0f,     0.00069f, -0.0f,     2e-05f,    0.0f,      0.0f,      0.0f,     -1e-05f,   -0.0f,     -0.0f,     0.03566f,  0.0f,     -0.0f,
       -0.00069f,  0.0f,     0.0f,      0.0f,      2e-05f,   -0.0f,      1e-05f,   -0.0f,      0.0f,      0.0f,      0.0f,     0.03566f,  0.0f,
        0.0f,     -0.0f,    -0.0f,     -0.0f,     -0.0f,     -0.0f,      0.0f,      0.0f,      0.0f,      0.00138f, -0.0f,      0.0f,     0.03447f,
        0.00755f, -0.0f,    -0.0f,     -0.0f,     -0.00024f, -0.0f,      0.00764f, -0.0f,     -0.0f,      0.0f,     -0.0f,    -0.00102f,  0.0f,
       -0.0f,      0.00755f,-0.0f,      0.00024f, -0.0f,      0.0f,      0.0f,      0.00764f, -0.0f,     -0.0f,      0.00102f, 0.0f,     -0.0f,
       -0.0f,     -0.0f,     0.00869f,  0.0f,     -0.0f,      0.0f,      0.0f,      0.0f,      0.00765f, -0.0f,     -0.0f,      0.0f,     -0.0f,
       -0.0f,      0.00324f,-0.0f,      0.0001f,   0.0f,      0.0f,     -0.0f,     -1e-05f,    0.0f,     -0.0f,     0.06513f, -0.0f,     -0.0f,
       -0.00324f,  0.0f,     0.0f,      0.0f,      0.0001f,  -0.0f,      1e-05f,   -0.0f,      0.0f,      0.0f,      0.0f,     0.06513f,  0.0f,
        0.0f,      0.0f,    -0.0f,     -0.0f,     -0.0f,      0.0f,      0.0f,     -0.0f,      0.0f,      0.00253f, -0.0f,      0.0f,     0.06327f,
        0.00599f,  0.0f,     0.0f,      0.0f,     -0.00011f, -0.0f,      0.43945f,  0.0f,     -0.0f,      0.0f,      0.0f,     2e-05f,    0.0f,
       -0.0f,      0.00599f, 0.0f,      0.00011f, -0.0f,      0.0f,      0.0f,      0.43945f,  0.0f,      0.0f,     -2e-05f,   -0.0f,      0.0f,
       -0.0f,     -0.0f,     0.00599f,  0.0f,     -0.0f,     -0.0f,     -0.0f,      0.0f,      0.43946f,  0.0f,     -0.0f,      0.0f,      0.0f,
       -0.0f,      0.00801f, 0.0f,      0.89113f, -0.0f,      0.0f,      0.0f,      0.00451f,  0.0f,     -0.0f,      0.00109f, 0.0f,     -0.0f,
       -0.00801f, -0.0f,    -0.0f,     -0.0f,      0.89113f, -0.0f,    -0.00451f, -0.0f,     -0.0f,     -0.0f,      0.0f,      0.00109f, -0.0f,
       -0.0f,      0.0f,     0.0f,      0.0f,     -0.0f,      0.89087f, -0.0f,      0.0f,     -0.0f,     -0.0f,      0.0f,     -0.0f,     -0.0f,
       -0.0f,     -0.0f,    -0.0f,     -0.0f,     -0.0f,      0.0f,     -0.0f,     -0.0f,     -0.0f,     -0.0f,      0.0f,     -0.0f,     -0.0f,
       -0.0f,      0.0f,    -0.0f,      0.0f,     -0.0f,     -0.0f,     -0.0f,      0.0f,     -0.0f,      0.0f,      0.0f,      0.0f,      0.0f,
       -0.0f,      0.0f,    -0.0f,      0.0f,      0.0f,      0.0f,      0.0f,      0.0f,      0.0f,     -0.0f,     -0.0f,      0.0f,     -0.0f
    };

    // -------------------------------------------------------------------------
    // X_EQ - Equilibrium state vector (18x1)
    // -------------------------------------------------------------------------
    static float X_EQ[18] = {0};
    // This is used for state transition. Positions don't matter


    // -------------------------------------------------------------------------
    // U_EQ - Equilbrium control input (4x1)
    // -------------------------------------------------------------------------
    static float stationary_wt = sqrtf(MASS * GRAV/(KT * 2));

    static float U_EQ[4] = {0, 0, stationary_wt, stationary_wt};


    // GPS freshness tracking
    static float last_gps[3] = {0.0f, 0.0f, 0.0f};
    static uint32_t last_baro_count = 0;
    uint32_t handled_reset_generation = flight_state_reset_generation.load();

    // vTaskDelay() adds the loop's compute time to every period, but the model
    // in update_kalman_matrices() assumes exactly dt = 0.01 s. vTaskDelayUntil()
    // holds the 100 Hz cadence, and the achieved rate is logged so it can be
    // checked on the bench.
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t rate_iterations = 0;
    int64_t rate_window_start_us = esp_timer_get_time();

    while (1)
    {
        const uint32_t requested_reset = flight_state_reset_generation.load();
        if (requested_reset != handled_reset_generation) {
            memset(X, 0, sizeof(X));
            memset(last_gps, 0, sizeof(last_gps));
            handled_reset_generation = requested_reset;
            ESP_LOGI(TAG, "State estimator reset #%lu applied",
                     static_cast<unsigned long>(requested_reset));
        }

        // -----------------------------------------------------------------
        // 1. Read sensor data under spinlock
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        auto meas_euler   = latest_euler_data;
        auto meas_ang_vel = latest_ang_velocity_data;
        auto meas_lin_acc = latest_lin_accel_data;
        double baro_alt   = altitude;
        double gps_x_d    = latest_gps_position.x;
        double gps_y_d    = latest_gps_position.y;
        double gps_z_d    = latest_gps_position.z;
        const uint32_t baro_count = baro_sample_count.load();
        portEXIT_CRITICAL(&global_spinlock);

        const bool baro_fresh = (baro_count != last_baro_count);
        last_baro_count = baro_count;

        float gps_x = static_cast<float>(gps_x_d);
        float gps_y = static_cast<float>(gps_y_d);
        float gps_z = static_cast<float>(gps_z_d);

        // -----------------------------------------------------------------
        // 2. GPS freshness check
        // -----------------------------------------------------------------
        bool gps_present = (last_gps[0] != gps_x || last_gps[1] != gps_y || last_gps[2] != gps_z);
        if (gps_present) {
            last_gps[0] = gps_x;
            last_gps[1] = gps_y;
            last_gps[2] = gps_z;
        }

        // -----------------------------------------------------------------
        // 3. Build control input U = [a1, a2, wt1, wt2]. In the first tethered
        //    attitude-only mode the gimbal commands are real actuator inputs,
        //    but no calibrated DShot-percent-to-motor-speed mapping exists.
        //    Keep wt1/wt2 at zero rather than injecting the controller's
        //    unapplied omega requests into the process model.
        // -----------------------------------------------------------------
        float U[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        portENTER_CRITICAL(&global_spinlock);
        U[0] = U_hov.alpha1;  // gimbal1 angle [rad]
        U[1] = U_hov.alpha2;  // gimbal2 angle [rad]
#if !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
        U[2] = U_hov.omega1;  // motor1 speed  [rad/s]
        U[3] = U_hov.omega2;  // motor2 speed  [rad/s]
#endif
        portEXIT_CRITICAL(&global_spinlock);

        // -----------------------------------------------------------------
        // 4. Rebuild linearised A, B, H_imu around current state and inputs
        // -----------------------------------------------------------------
        update_kalman_matrices(A, B, H_imu,
            X[3],  X[4],  X[5],   // roll, pitch, yaw
            X[12], X[13], X[14],  // body-frame ax, ay, az
            U[2],  U[3],          // wt1, wt2 (motor speeds)
            X[9],  X[10], X[11], // wx, wy, wz
            KT, KM, U[0], U[1], ARM, MASS, GRAV, JX, JY, JZ);

        // Copy dynamic H_imu rows into the combined matrices (rows 0–8 only;
        // baro and GPS rows were set once before the loop and are not touched).
        memcpy(H_nogps_full, H_imu.data, 9 * 18 * sizeof(float));
        memcpy(H_gps_full,   H_imu.data, 9 * 18 * sizeof(float));

        // -----------------------------------------------------------------
        // 5. Build measurement vector Z and select H / Kf
        // -----------------------------------------------------------------
        
        // Rotate body-frame linear accel to world frame (sensor euler angles).
        float Z_imu_acc_body[3] = {0};
        Z_imu_acc_body[0] = static_cast<float>(meas_lin_acc.x);   // ax body [m/s²]
        Z_imu_acc_body[1] = static_cast<float>(meas_lin_acc.y);   // ay body
        Z_imu_acc_body[2] = static_cast<float>(meas_lin_acc.z);   // az body

        float p_rad = static_cast<float>(meas_euler.x) * deg2rad;  // roll
        float q_rad = static_cast<float>(meas_euler.y) * deg2rad;  // pitch
        float u_rad = static_cast<float>(meas_euler.z) * deg2rad;  // yaw

        float c_p = cosf(p_rad);
        float s_p = sinf(p_rad);
        float c_q = cosf(q_rad);
        float s_q = sinf(q_rad);
        float c_u = cosf(u_rad);
        float s_u = sinf(u_rad);
        
        // Body->world DCM (ZYX); rebuilt each iteration (not static).
        float R[3 * 3] = {
            c_q*c_u, s_p*s_q*c_u - c_p*s_u, c_p*s_q*c_u + s_p*s_u,
            c_q*s_u, s_p*s_q*s_u + c_p*c_u, c_p*s_q*s_u - s_p*c_u,
            -s_q,    s_p*c_q,               c_p*c_q
        };

        float Z_imu_acc_world[3] = {0};
        dspm_mult_f32(R, Z_imu_acc_body, Z_imu_acc_world, 3, 3, 1);  // R(3x3) * Z(3x1)

        float Z[13] = {0};
        Z[0] = meas_euler.x * deg2rad;               // roll  [rad]
        Z[1] = meas_euler.y * deg2rad;               // pitch [rad]
        Z[2] = meas_euler.z * deg2rad;               // yaw   [rad]
        Z[3] = Z_imu_acc_world[0];   // ax world [m/s²]
        Z[4] = Z_imu_acc_world[1];   // ay world
        Z[5] = Z_imu_acc_world[2];   // az world
        Z[6] = static_cast<float>(meas_ang_vel.x);   // wx [rad/s]
        Z[7] = static_cast<float>(meas_ang_vel.y);   // wy
        Z[8] = static_cast<float>(meas_ang_vel.z);   // wz
        Z[9] = static_cast<float>(baro_alt);          // baro altitude [m]
        
        const float *H_ptr;
        const float *Kf_ptr;
        int meas_dim;

        if (gps_present) {
            Z[10]    = gps_x;
            Z[11]    = gps_y;
            Z[12]    = gps_z;
            H_ptr    = H_gps_full;
            Kf_ptr   = Kf_gps;
            meas_dim = 13;
        } else {
            H_ptr    = H_nogps_full;
            Kf_ptr   = Kf_nogps;
            meas_dim = 10;
        }

        // -----------------------------------------------------------------
        // 6. Prediction: Xpre = A*X + B*U 
        // -----------------------------------------------------------------
        float Xpre[18]  = {0};
        float tmp18[18] = {0};
        float bu18[18]  = {0};

        float delta_X[18];
        float delta_U[4];
        for (int i = 0; i < 18; i++) delta_X[i] = X[i] - X_EQ[i];
        for (int i = 0; i < 4;  i++) delta_U[i] = U[i] - U_EQ[i];


        dspm_mult_f32(A.data, delta_X,    tmp18, 18, 18, 1);  // A(18×18) * delta_X(18×1)
        dspm_mult_f32(B.data, delta_U,    bu18,  18,  4, 1);  // B(18×4)  * delta_U(4×1)
        for (int i = 0; i < 18; i++) Xpre[i] = tmp18[i] + bu18[i];

        // -----------------------------------------------------------------
        // 7. Innovation: innov = Z - H*Xpre
        // -----------------------------------------------------------------
        float HXpre[13] = {0};
        float innov[13] = {0};

        dspm_mult_f32(H_ptr, Xpre, HXpre, meas_dim, 18, 1);  // H(m×18) * Xpre(18×1)
        for (int i = 0; i < meas_dim; i++) innov[i] = Z[i] - HXpre[i];

        // Row 9 is barometric altitude, which only changes at 2 Hz. Feeding the
        // same value at 100 Hz would apply the baro gain 50 times per sample and
        // drag z toward a half-second-old altitude, so drop stale innovations.
        if (!baro_fresh) innov[9] = 0.0f;

        // -----------------------------------------------------------------
        // 8. Update: X = Xpre + Kf*innov
        //    No gravity correction: BNO08x linear_accel is already gravity-free.
        // -----------------------------------------------------------------
        float Kf_innov[18] = {0};

        dspm_mult_f32(Kf_ptr, innov, Kf_innov, 18, meas_dim, 1);  // Kf(18×m) * innov(m×1)
        for (int i = 0; i < 18; i++) X[i] = Xpre[i] + Kf_innov[i];

        // -----------------------------------------------------------------
        // 8b. Divergence guard: drop non-finite or non-physical components
        //     instead of publishing them. Without GPS the horizontal position is
        //     unobservable, so this filter can and does run away; the controller
        //     and the ground station must never see 1e30 m.
        // -----------------------------------------------------------------
        {
            static int64_t last_guard_log_us = 0;
            bool rejected = false;

            for (int i = 0; i < 18; i++) {
                if (!std::isfinite(X[i])) {
                    X[i] = 0.0f;
                    rejected = true;
                }
            }
            for (int i = 0; i < 3; i++) {
                if (!(fabsf(X[i]) <= POSITION_LIMIT_M)) {
                    X[i] = 0.0f;
                    rejected = true;
                }
                if (!(fabsf(X[3 + i]) <= ATTITUDE_LIMIT_RAD)) {
                    X[3 + i] = 0.0f;
                    rejected = true;
                }
                if (!(fabsf(X[6 + i]) <= VELOCITY_LIMIT_MPS)) {
                    X[6 + i] = 0.0f;
                    rejected = true;
                }
            }

            const int64_t now_us = esp_timer_get_time();
            if (rejected && (now_us - last_guard_log_us) > 1000000LL) {
                last_guard_log_us = now_us;
                ESP_LOGE(TAG,
                         "State estimator divergence rejected; "
                         "reset the offending position/velocity/attitude states");
            }
        }

        // -----------------------------------------------------------------
        // 9. Write estimated state to globals
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        latest_position.x = static_cast<double>(X[0]);
        latest_position.y = static_cast<double>(X[1]);
        latest_position.z = static_cast<double>(X[2]);
        latest_velocity.x = static_cast<double>(X[6]);
        latest_velocity.y = static_cast<double>(X[7]);
        latest_velocity.z = static_cast<double>(X[8]);
        latest_kalman_attitude_deg.x = static_cast<double>(X[3] * rad2deg);
        latest_kalman_attitude_deg.y = static_cast<double>(X[4] * rad2deg);
        latest_kalman_attitude_deg.z = static_cast<double>(X[5] * rad2deg);
        portEXIT_CRITICAL(&global_spinlock);

        ++rate_iterations;
        const int64_t rate_now_us = esp_timer_get_time();
        if ((rate_now_us - rate_window_start_us) >= 5000000LL) {
            const float elapsed_s = (rate_now_us - rate_window_start_us) / 1e6f;
            ESP_LOGI(TAG, "State estimation running at %.1f Hz (target %u Hz)",
                     rate_iterations / elapsed_s, 1000u / dt_ms);
            rate_iterations = 0;
            rate_window_start_us = rate_now_us;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(dt_ms));
    }
}

// Position controller (LQR outer loop) — runs at POS_CTRL_PERIOD_MS
//
// Reads x, y, vx, vy, yaw from the Kalman filter globals.
// Computes:  output = K_pos * [x_err, y_err, vx_err, vy_err, int_x, int_y]'
// Writes:    U_pos.roll / U_pos.pitch — desired angles [rad] for the hover controller.
//
// State error is rotated into the body frame using the current yaw before the
// LQR gain is applied (hover assumption: roll ≈ 0, pitch ≈ 0).
void position_controller(void *pvParameters)
{
    // Task timing — CONTROL_LOOP_INTERVAL must equal PERIOD_MS / 1000
    constexpr uint32_t PERIOD_MS            = 20;       // 50 Hz
    constexpr float    CONTROL_LOOP_INTERVAL = 0.02f;   // [s]  matches PERIOD_MS

    // limit integral values - TO TUNE
    constexpr float pos_int_limit = 0.5f;


    constexpr float deg2rad = static_cast<float>(M_PI / 180.0);

    // Output saturation: ±10 degrees in roll / pitch
    constexpr float OUT_LIMIT = 10.0f * deg2rad;

    // K_pos (2×6) — LQR gain matrix, row-major
    // output = K_pos * [x_err, y_err, vx_err, vy_err, int_x_err, int_y_err]'
    // Fly-test: gains intentionally zero — no closed-loop position control yet.
    static const float K_pos[2 * 6] = {0};

    // SP_pos (6×1) — position setpoint; all zeros = hover at origin
    static const float SP_pos[6] = {0, 0, 0, 0, 0, 0};

    // Integral accumulators (persist across iterations)
    static float error_integral_x = 0.0f;
    static float error_integral_y = 0.0f;
    uint32_t handled_reset_generation = flight_state_reset_generation.load();

    // Fixed 20 ms cadence; CONTROL_LOOP_INTERVAL assumes exactly this period.
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        const uint32_t requested_reset = flight_state_reset_generation.load();
        if (estop_triggered.load()
            || requested_reset != handled_reset_generation) {
            error_integral_x = 0.0f;
            error_integral_y = 0.0f;
            portENTER_CRITICAL(&global_spinlock);
            U_pos = {0.0f, 0.0f};
            portEXIT_CRITICAL(&global_spinlock);
            handled_reset_generation = requested_reset;
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
            continue;
        }

        // -----------------------------------------------------------------
        // 1. Read Kalman filter outputs under spinlock
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        float x   = static_cast<float>(latest_position.x);
        float y   = static_cast<float>(latest_position.y);
        float vx  = static_cast<float>(latest_velocity.x);
        float vy  = static_cast<float>(latest_velocity.y);
        float yaw = latest_euler_data.z * deg2rad; // deg → rad
        portEXIT_CRITICAL(&global_spinlock);

        // -----------------------------------------------------------------
        // 2. Build state and compute error = SP_pos - X_pos
        // -----------------------------------------------------------------
        float X_pos[6] = {x, y, vx, vy, 0.0f, 0.0f};
        float error[6];
        for (int i = 0; i < 6; i++) error[i] = SP_pos[i] - X_pos[i];

        // -----------------------------------------------------------------
        // 3. Rotate position and velocity errors to body frame
        //    (yaw rotation only — valid under hover assumption roll≈0, pitch≈0)
        //    Intermediate values saved so each rotation uses original components.
        // -----------------------------------------------------------------
        float cyaw = cosf(yaw), syaw = sinf(yaw);

        float ex  = error[0]*cyaw + error[1]*syaw;
        float ey  = error[1]*cyaw - error[0]*syaw;
        float evx = error[2]*cyaw + error[3]*syaw;
        float evy = error[3]*cyaw - error[2]*syaw;
        error[0] = ex;
        error[1] = ey;
        error[2] = evx;
        error[3] = evy;

        // -----------------------------------------------------------------
        // 4. Euler-integrate x/y errors; clamp to prevent windup
        // -----------------------------------------------------------------
        error_integral_x += error[0] * CONTROL_LOOP_INTERVAL;
        error_integral_y += error[1] * CONTROL_LOOP_INTERVAL;

        error_integral_x = limit_f(error_integral_x, -pos_int_limit, pos_int_limit);
        error_integral_y = limit_f(error_integral_y, -pos_int_limit, pos_int_limit);

        error[4] = error_integral_x;
        error[5] = error_integral_y;

        // -----------------------------------------------------------------
        // 5. LQR: output (2×1) = K_pos (2×6) * error (6×1)
        // -----------------------------------------------------------------
        float output[2] = {0.0f, 0.0f};
        dspm_mult_f32(K_pos, error, output, 2, 6, 1);

        // Clamp output to ±10° in roll and pitch
        output[0] = limit_f(output[0], -OUT_LIMIT, OUT_LIMIT);
        output[1] = limit_f(output[1], -OUT_LIMIT, OUT_LIMIT);

        // -----------------------------------------------------------------
        // 6. Publish U_pos for the hover controller
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        U_pos.roll  = output[0];
        U_pos.pitch = output[1];
        portEXIT_CRITICAL(&global_spinlock);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

// Hover controller (LQR inner loop) — runs at 50 Hz
//
// Reads roll, pitch, yaw [rad], gx, gy, gz [rad/s] from IMU globals;
//        z [m], vz [m/s] from KF globals; U_pos from position controller.
//
// State error (9×1): [roll, pitch, yaw, gx, gy, gz, z, vz, int_z]
//   SP_hover[0..1] are augmented by U_pos.roll/pitch each iteration.
//
// LQR:        lqr_out (4×1) = K_hov (4×9) * error (9×1)
//             lqr_out = [F1, F2, F3, Mz]
//
// Actuation mapping (thrust geometry):
//   F_norm  = ||[F1, F2, F3]||
//   alpha_1 = asin(F2 / F_norm)
//   alpha_2 = acos(F3 / sqrt(F1² + F3²))
//   omega_1 = sqrt(F_norm / Kt)
//   lambda  = 1 - Mz / (c * F3)
//   omega_2 = sqrt(|lambda * F_norm| / Kt)
//
// Writes result to U_hov global.
void hover_controller(void *pvParameters)
{
    constexpr uint32_t PERIOD_MS             = 20;      // 50 Hz
#if !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
    constexpr float    CONTROL_LOOP_INTERVAL = 0.02f;   // [s]
#endif

    constexpr float deg2rad = static_cast<float>(M_PI / 180.0);

    // Actuation mapping constants used by the normal hover controller. The
    // temporary 1:1 gimbal mapping test bypasses this force conversion.
#if !GIMBAL_ATTITUDE_MAPPING_TEST_MODE
    constexpr float KT_ACT = 0.021f;  // thrust coefficient [N/(rad/s)²]
    constexpr float C_ARM  = 0.1f;    // gimbal moment arm [m] — matches KF ARM / David's Simulink a = 0.1
#endif

    // Anti-windup throttle threshold — PLACEHOLDER for the future
    // closed-loop altitude/thrust mode.
#if !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
    constexpr float MAX_THROTTLE   = 0.0f;  // maximum throttle value
    constexpr float DSHOT_THROTTLE = 0.0f;  // current throttle PLACEHOLDER
#endif

    // K_hov (4×9) — LQR gain matrix, row-major
    // lqr_out = K_hov * [roll_err, pitch_err, yaw_err, gx_err, gy_err, gz_err, z_err, vz_err, int_z_err]'
    // Tuned hover gains. Each row produces one of [F1, F2, F3, Mz].
#if !GIMBAL_ATTITUDE_MAPPING_TEST_MODE
    static const float K_hov[4 * 9] = {
         0.0000f,  0.0000f, -0.0000f, -17.3205f, -0.0000f,  0.0000f, -6.6814f, -0.0000f,  0.0000f,
         0.0000f,  0.0000f, 17.3205f,  -0.0000f,  0.0000f,  6.6814f, -0.0000f,  0.0000f,  0.0000f,
        11.0254f,  5.2077f, -0.0000f,   0.0000f,  0.6235f, -0.0000f,  0.0000f,  1.9492f,  6.9881f,
        -0.0262f, -0.0117f,  0.0000f,   0.0000f,  0.0625f, -0.0000f, -0.0000f,  0.1946f, -0.0167f,
    };
#endif

    // SP_hover (9×1) — hover setpoint; all zeros (level attitude, hold position)
    // SP_hover[0] and [1] are augmented by U_pos each iteration.
    static const float SP_hover[9] = {0};

    // Altitude integral accumulator for the future closed-loop thrust mode.
#if !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
    static float error_integral_z = 0.0f;
#endif
    uint32_t handled_reset_generation = flight_state_reset_generation.load();
    int64_t last_control_log_us = 0;

    // Fixed 20 ms cadence.
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        const uint32_t requested_reset = flight_state_reset_generation.load();
        if (estop_triggered.load()
            || requested_reset != handled_reset_generation) {
#if !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
            error_integral_z = 0.0f;
#endif
            portENTER_CRITICAL(&global_spinlock);
            U_hov = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
            portEXIT_CRITICAL(&global_spinlock);
            handled_reset_generation = requested_reset;
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
            continue;
        }

        // -----------------------------------------------------------------
        // 1. Read sensor data under spinlock
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        float roll  = latest_euler_data.x * deg2rad;
        float pitch = latest_euler_data.y * deg2rad;
        float yaw   = latest_euler_data.z * deg2rad;
        float gx    = static_cast<float>(latest_ang_velocity_data.x);
        float gy    = static_cast<float>(latest_ang_velocity_data.y);
        float gz    = static_cast<float>(latest_ang_velocity_data.z);
        float z     = static_cast<float>(latest_position.z);
        float vz    = static_cast<float>(latest_velocity.z);
#if !GIMBAL_ATTITUDE_MAPPING_TEST_MODE && !MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
        float upos_roll  = U_pos.roll;
        float upos_pitch = U_pos.pitch;
#endif
        attitude_reference_t reference = attitude_reference;
        portEXIT_CRITICAL(&global_spinlock);

        // -----------------------------------------------------------------
        // 2. Build reference: SP_hover augmented by position controller output
        // -----------------------------------------------------------------
        float ref[9];
        for (int i = 0; i < 9; i++) ref[i] = SP_hover[i];
#if GIMBAL_ATTITUDE_MAPPING_TEST_MODE || MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
        // The mapping test and first tethered-flight mode both deliberately
        // exclude horizontal-position commands. K_pos remains zero, and this
        // explicit bypass also prevents a failed estimator's NaN from leaking
        // through IEEE-754 zero-matrix multiplication into the attitude loop.
        ref[0] += reference.roll;                 // desired roll  [rad]
        ref[1] += reference.pitch;                // desired pitch [rad]
#else
        ref[0] += reference.roll + upos_roll;     // desired roll  [rad]
        ref[1] += reference.pitch + upos_pitch;   // desired pitch [rad]
#endif
        ref[2] += reference.yaw;                  // desired yaw   [rad]

        // -----------------------------------------------------------------
        // 3. Build state and compute error = ref - X
        // -----------------------------------------------------------------
        float X_hov[9] = {roll, pitch, yaw, gx, gy, gz, z, vz, 0.0f};
        float error[9];
        for (int i = 0; i < 9; i++) error[i] = ref[i] - X_hov[i];

        // Wrap yaw error
        if (error[2] > static_cast<float>(M_PI))
            error[2] -= 2.0f * static_cast<float>(M_PI);
        else if (error[2] < -static_cast<float>(M_PI))
            error[2] += 2.0f * static_cast<float>(M_PI);

        // -----------------------------------------------------------------
        // 4. Altitude integral with anti-windup. The first tethered-flight
        //    mode is manual-throttle/attitude-only, so altitude states are
        //    deliberately removed from the actuator command.
        // -----------------------------------------------------------------
#if MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
        error[6] = 0.0f;
        error[7] = 0.0f;
        error[8] = 0.0f;
#else
        float error_z = error[6];
        if (DSHOT_THROTTLE < MAX_THROTTLE || error_z < 0.0f) {
            error_integral_z += error_z * CONTROL_LOOP_INTERVAL;
        }
        error[8] = error_integral_z;
#endif

        float alpha_1 = 0.0f;
        float alpha_2 = 0.0f;
        float omega_1 = 0.0f;
        float omega_2 = 0.0f;
        float lambda  = 1.0f;

#if GIMBAL_ATTITUDE_MAPPING_TEST_MODE
        // Exact 1:1 direction test using the small-angle vehicle model:
        //   +alpha1 creates -roll acceleration
        //   +alpha2 creates -pitch acceleration
        // Therefore a positive displacement from the captured attitude needs
        // an equal positive gimbal angle to create a restoring acceleration.
        // Yaw is observable in the log but is not controllable by either of
        // the two gimbal axes; normal flight uses differential motor torque.
        alpha_1 = -error[0]; // measured roll  - captured roll
        alpha_2 = -error[1]; // measured pitch - captured pitch
#else
        // -----------------------------------------------------------------
        // 5. LQR: lqr_out (4×1) = K_hov (4×9) * error (9×1)
        //    lqr_out = [F1, F2, F3, Mz]
        // -----------------------------------------------------------------
        float lqr_out[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        dspm_mult_f32(K_hov, error, lqr_out, 4, 9, 1);

        float F1 = lqr_out[0];
        float F2 = lqr_out[1];
        float F3 = lqr_out[2];
        float Mz = lqr_out[3];

        // -----------------------------------------------------------------
        // 6. Actuation mapping: [F1, F2, F3, Mz] → [alpha1, alpha2, omega1, omega2, lambda]
        // -----------------------------------------------------------------
        float F_norm  = sqrtf(F1*F1 + F2*F2 + F3*F3);
        // Guard against the zero-gain case (K_hov = 0 until LQR gains are
        // tuned): with no net force commanded the inverse mapping below would
        // divide 0/0 and produce NaNs that would poison the Kalman filter.
        if (F_norm > 1e-6f) {
            alpha_1 = asinf(F2 / F_norm);
            float f13 = sqrtf(F1*F1 + F3*F3);
            if (f13 > 1e-6f) {
                alpha_2 = acosf(F3 / f13);
            }
            omega_1 = sqrtf(F_norm / KT_ACT);
            if (fabsf(F3) > 1e-6f) {
                lambda = 1.0f - (Mz / (C_ARM * F3));
            }
            float F_2norm = lambda * F_norm;
            omega_2 = sqrtf(fabsf(F_2norm) / KT_ACT);
        }
#endif

#if MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
        // Motor thrust is deliberately commanded by the ground station in
        // this mode. Do not publish unrealized motor-speed requests into the
        // estimator or imply that altitude control is active.
        omega_1 = 0.0f;
        omega_2 = 0.0f;
#endif

        // Publish the deflection that can actually reach the servos, rather
        // than allowing the estimator to consume an unclamped request while
        // the PCA9685 actuator silently applies a smaller angle.
        const float servo1_limit_rad = servo_max_deflection_1_deg * deg2rad;
        const float servo2_limit_rad = servo_max_deflection_2_deg * deg2rad;
        alpha_1 = limit_f(alpha_1, -servo1_limit_rad, servo1_limit_rad);
        alpha_2 = limit_f(alpha_2, -servo2_limit_rad, servo2_limit_rad);

        // -----------------------------------------------------------------
        // 7. Publish actuation output
        // -----------------------------------------------------------------
        portENTER_CRITICAL(&global_spinlock);
        U_hov.alpha1 = alpha_1;
        U_hov.alpha2 = alpha_2;
        U_hov.omega1 = omega_1;
        U_hov.omega2 = omega_2;
        U_hov.lambda = lambda;
        portEXIT_CRITICAL(&global_spinlock);

        const int64_t now_us = esp_timer_get_time();
        if ((now_us - last_control_log_us) >= 500000) {
            constexpr float RAD_TO_DEG = 180.0f / static_cast<float>(M_PI);
            const float alpha1_deg = alpha_1 * RAD_TO_DEG;
            const float alpha2_deg = alpha_2 * RAD_TO_DEG;
#if GIMBAL_ATTITUDE_MAPPING_TEST_MODE
            ESP_LOGI(TAG,
                     "Gimbal map test: displacement roll=%.2f pitch=%.2f yaw=%.2f deg; gimbal1=%.2f gimbal2=%.2f deg; channel0=%.2f channel7=%.2f deg; motors=0%%",
                     -error[0] * RAD_TO_DEG,
                     -error[1] * RAD_TO_DEG,
                     -error[2] * RAD_TO_DEG,
                     alpha1_deg,
                     alpha2_deg,
                     servo_midpoint_1_deg + servo_direction_1 * alpha1_deg,
                     servo_midpoint_2_deg + servo_direction_2 * alpha2_deg);
#else
            ESP_LOGI(TAG,
                     "Attitude control: error roll=%.2f pitch=%.2f yaw=%.2f deg; gimbal1=%.2f gimbal2=%.2f deg; channel0=%.2f channel7=%.2f deg; manual throttle=%u%%",
                     error[0] * RAD_TO_DEG,
                     error[1] * RAD_TO_DEG,
                     error[2] * RAD_TO_DEG,
                     alpha1_deg,
                     alpha2_deg,
                     servo_midpoint_1_deg + servo_direction_1 * alpha1_deg,
                     servo_midpoint_2_deg + servo_direction_2 * alpha2_deg,
                     motor_power_percent.load());
#endif
            last_control_log_us = now_us;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

void esp_now_task(void *pvParameters)
{
    // Hold a fixed 100 Hz cadence instead of sleeping 10 ms after every send,
    // which made the real rate depend on how long each send took.
    TickType_t last_wake = xTaskGetTickCount();
    while(1) {
        // Send telemetry regardless of ESTOP status so the UI can show state
        esp_now_send_data();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

void bmp390_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    while (1)
    {
        double t, p, a;
        esp_err_t result = bmp390_get_data(&t, &p, &a);

        if (result == ESP_OK) {
            portENTER_CRITICAL(&global_spinlock);
            temperature = t;
            pressure = p;
            altitude = a;
            portEXIT_CRITICAL(&global_spinlock);

            // Tell the state estimator this is a new baro sample (2 Hz).
            baro_sample_count.fetch_add(1);

            if (!estop_triggered) {
                ESP_LOGI(TAG, "Temperature: %.2f °C, Pressure: %.2f Pa, Altitude: %.2f m", t, p, a);
            }
        } else {
            if (!estop_triggered) {
                ESP_LOGE(TAG, "Failed to read data from BMP390 sensor");
            }
        } 
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500)); // 2 Hz baro samples
    }
}

void servo_test_via_serial_blocking()
{
    setvbuf(stdin, NULL, _IONBF, 0);
    ESP_LOGW(TAG, "SERVO_TERMINAL_TEST_MODE enabled for PCA9685 channel %d",
             SERVO_TERMINAL_TEST_CHANNEL);
    ESP_LOGW(TAG, "Motors, IMU, GPS, ESP-NOW, BMP390, and control tasks are bypassed");
    ESP_LOGI(TAG, "Enter an angle from 0 to 180, then press Enter (example: 90)");
    ESP_LOGI(TAG, "Enter 'off' to disable the servo pulse, or 'help' for instructions");

    char line[64] = {0};
    size_t idx = 0;

    while (1) {
        int ch = getchar();
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (ch == '\r' || ch == '\n') {
            if (idx == 0) {
                continue;
            }

            line[idx] = '\0';
            idx = 0;

            if (strcmp(line, "off") == 0) {
                esp_err_t err =
                    pca9685_set_channel_off(SERVO_TERMINAL_TEST_CHANNEL);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to disable servo channel %d: %s",
                             SERVO_TERMINAL_TEST_CHANNEL,
                             esp_err_to_name(err));
                } else {
                    ESP_LOGI(TAG, "Servo channel %d output disabled",
                             SERVO_TERMINAL_TEST_CHANNEL);
                }
                continue;
            }

            if (strcmp(line, "help") == 0) {
                ESP_LOGI(TAG, "Type one angle from 0 to 180, or type 'off'");
                continue;
            }

            int angle = -1;
            char extra = '\0';
            if (sscanf(line, "%d %c", &angle, &extra) != 1) {
                ESP_LOGW(TAG, "Invalid input. Type an angle from 0 to 180, or 'off'");
                continue;
            }

            if (angle < 0 || angle > 180) {
                ESP_LOGW(TAG, "Invalid angle %d. Allowed range: 0-180", angle);
                continue;
            }

            esp_err_t err = pca9685_set_servo_angle(
                SERVO_TERMINAL_TEST_CHANNEL, (float)angle);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to move servo channel %d to %d deg: %s",
                         SERVO_TERMINAL_TEST_CHANNEL, angle,
                         esp_err_to_name(err));
                continue;
            }

            ESP_LOGI(TAG, "Moved servo channel %d to %d deg",
                     SERVO_TERMINAL_TEST_CHANNEL, angle);
            continue;
        }

        if (ch == '\b' || ch == 127) {
            if (idx > 0) {
                idx--;
            }
            continue;
        }

        if (!isprint((unsigned char)ch)) {
            continue;
        }

        if (idx < (sizeof(line) - 1)) {
            line[idx++] = (char)ch;
        } else {
            idx = 0;
            ESP_LOGW(TAG, "Input too long. Type an angle from 0 to 180, or 'off'");
        }
    }
}

extern "C" void app_main(void)
{
#if SERVO_TERMINAL_TEST_MODE
    ESP_LOGW(TAG, "Starting isolated PCA9685 terminal servo test");

    // This test bypasses normal startup, so it must independently power the
    // FeatherWing's STEMMA QT/I2C rail before initializing the bus.
    gpio_reset_pin(GPIO_NUM_2);
    gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_2, 1);
    vTaskDelay(pdMS_TO_TICKS(1000));

    esp_err_t i2c_result = i2c_master_init();
    if (i2c_result != ESP_OK) {
        ESP_LOGE(TAG, "I2C initialization failed: %s",
                 esp_err_to_name(i2c_result));
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    esp_err_t pca_result = pca9685_init();
    if (pca_result != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 initialization failed: %s",
                 esp_err_to_name(pca_result));
        return;
    }

    // Release every output so no stale PCA9685 channel can move a servo.
    // Nothing moves until the operator enters an angle in the terminal.
    for (uint8_t channel = 0; channel < 16; channel++) {
        esp_err_t off_result = pca9685_set_channel_off(channel);
        if (off_result != ESP_OK) {
            ESP_LOGE(TAG, "Failed to disable servo channel %u before test: %s",
                     channel, esp_err_to_name(off_result));
            return;
        }
    }
    servo_test_via_serial_blocking();
    ESP_LOGE(TAG, "Servo terminal test stopped unexpectedly; motors remain disabled");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif MOTOR_WIRING_TEST_MODE
    ESP_LOGW(TAG, "MOTOR_WIRING_TEST_MODE enabled: starting combined motor/servo bench test");
    ESP_LOGW(TAG, "IMU, GPS, ESP-NOW, BMP390, and control tasks are bypassed");

    // Initialize the FeatherWing independently because normal startup is
    // bypassed in this isolated test mode.
    gpio_reset_pin(GPIO_NUM_2);
    gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_2, 1);
    vTaskDelay(pdMS_TO_TICKS(1000));

    esp_err_t i2c_result = i2c_master_init();
    if (i2c_result != ESP_OK) {
        ESP_LOGE(TAG, "Motor/servo test I2C initialization failed: %s",
                 esp_err_to_name(i2c_result));
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    esp_err_t pca_result = pca9685_init();
    if (pca_result != ESP_OK) {
        ESP_LOGE(TAG, "Motor/servo test PCA9685 initialization failed: %s",
                 esp_err_to_name(pca_result));
        return;
    }

    // Centre the gimbal before beginning the ESC's five-second zero-throttle
    // arming period. A zero deflection maps to the configured 110/80 degree
    // physical servo midpoints.
    esp_err_t servo_result = tvc_servos_set_deflection_rad(0.0f, 0.0f);
    if (servo_result != ESP_OK) {
        ESP_LOGE(TAG, "Failed to centre TVC servos before motor arming: %s",
                 esp_err_to_name(servo_result));
        tvc_servo_outputs_disable();
        return;
    }
    ESP_LOGI(TAG, "TVC servos centred at %.1f and %.1f degrees",
             servo_midpoint_1_deg, servo_midpoint_2_deg);
    vTaskDelay(pdMS_TO_TICKS(MOTOR_WIRING_TEST_SERVO_CENTER_SETTLE_MS));

    estop_triggered = false;
    last_gs_msg_time = 0;

    BaseType_t motor_task = xTaskCreatePinnedToCore(init_2_motors, "motor_test", 4096, NULL, 3, NULL, APP_CPU_NUM);
    if (motor_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create motor wiring test task!");
        estop_triggered = true;
        tvc_servo_outputs_disable();
        return;
    }
    ESP_LOGI(TAG, "Motor wiring test task started; waiting for first successful 5%% frame");

    const int64_t throttle_deadline_us =
        esp_timer_get_time() + (MOTOR_ARM_ZERO_HOLD_MS + 5000LL) * 1000LL;
    while (!motor_wiring_test_throttle_active()
           && esp_timer_get_time() < throttle_deadline_us) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (!motor_wiring_test_throttle_active()) {
        ESP_LOGE(TAG, "Motor test did not reach 5%% throttle before timeout; aborting");
        abort_motor_wiring_test();
        estop_triggered = true;
        tvc_servo_outputs_disable();
        while (true) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGW(TAG,
             "Both motors running at %d%%; starting servo sweeps of +/-%d degrees",
             MOTOR_WIRING_TEST_THROTTLE_PERCENT,
             MOTOR_WIRING_TEST_SERVO_AMPLITUDE_DEG);
    ESP_LOGI(TAG,
             "Servo 1 period: %.1f s; servo 2 period: %.1f s; combined pattern: 70 s",
             MOTOR_WIRING_TEST_SERVO_1_PERIOD_MS / 1000.0f,
             MOTOR_WIRING_TEST_SERVO_2_PERIOD_MS / 1000.0f);

    constexpr float DEG_TO_RAD = static_cast<float>(M_PI) / 180.0f;
    constexpr float TWO_PI = 2.0f * static_cast<float>(M_PI);
    constexpr float SERVO_1_PERIOD_S =
        MOTOR_WIRING_TEST_SERVO_1_PERIOD_MS / 1000.0f;
    constexpr float SERVO_2_PERIOD_S =
        MOTOR_WIRING_TEST_SERVO_2_PERIOD_MS / 1000.0f;
    const int64_t sweep_start_us = esp_timer_get_time();
    int64_t last_log_us = sweep_start_us - 1000000LL;

    while (motor_wiring_test_throttle_active()) {
        const int64_t now_us = esp_timer_get_time();
        const float elapsed_s =
            static_cast<float>(now_us - sweep_start_us) / 1000000.0f;
        const float servo1_deflection_deg = MOTOR_WIRING_TEST_SERVO_AMPLITUDE_DEG
            * sinf(TWO_PI * elapsed_s / SERVO_1_PERIOD_S);
        const float servo2_deflection_deg = MOTOR_WIRING_TEST_SERVO_AMPLITUDE_DEG
            * sinf(TWO_PI * elapsed_s / SERVO_2_PERIOD_S);

        servo_result = tvc_servos_set_deflection_rad(
            servo1_deflection_deg * DEG_TO_RAD,
            servo2_deflection_deg * DEG_TO_RAD);
        if (servo_result != ESP_OK) {
            ESP_LOGE(TAG, "Servo sweep failed: %s; aborting motor test",
                     esp_err_to_name(servo_result));
            abort_motor_wiring_test();
            break;
        }

        if ((now_us - last_log_us) >= 1000000LL) {
            ESP_LOGI(TAG,
                     "Bench sweep: servo1=%.1f deg, servo2=%.1f deg",
                     servo_midpoint_1_deg
                         + servo_direction_1 * servo1_deflection_deg,
                     servo_midpoint_2_deg
                         + servo_direction_2 * servo2_deflection_deg);
            last_log_us = now_us;
        }

        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz servo update
    }

    estop_triggered = true;
    abort_motor_wiring_test();
    tvc_servo_outputs_disable();
    ESP_LOGE(TAG, "Combined motor/servo bench test aborted; motor zeroed and servos disabled");
    while (true) vTaskDelay(pdMS_TO_TICKS(1000));
#else
#if MANUAL_THROTTLE_ATTITUDE_ONLY_MODE
#if GIMBAL_ATTITUDE_MAPPING_TEST_MODE
    ESP_LOGW(TAG,
             "Gimbal attitude mapping test: ARM captures neutral; roll->gimbal1 and pitch->gimbal2 at 1:1; motors locked at 0%%");
#else
    ESP_LOGW(TAG,
             "Flight mode: manual ground-station throttle with closed-loop TVC attitude control");
    ESP_LOGW(TAG,
             "Altitude actuation, controller motor-speed output, and horizontal-position control are disabled");
#endif
#endif

    //enable power to the STEMMA QT connector (I2C power) early
    ESP_LOGI(TAG, "Enabling STEMMA QT power (GPIO 2)...");
    gpio_reset_pin(GPIO_NUM_2);
    gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_2, 1);
    ESP_LOGI(TAG, "STEMMA QT power enabled. Waiting 1000ms for sensors to stabilize...");
    vTaskDelay(pdMS_TO_TICKS(1000)); 

    //initialise I2C with error checking
    esp_err_t i2c_result = i2c_master_init();
    if (i2c_result == ESP_OK) {
        ESP_LOGI(TAG, "I2C initialized successfully");
    } else {
        ESP_LOGE(TAG, "I2C initialization failed: %s", esp_err_to_name(i2c_result));
        return;
    }
    
    vTaskDelay(pdMS_TO_TICKS(100)); //Let I2C stabilise
    
    esp_err_t pca_result = pca9685_init();
    if (pca_result != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 initialization failed: %s",
                 esp_err_to_name(pca_result));
        return;
    }

    // Normal startup begins ESTOP'd. Explicitly remove pulses from both TVC
    // channels now so a separately powered PCA9685 cannot retain stale output
    // while the remaining sensors and control tasks initialize.
    esp_err_t servo1_off_result =
        pca9685_set_channel_off(TVC_SERVO_1_CHANNEL);
    esp_err_t servo2_off_result =
        pca9685_set_channel_off(TVC_SERVO_2_CHANNEL);
    if (servo1_off_result != ESP_OK || servo2_off_result != ESP_OK) {
        ESP_LOGE(TAG,
                 "Failed to disable TVC servos during startup (servo1: %s, servo2: %s)",
                 esp_err_to_name(servo1_off_result),
                 esp_err_to_name(servo2_off_result));
        return;
    }

    if (servo_testing_mode.load()) {
        ESP_LOGW(TAG, "servo_testing_mode=true. Entering blocking servo test loop before other init.");
        servo_test_via_serial_blocking();
        ESP_LOGE(TAG, "Safety lock: servo test mode returned unexpectedly. Halting initialization.");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    esp_err_t bmp_result = bmp390_init();
    if (bmp_result != ESP_OK) {
        ESP_LOGE(TAG, "BMP390 initialization failed: %s",
                 esp_err_to_name(bmp_result));
        return;
    }

    ESP_LOGI(TAG, "Calibrating launch altitude; keep the vehicle stationary...");
    bmp_result = bmp390_calibrate_altitude_zero(20, 50);
    if (bmp_result != ESP_OK) {
        ESP_LOGE(TAG, "Launch-altitude calibration failed: %s",
                 esp_err_to_name(bmp_result));
        return;
    }
    init_espnow_sender();
    init_current_sense();

    // Start UART for GPS and hook the correction callback
    Uart::init();
    WIFI::set_correction_callback(on_correction_received);
    xTaskCreate(Uart::rx_gngga_task, "uart_rx_gngga_task", 1024 * 8, NULL, configMAX_PRIORITIES - 2, NULL);

    ESP_LOGI(TAG, "Waiting for IMU power-up...");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "Calling imu_init()...");
    imu_init();

    // Create the vector logging task with higher stack
    //todo temp disable here

    BaseType_t measure_datarate_result = xTaskCreatePinnedToCore(measure_datarate, "measure datarate", 8192, NULL, 1, NULL, APP_CPU_NUM);
    if (measure_datarate_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create vector logging task!");
    } else {
        ESP_LOGI(TAG, "Vector logging task started.");
    }
    vTaskDelay(pdMS_TO_TICKS(100)); // Give task time to start
    
    // Launch state estimation task
    BaseType_t state_estimation_task = xTaskCreatePinnedToCore(state_estimation, "state estimation", 8192, NULL, 2, NULL, APP_CPU_NUM);
    if(state_estimation_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create state estimation task; actuator startup aborted");
        return;
    } else {
        ESP_LOGI(TAG, "State estimation task started.");
    }

    // Launch position controller task (LQR outer loop, 50 Hz)
    BaseType_t pos_ctrl_task = xTaskCreatePinnedToCore(position_controller, "pos_ctrl", 4096, NULL, 2, NULL, APP_CPU_NUM);
    if(pos_ctrl_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create position controller task; actuator startup aborted");
        return;
    } else {
        ESP_LOGI(TAG, "Position controller task started.");
    }

    // Launch hover controller task (LQR inner loop, 50 Hz)
    BaseType_t hov_ctrl_task = xTaskCreatePinnedToCore(hover_controller, "hov_ctrl", 4096, NULL, 2, NULL, APP_CPU_NUM);
    if(hov_ctrl_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create hover controller task; actuator startup aborted");
        return;
    } else {
        ESP_LOGI(TAG, "Hover controller task started.");
    }

    // Keep blocking PCA9685 writes out of the hover-control calculation. The
    // actuator task reads U_hov, applies calibrated servo offsets/limits, and
    // enables outputs only while software ESTOP is clear.
    BaseType_t servo_actuation_task = xTaskCreatePinnedToCore(
        tvc_servo_actuation_task, "tvc_servo_actuation", 4096,
        NULL, 2, NULL, APP_CPU_NUM);
    if (servo_actuation_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create TVC servo actuation task; halting startup");
        return;
    }
    ESP_LOGI(TAG, "TVC servo actuation task started.");

    BaseType_t motor_task = xTaskCreatePinnedToCore(init_2_motors, "initialize 2 motors", 4096, NULL, 3, NULL, APP_CPU_NUM);
    if(motor_task != pdPASS) {
        ESP_LOGE(TAG, "Failed to create motor task!");
    } else {
        ESP_LOGI(TAG, "motor task started.");
    }
    

    //move esp_now_task to CPU 0 to avoid watchdog issues on CPU 1
    BaseType_t esp_now_task_handle = xTaskCreatePinnedToCore(esp_now_task, "esp_now_task", 4096, NULL, 4, NULL, PRO_CPU_NUM);
    if(esp_now_task_handle != pdPASS) {
        ESP_LOGE(TAG, "Failed to create esp_now task!");
    } else {
        ESP_LOGI(TAG, "esp_now task started on CPU 0.");
    } 

    //launch BMP390 sensor task
    BaseType_t bmp390_task_handle = xTaskCreatePinnedToCore(bmp390_task, "bmp390_task", 4096, NULL, 1, NULL, APP_CPU_NUM);
    if(bmp390_task_handle != pdPASS) {
        ESP_LOGE(TAG, "Failed to create BMP390 task!");
    } else {
        ESP_LOGI(TAG, "BMP390 task started.");
    }
        

    while (1)
    {
        //testServo;
        // delay time is irrelevant, we just don't want to trip WDT
        vTaskDelay(pdMS_TO_TICKS(500));
    }
#endif // SERVO_TERMINAL_TEST_MODE / MOTOR_WIRING_TEST_MODE
}
