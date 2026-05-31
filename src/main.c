// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "board_config.h"
#include "motor.h"
#include "encoder.h"
#include "wheel.h"
#include "lidar.h"
#include "robot_state.h"

static const char *TAG = "MAIN";

// ── Shared queues (definitions) ───────────────────────────────────────────────
QueueHandle_t g_perception_queue;
QueueHandle_t g_trajectory_queue;
static int    g_max_tps = 0;

// ── Motor wiring — 4-wheel omni chassis ──────────────────────────────────────
// pwma/pwmb swap per motor corrects physical forward direction at the wiring
// level; no sign logic needed inside motor or kinematic code.
static const motor_config_t k_motors[] = {
  //  { BOARD_MOTOR_M1_PWMA, BOARD_MOTOR_M1_PWMB, BOARD_MOTOR_M1_GROUP },  // left  front
    { BOARD_MOTOR_M2_PWMA, BOARD_MOTOR_M2_PWMB, BOARD_MOTOR_M2_GROUP },  // left  rear
    { BOARD_MOTOR_M3_PWMA, BOARD_MOTOR_M3_PWMB, BOARD_MOTOR_M3_GROUP },  // right front
    { BOARD_MOTOR_M4_PWMA, BOARD_MOTOR_M4_PWMB, BOARD_MOTOR_M4_GROUP },  // right rear
};

// ── Encoder wiring — chan_a/chan_b swap keeps count sign consistent ────────────
static const encoder_config_t k_encoders[] = {
  //  { BOARD_ENC_M1_HA, BOARD_ENC_M1_HB, BOARD_ENC_M1_HB, BOARD_ENC_M1_HA },
    { BOARD_ENC_M2_HB, BOARD_ENC_M2_HA, BOARD_ENC_M2_HA, BOARD_ENC_M2_HB },
    { BOARD_ENC_M3_HB, BOARD_ENC_M3_HA, BOARD_ENC_M3_HA, BOARD_ENC_M3_HB },
    { BOARD_ENC_M4_HB, BOARD_ENC_M4_HA, BOARD_ENC_M4_HA, BOARD_ENC_M4_HB },
};

#define MOTOR_COUNT   (sizeof(k_motors)   / sizeof(k_motors[0]))
#define ENCODER_COUNT (sizeof(k_encoders) / sizeof(k_encoders[0]))

// ── Wheel calibration config ──────────────────────────────────────────────────
#define WHEEL_MAX_TPS   0       // Wheel_CalibrateFreeSpin() overwrites this at runtime
#define WHEEL_DZ_MARGIN 60      // ticks above measured stall (stiction buffer)

static const wheel_config_t k_wheels[] = {
    { 0, 0, WHEEL_MAX_TPS, WHEEL_DZ_MARGIN },
    { 1, 1, WHEEL_MAX_TPS, WHEEL_DZ_MARGIN },
    { 2, 2, WHEEL_MAX_TPS, WHEEL_DZ_MARGIN },
};
#define WHEEL_COUNT  (sizeof(k_wheels) / sizeof(k_wheels[0]))

// ── Planning parameters ───────────────────────────────────────────────────────
#define PLANNING_MAX_ANGLE_STEP_DEG  10.0f   // max heading change per 50 ms cycle
#define PLANNING_DIST_STOP_MM        500     // below this distance: speed = 0
#define PLANNING_DIST_FULL_MM        2000    // at this distance: speed = 50 % max_tps
#define PLANNING_MAX_SPEED_FRAC      0.5f    // fraction of max_tps used as ceiling

// ── Tasks ─────────────────────────────────────────────────────────────────────

static void perception_task(void *arg)
{
    lidar_cloud_t     cloud;
    perception_info_t info;
    TickType_t        last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));

        Lidar_GetCloud(&cloud);
        info.max_dist_angle = cloud.max_dist_angle;
        info.max_dist_mm    = cloud.max_dist_mm;
        xQueueOverwrite(g_perception_queue, &info);
        // ESP_LOGI("perception", "max_dist = %4d mm at %6.1f°",
        //          info.max_dist_mm, info.max_dist_angle);
    }
}

static void planning_task(void *arg)
{
    float             current_angle = 0.0f;
    perception_info_t perc;
    trajectory_info_t traj;

    while (1) {
        xQueueReceive(g_perception_queue, &perc, portMAX_DELAY);

        // Rate-limit angle change along the shortest arc.
        float diff = perc.max_dist_angle - current_angle;
        while (diff >  180.0f) diff -= 360.0f;
        while (diff < -180.0f) diff += 360.0f;
        if      (diff >  PLANNING_MAX_ANGLE_STEP_DEG) diff =  PLANNING_MAX_ANGLE_STEP_DEG;
        else if (diff < -PLANNING_MAX_ANGLE_STEP_DEG) diff = -PLANNING_MAX_ANGLE_STEP_DEG;
        current_angle += diff;
        if (current_angle <    0.0f) current_angle += 360.0f;
        if (current_angle >= 360.0f) current_angle -= 360.0f;

        // Speed proportional to distance; zero below stop threshold.
        int speed = 0;
        if (perc.max_dist_mm > PLANNING_DIST_STOP_MM) {
            float frac = (float)(perc.max_dist_mm - PLANNING_DIST_STOP_MM) /
                         (float)(PLANNING_DIST_FULL_MM - PLANNING_DIST_STOP_MM);
            if (frac > 1.0f) frac = 1.0f;
            speed = (int)(frac * PLANNING_MAX_SPEED_FRAC * g_max_tps);
        }

        // Also stop if the planned heading itself is aimed at a close obstacle.
        // Lidar_GetDistance returns 0 for unvalidated sectors — skip those.
        uint16_t heading_dist = Lidar_GetDistance(current_angle);
        if (heading_dist > 0 && heading_dist < PLANNING_DIST_STOP_MM) {
            speed = 0;
        }
        //ESP_LOGI("planning", "angle = %6.1f°, speed = %4d ticks/s", current_angle, speed);
        traj.angle = current_angle;
        traj.speed = speed;
        xQueueOverwrite(g_trajectory_queue, &traj);
    }
}

// Wheel axle angles (CW from lidar 0°/forward), in radians.
// Wheel 0 at 0°, wheels 1 and 2 at 120° and 240°.
#define CTRL_TIMEOUT_MS  100

static void control_task(void *arg)
{
    trajectory_info_t traj;

    while (1) {
        if (xQueueReceive(g_trajectory_queue, &traj, pdMS_TO_TICKS(CTRL_TIMEOUT_MS))
                != pdTRUE) {
            Wheel_StopAll();
            continue;
        }

        // CW angle convention: vx = forward, vy = left.
        float rad = traj.angle * ((float)M_PI / 180.0f);
        float vx  =  traj.speed * cosf(rad);
        float vy  = -traj.speed * sinf(rad);

        // IK for 3-omniwheel, axles at 0°, 120°, 240° CW.
        int speeds[3];
        speeds[0] = (int)(vy);
        speeds[1] = (int)( 0.866025f * vx - 0.5f * vy);
        speeds[2] = (int)(-0.866025f * vx - 0.5f * vy);

        Wheel_SetSpeedAll(speeds);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
void app_main(void)
{
    ESP_LOGI(TAG, "Starting yahboom-test");

    Lidar_Init(BOARD_LIDAR_UART_NUM, BOARD_LIDAR_TX_GPIO, BOARD_LIDAR_RX_GPIO);

    Motor_Init(k_motors, MOTOR_COUNT);
    Encoder_Init(k_encoders, ENCODER_COUNT);
    Wheel_Init(k_wheels, WHEEL_COUNT, 20);

    while (!Wheel_CalibrateFreeSpin()) {
        ESP_LOGE(TAG, "free-spin failed — check motor wiring");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    // Use the minimum calibrated speed across wheels as the planning reference.
    g_max_tps = Wheel_GetMaxTps(0);
    for (int i = 1; i < (int)WHEEL_COUNT; i++) {
        int tps = Wheel_GetMaxTps(i);
        if (tps < g_max_tps) g_max_tps = tps;
    }
    ESP_LOGI(TAG, "g_max_tps = %d ticks/s", g_max_tps);

    while (!Wheel_CalibrateDZ()) {
        ESP_LOGE(TAG, "dead-zone calibration failed — check motor wiring");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    while (!Wheel_CalibratePID()) {
        ESP_LOGE(TAG, "PID calibration failed — check motors and encoders");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    Wheel_Start();

    g_perception_queue = xQueueCreate(1, sizeof(perception_info_t));
    g_trajectory_queue = xQueueCreate(1, sizeof(trajectory_info_t));

    xTaskCreate(perception_task, "perception", 2048, NULL, 3, NULL);
    xTaskCreate(planning_task,   "planning",   2048, NULL, 2, NULL);
    xTaskCreate(control_task,    "control",    2048, NULL, 3, NULL);
}
