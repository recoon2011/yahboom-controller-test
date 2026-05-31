// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#include "motor.h"

#include "bdc_motor.h"
#include "esp_log.h"

static const char *TAG = "motor";

// Timer: 80 MHz resolution, 25 kHz PWM → 3200 ticks full scale.
#define MOTOR_TIMER_RESOLUTION_HZ  80000000
#define MOTOR_PWM_FREQ_HZ          25000
#define MOTOR_DUTY_TICK_MAX        (MOTOR_TIMER_RESOLUTION_HZ / MOTOR_PWM_FREQ_HZ)  // 3200

static bdc_motor_handle_t s_motors[MOTOR_MAX_COUNT];
static uint32_t           s_dead_zone[MOTOR_MAX_COUNT];
static int                s_count = 0;

void Motor_Init(const motor_config_t *configs, int count)
{
    ESP_LOGI(TAG, "initialising %d motor(s)", count);
    s_count = count;

    for (int i = 0; i < count; i++)
    {
        s_dead_zone[i] = MOTOR_DEAD_ZONE_DEFAULT;

        bdc_motor_config_t motor_cfg = {
            .pwm_freq_hz   = MOTOR_PWM_FREQ_HZ,
            .pwma_gpio_num = configs[i].pwma_gpio,
            .pwmb_gpio_num = configs[i].pwmb_gpio,
        };
        bdc_motor_mcpwm_config_t mcpwm_cfg = {
            .group_id      = configs[i].mcpwm_group,
            .resolution_hz = MOTOR_TIMER_RESOLUTION_HZ,
        };
        ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&motor_cfg, &mcpwm_cfg, &s_motors[i]));
        ESP_ERROR_CHECK(bdc_motor_enable(s_motors[i]));
    }
}

void Motor_SetDuty(int id, float duty)
{
    if (id < 0 || id >= s_count) return;

    if (duty > 1.0f || duty < -1.0f)
    {
        ESP_LOGW(TAG, "motor %d duty %.3f out of [-1,1], clamping", id, (double)duty);
        if (duty > 1.0f) duty = 1.0f;
        else             duty = -1.0f;
    }

    uint32_t max_speed = MOTOR_DUTY_TICK_MAX - s_dead_zone[id];

    if (duty > 0.0f)
    {
        uint32_t ticks = (uint32_t)(duty * (float)max_speed) + s_dead_zone[id];
        ESP_LOGD(TAG, "motor %d fwd %" PRIu32 " ticks", id, ticks);
        ESP_ERROR_CHECK(bdc_motor_forward(s_motors[id]));
        ESP_ERROR_CHECK(bdc_motor_set_speed(s_motors[id], ticks));
    }
    else if (duty < 0.0f)
    {
        uint32_t ticks = (uint32_t)(-duty * (float)max_speed) + s_dead_zone[id];
        ESP_LOGD(TAG, "motor %d rev %" PRIu32 " ticks", id, ticks);
        ESP_ERROR_CHECK(bdc_motor_reverse(s_motors[id]));
        ESP_ERROR_CHECK(bdc_motor_set_speed(s_motors[id], ticks));
    }
    else
    {
        ESP_LOGD(TAG, "motor %d coast", id);
        ESP_ERROR_CHECK(bdc_motor_coast(s_motors[id]));
    }
}

void Motor_SetDutyAll(const float *duties)
{
    for (int i = 0; i < s_count; i++)
        Motor_SetDuty(i, duties[i]);
}

void Motor_SetRawTicks(int id, int32_t ticks)
{
    if (id < 0 || id >= s_count) return;

    if (ticks > (int32_t)MOTOR_DUTY_TICK_MAX)       ticks =  (int32_t)MOTOR_DUTY_TICK_MAX;
    else if (ticks < -(int32_t)MOTOR_DUTY_TICK_MAX) ticks = -(int32_t)MOTOR_DUTY_TICK_MAX;

    if (ticks > 0)
    {
        ESP_LOGD(TAG, "motor %d raw fwd %" PRId32 " ticks", id, ticks);
        ESP_ERROR_CHECK(bdc_motor_forward(s_motors[id]));
        ESP_ERROR_CHECK(bdc_motor_set_speed(s_motors[id], (uint32_t)ticks));
    }
    else if (ticks < 0)
    {
        ESP_LOGD(TAG, "motor %d raw rev %" PRId32 " ticks", id, -ticks);
        ESP_ERROR_CHECK(bdc_motor_reverse(s_motors[id]));
        ESP_ERROR_CHECK(bdc_motor_set_speed(s_motors[id], (uint32_t)(-ticks)));
    }
    else
    {
        ESP_LOGD(TAG, "motor %d coast", id);
        ESP_ERROR_CHECK(bdc_motor_coast(s_motors[id]));
    }
}

void Motor_SetDeadZone(int id, uint32_t ticks)
{
    if (id < 0 || id >= s_count) return;
    ESP_LOGI(TAG, "motor %d dead zone set to %" PRIu32 " ticks", id, ticks);
    s_dead_zone[id] = ticks;
}

uint32_t Motor_GetDeadZone(int id)
{
    if (id < 0 || id >= s_count) return 0;
    return s_dead_zone[id];
}

void Motor_Brake(int id)
{
    if (id < 0 || id >= s_count) return;
    ESP_ERROR_CHECK(bdc_motor_brake(s_motors[id]));
}

void Motor_BrakeAll(void)
{
    for (int i = 0; i < s_count; i++)
        ESP_ERROR_CHECK(bdc_motor_brake(s_motors[i]));
}

float Motor_GetDutyResolution(int id)
{
    if (id < 0 || id >= s_count) return 0.0f;
    return 1.0f / (float)(MOTOR_DUTY_TICK_MAX - s_dead_zone[id]);
}

int32_t Motor_GetTickMax(void)
{
    return (int32_t)MOTOR_DUTY_TICK_MAX;
}
