// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ESP32-S3 has 2 MCPWM groups × 3 operators each.
#define MOTOR_MAX_COUNT  6

// Conservative dead zone applied at init. Refined per motor by calibration.
// Measured worst-case across the 310 motors on this chassis.
#define MOTOR_DEAD_ZONE_DEFAULT    2000

// Per-motor wiring configuration supplied by the caller.
// Swap pwma_gpio/pwmb_gpio to reverse the logical forward direction for a
// given motor without touching the library.
// mcpwm_group: 0 or 1. Each group supports up to 3 motors.
typedef struct {
    int pwma_gpio;
    int pwmb_gpio;
    int mcpwm_group;
} motor_config_t;

// Initialize motors from a caller-supplied config array.
// configs and count must remain valid for the lifetime of the application.
// Each motor starts with a conservative default dead zone; call
// Motor_SetDeadZone after calibration to refine individual values.
void Motor_Init(const motor_config_t *configs, int count);

// Set duty cycle for one motor. id: 0-based index into the configs array.
// duty: -1.0 (full reverse) to +1.0 (full forward), 0.0 coasts.
// Dead zone is applied internally — any nonzero duty moves the motor.
// Values outside [-1.0, +1.0] are logged as warnings and clamped.
void Motor_SetDuty(int id, float duty);

// Set duty cycle for all motors. duties[] must have the same length as count
// passed to Motor_Init.
void Motor_SetDutyAll(const float *duties);

// Set raw PWM ticks, bypassing per-motor dead zone compensation.
// Intended for dead zone calibration — do not use for normal motion control.
// ticks: positive = forward, negative = reverse, 0 = coast.
// Clamped internally to the hardware tick range.
void Motor_SetRawTicks(int id, int32_t ticks);

// Maximum raw tick value accepted by Motor_SetRawTicks (hardware full scale).
// Use as the upper bound when binary-searching upward during calibration.
int32_t Motor_GetTickMax(void);

// Per-motor dead zone in raw PWM ticks.
// Default at Motor_Init: internal compile-time constant (conservative).
// Call Motor_SetDeadZone after measuring the actual dead zone per motor.
void     Motor_SetDeadZone(int id, uint32_t ticks);
uint32_t Motor_GetDeadZone(int id);

// Brake: shorts motor terminals, resisting movement.
void Motor_Brake(int id);
void Motor_BrakeAll(void);

// Minimum duty delta that changes the motor command by one PWM tick.
// Per-motor because usable tick range = TICK_MAX − dead_zone differs per motor.
float Motor_GetDutyResolution(int id);

#ifdef __cplusplus
}
#endif
