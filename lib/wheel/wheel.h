// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_MAX_COUNT  6

// Per-wheel wiring and calibration settings.
// motor_id and encoder_id are 0-based indices into the arrays passed to
// Motor_Init() and Encoder_Init() respectively.
//
// max_tps: set to 0 here; Wheel_CalibrateFreeSpin() overwrites it at runtime.
//
// dead_zone_margin: ticks added above the measured stall threshold to ensure
// reliable start from rest (stiction requires more torque than running).
// 60 ticks works well for the 310 gearbox motor at duty=0.01.
typedef struct {
    int      motor_id;
    int      encoder_id;
    int      max_tps;
    uint32_t dead_zone_margin;
} wheel_config_t;

// Initialize the wheel layer.  Motor_Init() and Encoder_Init() must have been
// called first.  period_ms is the PID update interval (10–50 ms is typical).
// Does NOT start the PID task — call Wheel_Start() after Wheel_Calibrate().
void Wheel_Init(const wheel_config_t *configs, int count, int period_ms);

// Measure free-spin speed (max_tps) for all wheels.  Call with wheels in the
// air before placing the robot on the ground.  Spins all motors simultaneously
// at full duty, waits for speed to stabilise, then records ticks/s per wheel.
// Overwrites the max_tps value from wheel_config_t.
// Returns true on success; false if any motor produced no measurable motion.
bool Wheel_CalibrateFreeSpin(void);

// Calibrate dead zones for all wheels.  Must be called after Wheel_Init() and
// Wheel_CalibrateFreeSpin(), with the robot on the ground.  Blocks until a
// roll gesture is detected (all wheels spinning in the same direction), then
// binary-searches the minimum PWM that produces motion per motor.
// Returns true if all wheels calibrated; false if any motor produced no motion
// even at full power (wiring fault).
bool Wheel_CalibrateDZ(void);

// Tune PID gains via open-loop step response and IMC Lambda tuning (Kd=0).
// Must be called after Wheel_CalibrateDZ() and before Wheel_Start(), with the
// robot on the ground and space to drive ~1 m forward.  Applies a fixed step
// duty to all wheels simultaneously, measures the speed response, then computes
// Kp and Ki per wheel.  Logs the computed gains for hardcoding.
// Returns true on success; false if Wheel_CalibrateFreeSpin() was not called
// first or if any wheel's speed failed to plateau.
bool Wheel_CalibratePID(void);

// Start the PID task.  Call after Wheel_CalibratePID().
void Wheel_Start(void);

// Set commanded speed in encoder ticks/second.  Negative = reverse.
// Resets the PID state so each new command starts fresh.
void Wheel_SetSpeed(int id, int speed_tps);
void Wheel_SetSpeedAll(const int *speeds_tps);

// Immediately brake and clear PID state.
void Wheel_Stop(int id);
void Wheel_StopAll(void);

// Most recently measured speed in ticks/second.
int  Wheel_GetSpeed(int id);

// Max calibrated speed for wheel id (ticks/s). Returns 0 if Wheel_CalibrateFreeSpin() has not run.
int  Wheel_GetMaxTps(int id);

#ifdef __cplusplus
}
#endif
