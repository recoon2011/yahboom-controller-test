// Copyright 2026 Sergei Kleimenov
// SPDX-License-Identifier: Apache-2.0

#include "wheel.h"
#include "motor.h"
#include "encoder.h"

#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "wheel";

// Anti-windup fallback for wheels whose ki=0 (pure P controller).
// When ki>0 the limit is computed dynamically in the PID loop as
// motor_ticks / ki, ensuring the I-term can contribute at most one full
// motor range of correction regardless of the calibrated gain value.
#define INTEGRAL_LIMIT_FALLBACK  600.0f

// Calibration probe timing — derived from physical motor behaviour.
// Not exposed to the caller; adjust here if the motor type changes.
#define CALIB_SETTLE_MS   150   // wait after brake before baseline read
#define CALIB_PROBE_MS    200   // observation window per probe
#define CALIB_MIN_DELTA   3     // minimum encoder ticks to declare motion

#define CALIB_FREESPIN_SETTLE_MS   500    // settle time at full duty before measuring
#define CALIB_FREESPIN_MEASURE_MS  500    // measurement window for max_tps
#define CALIB_GROUND_POLL_MS        50    // encoder window for roll-gesture detection
#define CALIB_PID_STEP_FRACTION   0.50f   // open-loop step duty for PID calibration
#define CALIB_PID_WINDOW_MS       1500    // step-response observation window
#define CALIB_PID_LAMBDA_FACTOR   2.0f    // λ = LAMBDA_FACTOR × τ (IMC Lambda tuning)
#define CALIB_PID_MAX_SAMPLES      150    // CALIB_PID_WINDOW_MS / 10 (min period_ms)

#define PID_SPEED_FILTER_ALPHA  0.3f   // 0=frozen, 1=no filter; tune between 0.2–0.5
#define PID_ACCEL_TICKS_PER_S2   8000   // ticks/s per second — tune to taste

typedef struct {
    int      motor_id;
    int      encoder_id;
    float    kp, ki, kd;
    int      max_tps;
    uint32_t dead_zone_margin;


    volatile int commanded_tps;   // what the user asked for
    int          target_tps;      // ramped value actually fed to the PID
    int          prev_count;   // encoder count at the last PID tick
    float        integral;
    int          prev_error;
    bool         first_tick;   // suppress derivative spike after setpoint change
    volatile int measured_tps; // speed measured at the last PID tick
    float measured_tps_filt;   // EMA-filtered speed fed to the PID

} wheel_state_t;

static wheel_state_t s_wheels[WHEEL_MAX_COUNT];
static int           s_count     = 0;
static int           s_period_ms = 20;

// Shared buffer for PID step-response samples. Not re-entrant by design —
// calibration runs once before Wheel_Start().
static int s_calib_spd[WHEEL_MAX_COUNT][CALIB_PID_MAX_SAMPLES];

// ── PID task ──────────────────────────────────────────────────────────────────

static void pid_task(void *arg)
{
    const float dt        = s_period_ms / 1000.0f;
    TickType_t  last_wake = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(s_period_ms));

        for (int i = 0; i < s_count; i++)
        {
            wheel_state_t *w      = &s_wheels[i];
            int accel_limit = (int)(PID_ACCEL_TICKS_PER_S2 * dt);
            int delta_cmd   = w->commanded_tps - w->target_tps;
            if      (delta_cmd >  accel_limit) w->target_tps += accel_limit;
            else if (delta_cmd < -accel_limit) w->target_tps -= accel_limit;
            else                               w->target_tps  = w->commanded_tps;
            int target = w->target_tps;

            int count       = Encoder_GetCount(w->encoder_id);
            int delta       = count - w->prev_count;
            w->prev_count   = count;
            w->measured_tps = (int)(delta / dt);
            w->measured_tps_filt = PID_SPEED_FILTER_ALPHA * w->measured_tps + (1.0f - PID_SPEED_FILTER_ALPHA) * w->measured_tps_filt;

            if (target == 0)
            {
                Motor_Brake(w->motor_id);
                w->integral   = 0.0f;
                w->prev_error = 0;
                w->first_tick = true;
                continue;
            }

            // Per-motor tick range — read live so it stays correct after
            // Motor_SetDeadZone is called post-init during calibration.
            float duty_res    = Motor_GetDutyResolution(w->motor_id);
            int   motor_ticks = (int)(1.0f / duty_res + 0.5f);

            // Feedforward: map target speed linearly to the motor command range.
            // This puts the wheel near the right duty immediately; PID trims the
            // residual.  If max_tps is zero, feedforward is disabled.
            int ff = 0;
            if (w->max_tps > 0)
            {
                ff = (int)((long)target * motor_ticks / w->max_tps);
                if      (ff >  motor_ticks) ff =  motor_ticks;
                else if (ff < -motor_ticks) ff = -motor_ticks;
            }

            int error = target - w->measured_tps_filt;

            // On the first tick after a setpoint change, skip the derivative so
            // the (error - 0) / dt impulse does not spike the output.
            float deriv = 0.0f;
            if (!w->first_tick)
                deriv = (float)(error - w->prev_error) / dt;
            w->first_tick = false;

            w->integral += error * dt;
            float int_limit = (w->ki > 0.0f)
                              ? (float)motor_ticks / w->ki
                              : INTEGRAL_LIMIT_FALLBACK;
            if      (w->integral >  int_limit) w->integral =  int_limit;
            else if (w->integral < -int_limit) w->integral = -int_limit;

            w->prev_error = error;

            int correction = (int)(w->kp * error + w->ki * w->integral + w->kd * deriv);
            int output     = ff + correction;

            if      (output >  motor_ticks) output =  motor_ticks;
            else if (output < -motor_ticks) output = -motor_ticks;

            Motor_SetDuty(w->motor_id, (float)output * duty_res);
        }
    }
}

// ── Calibration helpers ───────────────────────────────────────────────────────

static bool probe_motion(int motor_id, int enc_id, int32_t sign, int32_t ticks)
{
    Motor_Brake(motor_id);
    vTaskDelay(pdMS_TO_TICKS(CALIB_SETTLE_MS));

    int c0 = Encoder_GetCount(enc_id);
    Motor_SetRawTicks(motor_id, sign * ticks);
    vTaskDelay(pdMS_TO_TICKS(CALIB_PROBE_MS));

    int delta = Encoder_GetCount(enc_id) - c0;
    if (delta < 0) delta = -delta;
    bool res = delta >= CALIB_MIN_DELTA;
    Motor_Brake(motor_id);
    return res;
}

// Returns measured dead zone in ticks, or UINT32_MAX on failure.
static uint32_t calibrate_direction(int wheel_idx, int motor_id, int enc_id,
                                    int32_t sign, const char *label)
{
    const int32_t TICK_MAX = Motor_GetTickMax();
    uint32_t      current  = Motor_GetDeadZone(motor_id);
    int32_t       lo, hi;

    if (probe_motion(motor_id, enc_id, sign, (int32_t)current))
    {
        lo = 1;
        hi = (int32_t)current;
    }
    else
    {
        lo = (int32_t)current;
        hi = TICK_MAX;
        if (!probe_motion(motor_id, enc_id, sign, hi))
        {
            ESP_LOGE(TAG, "wheel %d motor %d %s: no motion at full power",
                     wheel_idx, motor_id, label);
            return UINT32_MAX;
        }
    }

    while (hi - lo > 1)
    {
        int32_t mid = lo + (hi - lo) / 2;
        if (probe_motion(motor_id, enc_id, sign, mid))
            hi = mid;
        else
            lo = mid;
    }

    ESP_LOGI(TAG, "wheel %d motor %d %s dead zone: %" PRId32 " ticks",
             wheel_idx, motor_id, label, hi);
    return (uint32_t)hi;
}

// Blocks until all wheels spin simultaneously in the same direction (roll
// gesture), confirming the robot is on the ground.  Logs a reminder every 2 s.
static void wait_for_ground(void)
{
    ESP_LOGI(TAG, "place robot on ground and roll it — all wheels must spin together");
    TickType_t last_log = xTaskGetTickCount();

    while (1)
    {
        int c0[WHEEL_MAX_COUNT];
        for (int i = 0; i < s_count; i++)
            c0[i] = Encoder_GetCount(s_wheels[i].encoder_id);

        vTaskDelay(pdMS_TO_TICKS(CALIB_GROUND_POLL_MS));

        int  sign = 0;
        bool ok   = true;
        for (int i = 0; i < s_count; i++)
        {
            int d  = Encoder_GetCount(s_wheels[i].encoder_id) - c0[i];
            int ds = (d > 0) - (d < 0);   // -1, 0, +1
            int ad = d < 0 ? -d : d;
            if (ds == 0 || ad < CALIB_MIN_DELTA) { ok = false; break; }
            if (sign == 0)       sign = ds;
            else if (sign != ds) { ok = false; break; }
        }

        if (ok)
        {
            ESP_LOGI(TAG, "ground confirmed — wheels rolled %s",
                     sign > 0 ? "forward" : "backward");
            return;
        }

        if (xTaskGetTickCount() - last_log >= pdMS_TO_TICKS(2000))
        {
            ESP_LOGI(TAG, "roll the robot to confirm ground contact...");
            last_log = xTaskGetTickCount();
        }
    }
}

// ── Public API ────────────────────────────────────────────────────────────────

void Wheel_Init(const wheel_config_t *configs, int count, int period_ms)
{
    ESP_LOGI(TAG, "initialising %d wheel(s), period %d ms", count, period_ms);
    s_count     = count;
    s_period_ms = period_ms;

    for (int i = 0; i < count; i++)
    {
        s_wheels[i] = (wheel_state_t){
            .motor_id         = configs[i].motor_id,
            .encoder_id       = configs[i].encoder_id,
            .max_tps          = configs[i].max_tps,
            .dead_zone_margin = configs[i].dead_zone_margin,
            .first_tick       = true,
        };
    }
}

bool Wheel_CalibrateFreeSpin(void)
{
    ESP_LOGI(TAG, "free-spin: wheels must be in the air");

    for (int i = 0; i < s_count; i++)
        Motor_SetDuty(s_wheels[i].motor_id, 1.0f);

    vTaskDelay(pdMS_TO_TICKS(CALIB_FREESPIN_SETTLE_MS));

    int c0[WHEEL_MAX_COUNT];
    for (int i = 0; i < s_count; i++)
        c0[i] = Encoder_GetCount(s_wheels[i].encoder_id);

    vTaskDelay(pdMS_TO_TICKS(CALIB_FREESPIN_MEASURE_MS));

    bool ok = true;
    for (int i = 0; i < s_count; i++)
    {
        int delta = Encoder_GetCount(s_wheels[i].encoder_id) - c0[i];
        if (delta < 0) delta = -delta;

        if (delta < CALIB_MIN_DELTA)
        {
            ESP_LOGE(TAG, "wheel %d: no free-spin motion — check wiring", i);
            ok = false;
        }
        else
        {
            s_wheels[i].max_tps = delta * 1000 / CALIB_FREESPIN_MEASURE_MS;
            ESP_LOGI(TAG, "wheel %d free-spin: %d ticks/s", i, s_wheels[i].max_tps);
        }
    }

    Motor_BrakeAll();
    vTaskDelay(pdMS_TO_TICKS(500));

    return ok;
}

bool Wheel_CalibrateDZ(void)
{
    wait_for_ground();
    ESP_LOGI(TAG, "dead-zone calibration: %d wheel(s)", s_count);
    bool ok = true;

    for (int i = 0; i < s_count; i++)
    {
        wheel_state_t *w = &s_wheels[i];
        ESP_LOGI(TAG, "wheel %d (motor %d)", i, w->motor_id);

        uint32_t fwd = calibrate_direction(i, w->motor_id, w->encoder_id, +1, "fwd");
        uint32_t rev = calibrate_direction(i, w->motor_id, w->encoder_id, -1, "rev");

        if (fwd == UINT32_MAX || rev == UINT32_MAX)
        {
            ok = false;
            continue;
        }

        uint32_t dz = (fwd > rev ? fwd : rev) + w->dead_zone_margin;
        Motor_SetDeadZone(w->motor_id, dz);
        ESP_LOGI(TAG, "wheel %d dead zone %" PRIu32 " ticks"
                 "  (fwd %" PRIu32 "  rev %" PRIu32 "  margin %" PRIu32 ")",
                 i, dz, fwd, rev, w->dead_zone_margin);
    }

    return ok;
}

bool Wheel_CalibratePID(void)
{
    for (int i = 0; i < s_count; i++)
    {
        if (s_wheels[i].max_tps == 0)
        {
            ESP_LOGE(TAG, "wheel %d: max_tps=0, call Wheel_CalibrateFreeSpin first", i);
            return false;
        }
    }

    ESP_LOGI(TAG, "PID calibration — open-loop step, %.0f%% duty, %d ms window",
             (double)(CALIB_PID_STEP_FRACTION * 100.0f), CALIB_PID_WINDOW_MS);

    int         n      = CALIB_PID_WINDOW_MS / s_period_ms;
    if (n > CALIB_PID_MAX_SAMPLES) n = CALIB_PID_MAX_SAMPLES;
    const float dt     = s_period_ms / 1000.0f;
    int         prev[WHEEL_MAX_COUNT];

    for (int i = 0; i < s_count; i++)
    {
        prev[i] = Encoder_GetCount(s_wheels[i].encoder_id);
        Motor_SetDuty(s_wheels[i].motor_id, CALIB_PID_STEP_FRACTION);
    }

    for (int s = 0; s < n; s++)
    {
        vTaskDelay(pdMS_TO_TICKS(s_period_ms));
        for (int i = 0; i < s_count; i++)
        {
            int c = Encoder_GetCount(s_wheels[i].encoder_id);
            int d = c - prev[i];
            if (d < 0) d = -d;
            s_calib_spd[i][s] = (int)(d / dt);
            prev[i]           = c;
        }
    }

    for (int i = 0; i < s_count; i++)
        Motor_Brake(s_wheels[i].motor_id);

    bool ok = true;
    for (int i = 0; i < s_count; i++)
    {
        wheel_state_t *w = &s_wheels[i];

        // v_ss: mean of the last quarter of samples (steady-state estimate)
        int   tail = n / 4;
        if (tail < 1) tail = 1;
        float v_ss = 0.0f;
        for (int s = n - tail; s < n; s++)
            v_ss += (float)s_calib_spd[i][s];
        v_ss /= (float)tail;

        if (v_ss < 10.0f)
        {
            ESP_LOGE(TAG, "wheel %d: speed didn't plateau (v_ss=%.0f tps)", i, (double)v_ss);
            ok = false;
            continue;
        }

        // τ: first sample at or above 63.2 % of v_ss
        float tau = dt;
        for (int s = 0; s < n; s++)
        {
            if ((float)s_calib_spd[i][s] >= 0.632f * v_ss)
            {
                tau = (s + 1) * dt;
                break;
            }
        }

        // IMC Lambda tuning (Kd=0):
        //   K   = v_ss * duty_res / step_fraction
        //   λ   = LAMBDA_FACTOR × τ
        //   Kp  = τ / (K × λ) = step_fraction / (v_ss × duty_res × LAMBDA_FACTOR)
        //   Ki  = Kp / τ
        float duty_res = Motor_GetDutyResolution(w->motor_id);
        float kp       = CALIB_PID_STEP_FRACTION / (v_ss * duty_res * CALIB_PID_LAMBDA_FACTOR);
        float ki       = kp / tau;

        w->kp = kp;
        w->ki = ki;
        w->kd = 0.0f;

        ESP_LOGI(TAG,
                 "wheel %d: v_ss=%.0f tps  tau=%.3f s  kp=%.5f  ki=%.5f  kd=0.0",
                 i, (double)v_ss, (double)tau, (double)kp, (double)ki);
    }

    return ok;
}

void Wheel_Start(void)
{
    ESP_LOGI(TAG, "starting PID task");
    xTaskCreate(pid_task, "wheel_pid", 3072, NULL, 6, NULL);
}

void Wheel_SetSpeed(int id, int speed_tps)
{
    if (id < 0 || id >= s_count) return;
    wheel_state_t *w = &s_wheels[id];
    w->integral    = 0.0f;
    w->prev_error  = 0;
    w->first_tick  = true;
    w->prev_count  = Encoder_GetCount(w->encoder_id);
    w->measured_tps_filt = 0.0f;
    w->commanded_tps  = speed_tps;   // written last — PID task reads this
}

void Wheel_SetSpeedAll(const int *speeds_tps)
{
    for (int i = 0; i < s_count; i++)
        Wheel_SetSpeed(i, speeds_tps[i]);
}

void Wheel_Stop(int id)
{
    if (id < 0 || id >= s_count) return;
    Wheel_SetSpeed(id, 0);
    Motor_Brake(s_wheels[id].motor_id);
  
}

void Wheel_StopAll(void)
{
    for (int i = 0; i < s_count; i++)
        Wheel_Stop(i);
}

int Wheel_GetSpeed(int id)
{
    if (id < 0 || id >= s_count) return 0;
    return s_wheels[id].measured_tps;
}

int Wheel_GetMaxTps(int id)
{
    if (id < 0 || id >= s_count) return 0;
    return s_wheels[id].max_tps;
}
