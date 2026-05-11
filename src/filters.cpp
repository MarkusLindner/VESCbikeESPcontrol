#include <Arduino.h>
#include "config.h"

// See config.h for filter parameters

// ============================================================================
// Low-Pass Filter (IIR - Infinite Impulse Response)
// ============================================================================

typedef struct {
    float alpha;      // Filter coefficient (0.0-1.0, higher = more responsive)
    float last_value; // Previous filtered value
} lpf_filter_t;

// Create and initialize a low-pass filter
lpf_filter_t lpf_create(float cutoff_freq_hz, float sample_rate_hz)
{
    lpf_filter_t filter;
    
    // Calculate alpha from cutoff frequency
    // alpha = 2π × f_c / (2π × f_c + f_s)
    // Simplified: alpha = f_c / (f_c + f_s)
    filter.alpha = cutoff_freq_hz / (cutoff_freq_hz + sample_rate_hz);
    filter.last_value = 0.0f;
    
    return filter;
}

// Apply low-pass filter to a value
float lpf_apply(lpf_filter_t *filter, float new_value)
{
    // IIR formula: y = α × x + (1-α) × y_prev
    filter->last_value = (filter->alpha * new_value) + ((1.0f - filter->alpha) * filter->last_value);
    return filter->last_value;
}

// ============================================================================
// Hysteresis Filter (prevents jitter around thresholds)
// ============================================================================

typedef struct {
    float threshold_low;
    float threshold_high;
    bool state;  // Current state (true/false)
} hysteresis_t;

hysteresis_t hysteresis_create(float low_threshold, float high_threshold)
{
    hysteresis_t hyst;
    hyst.threshold_low = low_threshold;
    hyst.threshold_high = high_threshold;
    hyst.state = false;
    return hyst;
}

bool hysteresis_update(hysteresis_t *hyst, float value)
{
    if (!hyst->state && value > hyst->threshold_high) {
        // Transition from false to true
        hyst->state = true;
    } else if (hyst->state && value < hyst->threshold_low) {
        // Transition from true to false
        hyst->state = false;
    }
    
    return hyst->state;
}

// ============================================================================
// Torque Sensor Filtering
// ============================================================================

static lpf_filter_t torque_voltage_filter;
static bool torque_filter_initialized = false;

void init_torque_filter()
{
    if (!torque_filter_initialized) {
        // 10Hz cutoff at 100Hz sampling = smooth but responsive
        torque_voltage_filter = lpf_create(10.0f, 100.0f);
        torque_filter_initialized = true;
    }
}

float filter_torque_voltage(float raw_voltage)
{
    init_torque_filter();
    return lpf_apply(&torque_voltage_filter, raw_voltage);
}

// ============================================================================
// Speed Threshold with Hysteresis (6km/h walk-assist boundary)
// ============================================================================

static hysteresis_t speed_threshold;
static bool speed_hyst_initialized = false;

void init_speed_hysteresis()
{
    if (!speed_hyst_initialized) {
        // 6km/h ± 0.5km/h hysteresis band
        speed_threshold = hysteresis_create(5.5f, 6.5f);
        speed_hyst_initialized = true;
    }
}

// Returns true if speed > 6km/h (with hysteresis to prevent jitter)
bool is_above_walk_speed(float speed_kmh)
{
    init_speed_hysteresis();
    return hysteresis_update(&speed_threshold, speed_kmh);
}

// ============================================================================
// Throttle Signal Filtering
// ============================================================================

static lpf_filter_t throttle_filter;
static bool throttle_filter_initialized = false;

void init_throttle_filter()
{
    if (!throttle_filter_initialized) {
        // 5Hz cutoff for throttle (smoother response, less jitter)
        throttle_filter = lpf_create(5.0f, 100.0f);
        throttle_filter_initialized = true;
    }
}

float filter_throttle(float raw_throttle)
{
    init_throttle_filter();
    return lpf_apply(&throttle_filter, raw_throttle);
}

// ============================================================================
// Current Rate Limiting (prevent sudden jerks)
// ============================================================================

typedef struct {
    float last_current;
    uint32_t last_update_ms;
    float max_delta_per_second;  // Amps per second
} current_ramp_t;

static current_ramp_t assist_ramp = {0.0f, 0, 10.0f};      // 10A/s
static current_ramp_t walk_ramp = {0.0f, 0, 5.0f};         // 5A/s
static current_ramp_t brake_ramp = {0.0f, 0, 15.0f};       // 15A/s for faster braking

float apply_current_ramp(current_ramp_t *ramp, float requested_current)
{
    uint32_t now = millis();
    uint32_t dt_ms = now - ramp->last_update_ms;
    
    if (dt_ms == 0) {
        return ramp->last_current;
    }
    
    ramp->last_update_ms = now;
    
    // Maximum change allowed in this time period
    float max_delta = (ramp->max_delta_per_second / 1000.0f) * dt_ms;
    
    float delta = requested_current - ramp->last_current;
    
    // Clamp delta to max change
    if (delta > max_delta) {
        delta = max_delta;
    } else if (delta < -max_delta) {
        delta = -max_delta;
    }
    
    ramp->last_current = ramp->last_current + delta;
    
    return ramp->last_current;
}

float apply_assist_ramp(float requested_current)
{
    return apply_current_ramp(&assist_ramp, requested_current);
}

float apply_walk_ramp(float requested_current)
{
    return apply_current_ramp(&walk_ramp, requested_current);
}

float apply_brake_ramp(float requested_current)
{
    return apply_current_ramp(&brake_ramp, requested_current);
}

// ============================================================================
// Cadence Filtering (smooth RPM calculations)
// ============================================================================

static lpf_filter_t cadence_filter;
static bool cadence_filter_initialized = false;

void init_cadence_filter()
{
    if (!cadence_filter_initialized) {
        // 3Hz cutoff for cadence (smooth out measurement noise)
        cadence_filter = lpf_create(3.0f, 100.0f);
        cadence_filter_initialized = true;
    }
}

float filter_cadence_rpm(float raw_rpm)
{
    init_cadence_filter();
    return lpf_apply(&cadence_filter, (float)raw_rpm);
}

// ============================================================================
// Initialize All Filters
// ============================================================================

void filters_init()
{
    init_torque_filter();
    init_throttle_filter();
    init_speed_hysteresis();
    init_cadence_filter();
}

// ============================================================================
// Reset All Filters (after error condition)
// ============================================================================

void filters_reset()
{
    torque_filter_initialized = false;
    throttle_filter_initialized = false;
    speed_hyst_initialized = false;
    cadence_filter_initialized = false;
}
