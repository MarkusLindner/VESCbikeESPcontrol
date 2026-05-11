#include <Arduino.h>
#include "config.h"

// See config.h for safety limits and parameters

// Forward declarations
extern bool vesc_is_communication_ok();
extern int16_t vesc_get_fault_code();
extern float vesc_get_voltage();
extern float vesc_get_temp();
extern uint32_t vesc_get_last_command_time();
extern uint16_t getCadenceRPM();
extern float readThrottle();
extern float getTorqueNm(uint16_t adcValue);

// ============================================================================
// Safety State
// ============================================================================

typedef struct {
    bool vesc_communication_ok;
    bool brake_active;
    bool over_temp;
    bool low_voltage;
    bool sensor_error;
    bool throttle_stuck;
    uint32_t last_error_time;
    int16_t last_vesc_fault_code;
} safety_state_t;

static safety_state_t safety_state = {
    .vesc_communication_ok = false,
    .brake_active = false,
    .over_temp = false,
    .low_voltage = false,
    .sensor_error = false,
    .throttle_stuck = false,
    .last_error_time = 0,
    .last_vesc_fault_code = 0
};

// ============================================================================
// Sensor Validation
// ============================================================================

// Check if torque sensor is within valid range
bool is_torque_sensor_valid(float voltage)
{
    // Valid range: 0.8V - 3.5V
    // Check for sensor stuck at min or max
    return (voltage >= TORQUE_SENSOR_MIN_VOLTAGE && voltage <= TORQUE_SENSOR_MAX_VOLTAGE);
}

// Check if throttle is not stuck (value shouldn't be constantly at extremes)
bool is_throttle_valid(float throttle_value)
{
    static uint32_t stuck_counter = 0;
    static float last_throttle = 0.0f;
    
    // If throttle value doesn't change for >1 second, it's stuck
    if (throttle_value == last_throttle) {
        stuck_counter++;
        if (stuck_counter > 100) {  // 100 * 10ms = 1 second
            return false;
        }
    } else {
        stuck_counter = 0;
    }
    
    last_throttle = throttle_value;
    return true;
}

// Check if cadence sensor is not stuck
bool is_cadence_sensor_valid()
{
    // Cadence is monitored in cadenceIsActive() which already checks timeout
    // Additional check: RPM shouldn't be impossibly high
    uint16_t rpm = getCadenceRPM();
    
    // E-bike pedal RPM typically 0-120, max 200 for fast riders
    if (rpm > 500) {
        return false;  // Sensor stuck at high value or false readings
    }
    
    return true;
}

// ============================================================================
// Current Limiting
// ============================================================================

// Apply hard limits to motor current request
float apply_current_limits(float requested_current)
{
    float limited_current = requested_current;
    
    // Apply hard current limits
    if (limited_current > MAX_ASSIST_CURRENT) {
        limited_current = MAX_ASSIST_CURRENT;
    }
    if (limited_current < MAX_REGEN_CURRENT) {
        limited_current = MAX_REGEN_CURRENT;
    }
    
    // Additional check: if VESC temperature too high, reduce current
    if (safety_state.over_temp) {
        // Reduce by 50% when over temperature
        limited_current *= 0.5f;
    }
    
    return limited_current;
}

// ============================================================================
// VESC Health Monitoring
// ============================================================================

void check_vesc_health()
{
    // Check communication timeout (VESC should timeout at 100ms, but verify ESP timeout is shorter)
    safety_state.vesc_communication_ok = vesc_is_communication_ok();
    
    // Check VESC fault codes
    int16_t fault_code = vesc_get_fault_code();
    if (fault_code != 0) {
        safety_state.last_vesc_fault_code = fault_code;
        safety_state.last_error_time = millis();
        // Log fault code (could be sent to BLE for diagnostics)
        ESP_LOGW("SAFETY", "VESC Fault Code: %d", fault_code);
    }
    
    // Check voltage (typical e-bike 24V - 52V)
    float voltage = vesc_get_voltage();
    if (voltage < 20.0f || voltage > 60.0f) {
        safety_state.low_voltage = true;
        safety_state.last_error_time = millis();
        ESP_LOGW("SAFETY", "Voltage out of range: %.2fV", voltage);
    }
    
    // Check motor temperature
    float temp = vesc_get_temp();
    if (temp > 80.0f) {  // Over 80°C is dangerous
        safety_state.over_temp = true;
        safety_state.last_error_time = millis();
        ESP_LOGW("SAFETY", "Motor over temperature: %.1f°C", temp);
    } else if (temp < 60.0f) {
        safety_state.over_temp = false;  // Reset when cool
    }
}

// ============================================================================
// Brake Input Handling
// ============================================================================

bool is_brake_active()
{
    // Brake input: typically LOW when active (pull to ground)
    int brake_level = digitalRead(PIN_BRAKE_INPUT);
    
    // Most e-bikes: active LOW
    bool brake_on = (brake_level == LOW);
    
    safety_state.brake_active = brake_on;
    
    return brake_on;
}

// ============================================================================
// Ramp Rate Limiting (prevent sudden jerky acceleration)
// ============================================================================

static float last_sent_current = 0.0f;
static uint32_t last_ramp_time = 0;

// Limit how fast current can change (e.g., max 1A per 10ms)
float apply_ramp_rate_limit(float requested_current)
{
    uint32_t now = millis();
    uint32_t dt_ms = now - last_ramp_time;
    
    if (dt_ms == 0) {
        return last_sent_current;
    }
    
    last_ramp_time = now;
    
    // Max change: 100mA per millisecond = 1A per 10ms
    float max_delta = 0.1f * dt_ms;
    
    float delta = requested_current - last_sent_current;
    if (delta > max_delta) {
        delta = max_delta;
    } else if (delta < -max_delta) {
        delta = -max_delta;
    }
    
    last_sent_current = last_sent_current + delta;
    
    return last_sent_current;
}

// ============================================================================
// Safety Check: Comprehensive
// ============================================================================

// Returns true if system is safe, false if emergency stop needed
bool perform_safety_check()
{
    // 1. Check VESC health
    check_vesc_health();
    
    // 2. Check brake
    if (is_brake_active()) {
        return false;  // Stop motor immediately if brake applied
    }
    
    // 3. Check VESC communication
    if (!safety_state.vesc_communication_ok) {
        return false;  // VESC timeout - stop immediately
    }
    
    // 4. Check sensor validity
    if (!is_cadence_sensor_valid()) {
        safety_state.sensor_error = true;
        return false;
    }
    
    if (!is_throttle_valid(readThrottle())) {
        safety_state.throttle_stuck = true;
        return false;
    }
    
    // 5. Check critical errors
    if (safety_state.low_voltage || 
        (safety_state.last_vesc_fault_code != 0)) {
        return false;
    }
    
    return true;
}

// ============================================================================
// Get Safety Status for Logging/Diagnostics
// ============================================================================

const char* get_safety_status_string()
{
    if (!safety_state.vesc_communication_ok) {
        return "VESC_COMMS_FAIL";
    }
    if (safety_state.brake_active) {
        return "BRAKE_ACTIVE";
    }
    if (safety_state.over_temp) {
        return "MOTOR_HOT";
    }
    if (safety_state.low_voltage) {
        return "LOW_VOLTAGE";
    }
    if (safety_state.sensor_error) {
        return "SENSOR_ERROR";
    }
    if (safety_state.throttle_stuck) {
        return "THROTTLE_STUCK";
    }
    return "OK";
}

// ============================================================================
// Reset Safety Flags
// ============================================================================

void reset_safety_flags()
{
    safety_state.sensor_error = false;
    safety_state.throttle_stuck = false;
}

// ============================================================================
// Get Current Safety State
// ============================================================================

safety_state_t* get_safety_state()
{
    return &safety_state;
}
