#include "config.h"

// See config.h for control parameters:
// CONTROL_LOOP_HZ, MAX_ASSIST_CURRENT, CADENCE_TIMEOUT_MS, etc.

// Forward declarations - defined in other modules
extern uint16_t getCadenceRPM();
extern float getTorqueNm(uint16_t adcValue);
extern uint32_t cadenceIntervalUs;
extern uint32_t lastCadencePulse;
extern float readThrottle();
extern float computeWalkAssist(float throttle, float speedKmh);
extern float computeRegenCurrent(float throttle, float speedKmh);
extern float computeAssistCurrent(float torqueNorm, bool cadenceActive);

// VESC UART functions (see vesc_uart.cpp)
extern void vesc_uart_handle_input();
extern void vesc_set_current(float current);
extern void vesc_set_brake_current(float brake_current);
extern void vesc_get_values();
extern void vesc_send_alive();
extern bool vesc_is_communication_ok();
extern float vesc_get_rpm();
extern float vesc_get_speed_kmh();
extern float vesc_get_current();
extern float vesc_get_voltage();

// Safety functions (see safety.cpp)
extern bool perform_safety_check();
extern bool is_brake_active();
extern float apply_current_limits(float requested_current);
extern const char* get_safety_status_string();
extern void reset_safety_flags();

// Filter functions (see filters.cpp)
extern void filters_init();
extern float filter_torque_voltage(float raw_voltage);
extern float filter_throttle(float raw_throttle);
extern bool is_above_walk_speed(float speed_kmh);
extern float apply_assist_ramp(float requested_current);
extern float apply_walk_ramp(float requested_current);
extern float apply_brake_ramp(float requested_current);

// External VESC interface (defined in vesc_uart.cpp)
// extern VescController vesc;

// Calculate assistance current based on torque sensor input
// Only active when rider is pedaling (cadenceActive = true)
// Current scales linearly with normalized torque (0.0 - 1.0)
float computeAssistCurrent(float torqueNorm, bool cadenceActive)
{
    // Disable assist if no cadence detected (not pedaling)
    if (!cadenceActive) {
        return 0.0f;
    }
    
    // Scale normalized torque to assist current
    // torqueNorm should be 0.0 (no torque) to 1.0 (max torque)
    float current = torqueNorm * MAX_ASSIST_CURRENT;
    
    return current;
}

// Read torque sensor voltage
// Returns voltage from 0.8V to 3.5V
float readTorqueVoltage()
{
    uint16_t raw = analogRead(PIN_TORQUE_ADC);
    float voltage = (raw / ADC_MAX_VALUE) * ADC_REFERENCE_VOLTAGE;
    return voltage;
}

// Convert torque voltage to normalized value (0.0 - 1.0)
// Input: voltage from TORQUE_SENSOR_MIN_VOLTAGE to TORQUE_SENSOR_MAX_VOLTAGE
// Output: 0.0 = no torque, 1.0 = maximum torque
float normalizedTorque(float torqueVoltage)
{
    // Clamp voltage to sensor range
    if (torqueVoltage < TORQUE_SENSOR_MIN_VOLTAGE) {
        torqueVoltage = TORQUE_SENSOR_MIN_VOLTAGE;
    }
    if (torqueVoltage > TORQUE_SENSOR_MAX_VOLTAGE) {
        torqueVoltage = TORQUE_SENSOR_MAX_VOLTAGE;
    }
    
    // Linear normalization to 0.0 - 1.0
    float normalized = (torqueVoltage - TORQUE_SENSOR_MIN_VOLTAGE) / 
                       (TORQUE_SENSOR_MAX_VOLTAGE - TORQUE_SENSOR_MIN_VOLTAGE);
    
    return normalized;
}

// Check if cadence sensor is active (rider is pedaling)
// Returns true if Hall sensor detected pulse within CADENCE_TIMEOUT_MS
bool cadenceIsActive()
{
    uint32_t now = millis();
    uint32_t lastPulseMs = lastCadencePulse / 1000;  // Convert microseconds to milliseconds
    
    // Check if pulse is recent (within timeout)
    if ((now - lastPulseMs) < CADENCE_TIMEOUT_MS) {
        return true;
    }
    
    return false;
}

// Calculate current speed in km/h from cadence or VESC feedback
// Prefers VESC speed if available (more accurate)
// See config.h for WHEEL_CIRCUMFERENCE_MM
float getSpeedKmh()
{
    // Try to get speed from VESC first (more accurate)
    if (vesc_is_communication_ok()) {
        return vesc_get_speed_kmh();
    }
    
    // Fallback: calculate from Hall sensor cadence
    uint16_t rpm = getCadenceRPM();
    
    if (rpm == 0) {
        return 0.0f;
    }
    
    // Speed in km/h = (RPM × circumference_mm) / 60000
    // 60000 = 60 seconds × 1000 (mm to m conversion)
    float speedKmh = (rpm * WHEEL_CIRCUMFERENCE_MM) / 60000.0f;
    
    return speedKmh;
}

// Main control task - runs on core 1 at ~100Hz
// Reads all sensors, performs safety checks, and computes motor control signals
void controlTask(void *pvParameters)
{
    TickType_t lastWake = xTaskGetTickCount();
    uint32_t last_values_request = 0;
    uint32_t last_safety_log = 0;
    
    // Initialize all signal filters
    filters_init();
    
    // Wait for system initialization
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    while (true) {
        // Process incoming VESC UART data
        vesc_uart_handle_input();
        
        // Request values from VESC every 50ms (twice per 100Hz cycle)
        uint32_t now = millis();
        if (now - last_values_request > 50) {
            vesc_get_values();
            last_values_request = now;
        }
        
        // ===== SAFETY CHECK - FIRST PRIORITY =====
        if (!perform_safety_check()) {
            // Safety failure - stop motor immediately
            vesc_set_current(0.0f);
            
            // Log safety issue periodically (not every cycle to avoid spam)
            if (now - last_safety_log > 500) {
                ESP_LOGW("CONTROL", "Safety check failed: %s", get_safety_status_string());
                last_safety_log = now;
            }
            
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000 / CONTROL_LOOP_HZ));
            continue;  // Skip rest of control logic
        }
        
        // ===== SENSOR INPUT (with filtering) =====
        
        // Read and filter torque sensor
        float torqueVoltage = readTorqueVoltage();
        float torqueVoltageFiltered = filter_torque_voltage(torqueVoltage);
        float torqueNorm = normalizedTorque(torqueVoltageFiltered);
        
        // Read and filter throttle
        float throttleRaw = readThrottle();
        float throttleFiltered = filter_throttle(throttleRaw);
        
        // Check cadence
        bool cadenceActive = cadenceIsActive();
        
        // Get speed with hysteresis on walk-assist threshold
        float speedKmh = getSpeedKmh();
        bool above_walk_speed = is_above_walk_speed(speedKmh);
        
        // ===== COMPUTE CONTROL CURRENTS =====
        
        float assistCurrent = computeAssistCurrent(torqueNorm, cadenceActive);
        
        float walkCurrent = 0.0f;
        float regenCurrent = 0.0f;
        
        if (above_walk_speed) {
            // Above 6 km/h: regen braking mode
            regenCurrent = computeRegenCurrent(throttleFiltered, speedKmh);
        } else {
            // Below 6 km/h: walk assist mode
            walkCurrent = computeWalkAssist(throttleFiltered, speedKmh);
        }
        
        // ===== APPLY RAMP LIMITING (smooth acceleration) =====
        
        assistCurrent = apply_assist_ramp(assistCurrent);
        walkCurrent = apply_walk_ramp(walkCurrent);
        regenCurrent = apply_brake_ramp(regenCurrent);
        
        // Combine assist and walk currents
        float finalCurrent = assistCurrent + walkCurrent;
        
        // ===== APPLY HARD LIMITS =====
        
        finalCurrent = apply_current_limits(finalCurrent);
        regenCurrent = apply_current_limits(regenCurrent);
        
        // ===== SEND TO VESC =====
        
        if (regenCurrent < 0.0f) {
            // Regenerative braking (negative current = motor braking)
            vesc_set_brake_current(-regenCurrent);
        } else {
            // Drive current (positive = motor acceleration)
            vesc_set_current(finalCurrent);
        }
        
        // Run at CONTROL_LOOP_HZ frequency (100Hz = 10ms)
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000 / CONTROL_LOOP_HZ));
    }
}

// Initialize control task (call from setup or initialization code)
void initControlTask()
{
    xTaskCreatePinnedToCore(
        controlTask,           // Task function
        "control",             // Task name
        4096,                  // Stack size (bytes)
        NULL,                  // Task parameters
        3,                     // Priority (0=lowest, 3=high)
        NULL,                  // Task handle (not needed)
        1                      // Core 1 (separate from loop)
    );
}
