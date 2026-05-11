#include <Arduino.h>
#include "config.h"

// See config.h for throttle parameters:
// PIN_THROTTLE_ADC, THROTTLE_MIN_VOLTAGE, THROTTLE_MAX_VOLTAGE
// THROTTLE_DEADBAND, MAX_WALK_CURRENT, MAX_REGEN_CURRENT
// WALK_ASSIST_SPEED_KMH

// Forward declarations - defined in other modules
extern uint16_t getCadenceRPM();

// Read raw throttle input and return normalized value (0.0 - 1.0)
// Input: 0.8V - 2.9V analog signal
// Output: 0.0 = no throttle, 1.0 = full throttle
float readThrottle()
{
    uint16_t raw = analogRead(PIN_THROTTLE_ADC);
    
    // Convert ADC value to voltage (0-4095 -> 0-3.3V)
    float voltage = (raw / ADC_MAX_VALUE) * ADC_REFERENCE_VOLTAGE;
    
    // Scale voltage to throttle range (0.8V - 2.9V)
    float normalized = (voltage - THROTTLE_MIN_VOLTAGE) / 
                       (THROTTLE_MAX_VOLTAGE - THROTTLE_MIN_VOLTAGE);
    
    // Clamp to valid range
    normalized = constrain(normalized, 0.0f, 1.0f);
    
    // Apply deadband filter
    if (normalized < THROTTLE_DEADBAND) {
        normalized = 0.0f;
    }
    
    return normalized;
}

// Get throttle request current based on speed
// Logic:
// - Speed <= 6 km/h: Apply throttle as walk-assist (up to MAX_WALK_CURRENT)
// - Speed > 6 km/h: Apply throttle as regenerative braking (up to MAX_REGEN_CURRENT)
float getThrottleCurrent(float speedKmh)
{
    float throttleRequest = readThrottle();
    
    if (throttleRequest == 0.0f) {
        return 0.0f;  // No throttle input
    }
    
    if (speedKmh <= WALK_ASSIST_SPEED_KMH) {
        // Below walk-assist speed: use throttle for acceleration
        // Scale throttle to max walk current
        return throttleRequest * MAX_WALK_CURRENT;
    } else {
        // Above walk-assist speed: use throttle for regenerative braking
        // Negative current for regen (motor becomes generator)
        // Scale throttle to max regen current magnitude
        return throttleRequest * MAX_REGEN_CURRENT;
    }
}

// Compute walk-assist current
// Only active when throttle is used and speed <= WALK_ASSIST_SPEED_KMH
float computeWalkAssist(float throttle, float speedKmh)
{
    // Disable walk-assist above threshold speed
    if (speedKmh > WALK_ASSIST_SPEED_KMH) {
        return 0.0f;
    }
    
    // Scale throttle input to walk-assist current
    return throttle * MAX_WALK_CURRENT;
}

// Get raw throttle request (0.0 - 1.0) for other processing
float getThrottleRequest()
{
    return readThrottle();
}
