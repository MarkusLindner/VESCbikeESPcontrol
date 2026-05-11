#include "config.h"

// See config.h for cadence sensor parameters:
// HALL_PULSES_PER_REV, MIN_CADENCE_INTERVAL_US

volatile uint32_t lastCadencePulse = 0;
volatile uint32_t cadenceIntervalUs = 0;
volatile bool cadenceInitialized = false;

void IRAM_ATTR cadenceISR()
{
    uint32_t now = micros();
    
    // Skip first measurement for initialization
    if (!cadenceInitialized) {
        lastCadencePulse = now;
        cadenceInitialized = true;
        return;
    }
    
    uint32_t interval = now - lastCadencePulse;
    
    // Validate interval to filter noise and sensor errors
    if (interval > MIN_CADENCE_INTERVAL_US) {
        cadenceIntervalUs = interval;
    }
    
    lastCadencePulse = now;
}

// Get current cadence in RPM (revolutions per minute)
// Requires Hall sensor pulse interval and pulses per revolution
uint16_t getCadenceRPM()
{
    if (cadenceIntervalUs == 0) {
        return 0;  // No valid measurement yet
    }
    
    // Calculate time for one complete revolution in microseconds
    uint32_t revolutionTimeUs = cadenceIntervalUs * HALL_PULSES_PER_REV;
    
    // Convert to RPM: (1,000,000 µs/s × 60 s/min) / time_per_revolution_µs
    uint16_t rpm = (60000000UL) / revolutionTimeUs;
    
    return rpm;
} 