#include "config.h"

// See config.h for regenerative braking parameters:
// MAX_REGEN_CURRENT, WALK_ASSIST_SPEED_KMH

// Forward declarations - defined in other modules
extern float readThrottle();

// Compute regenerative braking current
// When speed > WALK_ASSIST_SPEED_KMH and throttle is active
// Returns negative current for braking (motor acts as generator)
float computeRegenCurrent(float throttle, float speedKmh)
{
    // Only enable regen above walk-assist speed threshold
    if (speedKmh < WALK_ASSIST_SPEED_KMH) {
        return 0.0f;
    }
    
    // Scale throttle input to regen current (negative = braking)
    return throttle * MAX_REGEN_CURRENT;
}

// Get current regen status
float getRegenCurrent()
{
    float throttle = readThrottle();
    // Note: speedKmh needs to be passed from main control loop
    // This is a helper that takes external speed input
    return throttle * MAX_REGEN_CURRENT;
}
