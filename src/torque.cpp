#include "config.h"

// See config.h for torque sensor calibration parameters:
// TORQUE_SENSOR_MIN_VOLTAGE, TORQUE_SENSOR_MAX_VOLTAGE, TORQUE_SENSOR_MAX_Nm
// ADC_MAX_VALUE, ADC_REFERENCE_VOLTAGE

// Convert ADC raw value to torque in Newton-meters
// adcValue: Raw ADC reading (0-4095 for 12-bit)
float getTorqueNm(uint16_t adcValue)
{
    // Convert ADC to voltage
    float voltage = (adcValue / ADC_MAX_VALUE) * ADC_REFERENCE_VOLTAGE;
    
    // Clamp voltage to sensor range
    if (voltage < TORQUE_SENSOR_MIN_VOLTAGE) {
        voltage = TORQUE_SENSOR_MIN_VOLTAGE;
    }
    if (voltage > TORQUE_SENSOR_MAX_VOLTAGE) {
        voltage = TORQUE_SENSOR_MAX_VOLTAGE;
    }
    
    // Linear interpolation: voltage range → torque range
    float torque = TORQUE_SENSOR_MIN_Nm + 
                   (voltage - TORQUE_SENSOR_MIN_VOLTAGE) * 
                   (TORQUE_SENSOR_MAX_Nm - TORQUE_SENSOR_MIN_Nm) / 
                   (TORQUE_SENSOR_MAX_VOLTAGE - TORQUE_SENSOR_MIN_VOLTAGE);
    
    return torque;
}
