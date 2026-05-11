#pragma once

#include <stdint.h>    // Für uint8_t, uint16_t, uint32_t, etc.
#include <Arduino.h>    // Für ESP32-spezifische Funktionen

/** Define pin assignments for the ESP32 */
#define PIN_TORQUE_ADC      34
#define PIN_THROTTLE_ADC    35
#define PIN_CADENCE_HALL    27
#define PIN_BRAKE_INPUT     26

#define PIN_SERIAL_RX   16
#define PIN_SERIAL_TX   17

/** VESC UART Communication (separate from BLE UART)
 * Using Serial2 on ESP32 (or configure as needed)
 * RX/TX pins may differ depending on your setup
 */
#define VESC_UART_BAUD 115200
#define VESC_UART_TIMEOUT_MS 100   // VESC shuts down if no command for 100ms

/** Define control parameters */
#define CONTROL_LOOP_HZ 100
#define UART_TIMEOUT_MS 200

/** Define ADC parameters */
#define TORQUE_ADC_MIN  0.8f
#define TORQUE_ADC_MAX  3.6f

/** ADC Configuration (12-bit = 0-4095) */
#define ADC_MAX_VALUE 4095.0f
#define ADC_REFERENCE_VOLTAGE 3.3f

/** Cadence/Hall sensor configuration */
// Common values: 1, 2, 4, or 6 pulses per revolution
#define HALL_PULSES_PER_REV 1
#define MIN_CADENCE_INTERVAL_US 10000  // 10ms minimum - filters noise/bouncing

// Wheel circumference in mm (27.5" tire: ~2070mm) - ADJUST FOR YOUR WHEEL SIZE
#define WHEEL_CIRCUMFERENCE_MM 2070.0f  // 27.5" wheel ~2070mm, 28" ~2200mm, 29" ~2330mm

/** Torque sensor calibration (0.8V - 3.5V) */
#define TORQUE_SENSOR_MIN_VOLTAGE 0.8f
#define TORQUE_SENSOR_MAX_VOLTAGE 3.5f
#define TORQUE_SENSOR_MIN_Nm 0.0f      // Adjust based on sensor specs
#define TORQUE_SENSOR_MAX_Nm 160.0f    // Typical e-bike torque range

/** Throttle sensor calibration (0.8V - 2.9V) */
#define THROTTLE_MIN_VOLTAGE 0.8f
#define THROTTLE_MAX_VOLTAGE 2.9f

/** Define current limits */
#define MAX_ASSIST_CURRENT  30.0f
#define MAX_WALK_CURRENT    6.0f
#define MAX_REGEN_CURRENT   -10.0f

#define WALK_ASSIST_SPEED_KMH   6.0f

#define CADENCE_TIMEOUT_MS  1200

#define THROTTLE_DEADBAND   0.05f

/** Safety Limits */
// Over-temperature threshold (°C)
#define MOTOR_TEMP_WARN_C    60.0f
#define MOTOR_TEMP_LIMIT_C   80.0f

// Voltage limits (Volts)
#define BATTERY_VOLTAGE_MIN  20.0f  // 24V system minimum
#define BATTERY_VOLTAGE_MAX  60.0f  // 52V system maximum

// Current ramp limits (A/s) - prevent sudden jerks
#define ASSIST_RAMP_A_PER_SEC   10.0f   // 10A per second
#define WALK_RAMP_A_PER_SEC     5.0f    // 5A per second
#define BRAKE_RAMP_A_PER_SEC   15.0f    // 15A per second (faster braking response)

// Max RPM sanity check (e.bike pedals typically 0-120, max 200)
#define MAX_PEDAL_RPM          500     // Anything higher = sensor error

/** Signal Filter Cutoff Frequencies (Hz) */
#define TORQUE_FILTER_HZ    10.0f     // 10Hz - smooth but responsive
#define THROTTLE_FILTER_HZ   5.0f     // 5Hz - smoother to reduce jitter
#define CADENCE_FILTER_HZ    3.0f     // 3Hz - smooth out RPM calculation noise

/** Walk-Assist Speed Hysteresis */
#define WALK_SPEED_THRESHOLD_LOW   5.5f    // Switch to regen below this
#define WALK_SPEED_THRESHOLD_HIGH  6.5f    // Switch to assist above this