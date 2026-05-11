#include "config.h"

// See config.h for UART parameters

// ============================================================================
// CRC16 Berechnung nach VESC-Protokoll
// ============================================================================

static const uint16_t crc16_tab[] = {
    0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
    0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400
};

uint16_t crc16(const uint8_t *buf, uint32_t len)
{
    uint16_t crc = 0;
    for (uint32_t i = 0; i < len; i++) {
        crc = (crc >> 4) ^ crc16_tab[(crc ^ (buf[i] >> 0)) & 0xF];
        crc = (crc >> 4) ^ crc16_tab[(crc ^ (buf[i] >> 4)) & 0xF];
    }
    return crc;
}

// ============================================================================
// VESC Command Codes
// ============================================================================

#define COMM_FW_VERSION    0
#define COMM_JUMP_TO_BOOTLOADER 1
#define COMM_ERASE_NEW_APP  2
#define COMM_WRITE_NEW_APP_DATA 3
#define COMM_GET_VALUES     4
#define COMM_SET_DUTY       5
#define COMM_SET_CURRENT    6
#define COMM_SET_RPM        7
#define COMM_SET_POS        8
#define COMM_SET_HANDBRAKE  9
#define COMM_SET_BRAKE_CURRENT 10
#define COMM_GET_FAULT_CODE 11

// ============================================================================
// VESC UART Datenstrukturen
// ============================================================================

typedef struct {
    float v_in;              // Input voltage
    float temp_pcb;          // PCB temperature
    float temp_motor;        // Motor temperature
    float current_motor;     // Motor current
    float current_in;        // Input current
    float rpm;               // Motor RPM
    float duty_cycle;        // Duty cycle 0-1
    float amp_hours;         // Amp hours drawn
    float amp_hours_charged; // Amp hours recharged
    float watt_hours;        // Watt hours drawn
    float watt_hours_charged;// Watt hours recharged
    int32_t tachometer;      // Tachometer count
    int32_t tachometer_abs;  // Absolute tachometer
    int16_t fault_code;      // Fault code
} vesc_values_t;

// ============================================================================
// VESC UART State Machine
// ============================================================================

typedef enum {
    STATE_IDLE,
    STATE_LEN,
    STATE_LEN_LONG,
    STATE_PAYLOAD,
    STATE_CRC_HIGH,
    STATE_CRC_LOW,
} uart_state_t;

typedef struct {
    uart_state_t state;
    uint16_t payload_length;
    uint16_t bytes_received;
    uint8_t payload[256];
    uint16_t received_crc;
    uint32_t last_byte_time;
} uart_parser_t;

// Globale Variablen
static uart_parser_t uart_parser;
static vesc_values_t last_values;
static uint32_t last_command_time = 0;
static HardwareSerial *vesc_serial = nullptr;

// Mutex für thread-safe UART-Zugriff (BLE und Control Task)
static portMUX_TYPE vesc_uart_mux = portMUX_INITIALIZER_UNLOCKED;

// ============================================================================
// UART Funktionen
// ============================================================================

void vesc_uart_init(HardwareSerial &serial)
{
    vesc_serial = &serial;
    // RX auf GPIO pin, TX auf GPIO pin - wird in platformio.ini konfiguriert
    // Standardmäßig Serial2 auf RX=16, TX=17 (aber diese sind für BLE reserviert!)
    // Daher: Serial2 auf andere Pins konfigurieren oder Software-Serial nutzen
    
    uart_parser.state = STATE_IDLE;
    uart_parser.payload_length = 0;
    uart_parser.bytes_received = 0;
    uart_parser.last_byte_time = 0;
    
    memset(&last_values, 0, sizeof(last_values));
}

// Send raw packet with VESC protocol
static void send_packet(const uint8_t *payload, uint16_t payload_len)
{
    if (!vesc_serial || !vesc_serial->available()) {
        return;
    }
    
    // Lock UART access (thread-safe between BLE and Control Task)
    portENTER_CRITICAL(&vesc_uart_mux);
    
    // Start byte
    uint8_t start_byte;
    if (payload_len < 256) {
        start_byte = 2;  // Short packet
    } else {
        start_byte = 3;  // Long packet
    }
    
    vesc_serial->write(start_byte);
    
    // Length
    if (payload_len < 256) {
        vesc_serial->write((uint8_t)payload_len);
    } else {
        vesc_serial->write((uint8_t)(payload_len >> 8));
        vesc_serial->write((uint8_t)(payload_len & 0xFF));
    }
    
    // Payload
    vesc_serial->write(payload, payload_len);
    
    // CRC
    uint16_t crc = crc16(payload, payload_len);
    vesc_serial->write((uint8_t)(crc >> 8));
    vesc_serial->write((uint8_t)(crc & 0xFF));
    
    // Stop byte
    vesc_serial->write(3);
    
    portEXIT_CRITICAL(&vesc_uart_mux);
    
    last_command_time = millis();
}

// ============================================================================
// Command: SET CURRENT
// ============================================================================

void vesc_set_current(float current)
{
    uint8_t payload[5];
    payload[0] = COMM_SET_CURRENT;
    
    // Current as 4-byte signed integer (0.001 A resolution)
    int32_t current_int = (int32_t)(current * 1000.0f);
    payload[1] = (uint8_t)(current_int >> 24);
    payload[2] = (uint8_t)(current_int >> 16);
    payload[3] = (uint8_t)(current_int >> 8);
    payload[4] = (uint8_t)(current_int & 0xFF);
    
    send_packet(payload, 5);
}

// ============================================================================
// Command: SET BRAKE CURRENT
// ============================================================================

void vesc_set_brake_current(float brake_current)
{
    uint8_t payload[5];
    payload[0] = COMM_SET_BRAKE_CURRENT;
    
    // Brake current as 4-byte signed integer (0.001 A resolution)
    int32_t current_int = (int32_t)(brake_current * 1000.0f);
    payload[1] = (uint8_t)(current_int >> 24);
    payload[2] = (uint8_t)(current_int >> 16);
    payload[3] = (uint8_t)(current_int >> 8);
    payload[4] = (uint8_t)(current_int & 0xFF);
    
    send_packet(payload, 5);
}

// ============================================================================
// Command: GET VALUES (request realtime data)
// ============================================================================

void vesc_get_values()
{
    uint8_t payload[1];
    payload[0] = COMM_GET_VALUES;
    send_packet(payload, 1);
}

// ============================================================================
// Command: SEND ALIVE (keep-alive for safety)
// ============================================================================

void vesc_send_alive()
{
    // Send current command to keep VESC active
    // This prevents timeout cutoff on VESC side
    vesc_get_values();  // Simple alive ping
}

// ============================================================================
// Parse incoming VESC packet
// ============================================================================

void process_vesc_packet()
{
    if (uart_parser.payload_length == 0) {
        return;  // Invalid packet
    }
    
    if (uart_parser.payload[0] == COMM_GET_VALUES && uart_parser.payload_length == 55) {
        // Parse MC_VALUES response (FW 3.x)
        uint8_t *p = uart_parser.payload;
        int idx = 1;
        
        // Float values (4 bytes each)
        memcpy(&last_values.v_in, &p[idx], 4); idx += 4;
        memcpy(&last_values.temp_pcb, &p[idx], 4); idx += 4;
        memcpy(&last_values.temp_motor, &p[idx], 4); idx += 4;
        memcpy(&last_values.current_motor, &p[idx], 4); idx += 4;
        memcpy(&last_values.current_in, &p[idx], 4); idx += 4;
        memcpy(&last_values.rpm, &p[idx], 4); idx += 4;
        memcpy(&last_values.duty_cycle, &p[idx], 4); idx += 4;
        memcpy(&last_values.amp_hours, &p[idx], 4); idx += 4;
        memcpy(&last_values.amp_hours_charged, &p[idx], 4); idx += 4;
        memcpy(&last_values.watt_hours, &p[idx], 4); idx += 4;
        memcpy(&last_values.watt_hours_charged, &p[idx], 4); idx += 4;
        
        // Integer values
        memcpy(&last_values.tachometer, &p[idx], 4); idx += 4;
        memcpy(&last_values.tachometer_abs, &p[idx], 4); idx += 4;
        memcpy(&last_values.fault_code, &p[idx], 2); idx += 2;
    }
}

// Process one received byte - implements state machine
void vesc_process_byte(uint8_t byte)
{
    uint32_t now = millis();
    
    // Timeout: if no bytes received for 100ms, reset state machine
    if (now - uart_parser.last_byte_time > 100) {
        uart_parser.state = STATE_IDLE;
    }
    
    uart_parser.last_byte_time = now;
    
    switch (uart_parser.state) {
        case STATE_IDLE:
            if (byte == 2) {
                // Short packet
                uart_parser.state = STATE_LEN;
                uart_parser.payload_length = 0;
                uart_parser.bytes_received = 0;
            } else if (byte == 3) {
                // Long packet
                uart_parser.state = STATE_LEN_LONG;
                uart_parser.payload_length = 0;
                uart_parser.bytes_received = 0;
            }
            break;
            
        case STATE_LEN:
            uart_parser.payload_length = byte;
            uart_parser.state = STATE_PAYLOAD;
            uart_parser.bytes_received = 0;
            break;
            
        case STATE_LEN_LONG:
            uart_parser.payload_length = byte << 8;
            uart_parser.state = STATE_LEN;  // Next byte is low byte of length
            break;
            
        case STATE_PAYLOAD:
            if (uart_parser.bytes_received < uart_parser.payload_length) {
                uart_parser.payload[uart_parser.bytes_received++] = byte;
            }
            if (uart_parser.bytes_received >= uart_parser.payload_length) {
                uart_parser.state = STATE_CRC_HIGH;
            }
            break;
            
        case STATE_CRC_HIGH:
            uart_parser.received_crc = byte << 8;
            uart_parser.state = STATE_CRC_LOW;
            break;
            
        case STATE_CRC_LOW:
            uart_parser.received_crc |= byte;
            uart_parser.state = STATE_IDLE;  // Will check stop byte next iteration
            
            // Verify CRC
            uint16_t computed_crc = crc16(uart_parser.payload, uart_parser.payload_length);
            if (computed_crc == uart_parser.received_crc) {
                process_vesc_packet();
            }
            break;
    }
}

// Call this regularly (e.g., in main loop or UART ISR)
void vesc_uart_handle_input()
{
    if (!vesc_serial) {
        return;
    }
    
    portENTER_CRITICAL(&vesc_uart_mux);
    
    while (vesc_serial->available()) {
        uint8_t byte = vesc_serial->read();
        vesc_process_byte(byte);
    }
    
    portEXIT_CRITICAL(&vesc_uart_mux);
}

// ============================================================================
// Getters für empfangene Daten
// ============================================================================

float vesc_get_rpm() {
    return last_values.rpm;
}

float vesc_get_speed_kmh() {
    // Motor RPM zu Geschwindigkeit
    // Hängt von Motor-Polepairs und Zahnrad ab
    // Standard E-Bike: ~14-16 Polepairs
    // Für jetzt: vereinfachte Schätzung
    return last_values.rpm / 200.0f;  // Adjust based on your motor/gearing
}

float vesc_get_current() {
    return last_values.current_motor;
}

float vesc_get_voltage() {
    return last_values.v_in;
}

float vesc_get_temp() {
    return last_values.temp_motor;
}

int16_t vesc_get_fault_code() {
    return last_values.fault_code;
}

uint32_t vesc_get_last_command_time() {
    return last_command_time;
}

// ============================================================================
// UART Communication Health Check
// ============================================================================

bool vesc_is_communication_ok()
{
    // Check if VESC communication is alive (received data within 100ms)
    uint32_t now = millis();
    return (now - last_command_time) < 100;
}
