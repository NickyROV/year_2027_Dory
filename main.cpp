#include <Wire.h>

// ==========================================
// Pin Definitions (Adjust for your ESP32)
// ==========================================
// Note: GPIO 0 and 1 are strapping/UART pins on many ESP32s. 
// If you experience boot issues, change I2C_SDA/SCL to other pins (e.g., 21, 22).
#define LED_GOOD      14
#define LED_ERROR     15
#define LED_HEARTBEAT 16

#define I2C_SDA       0
#define I2C_SCL       1

#define SBUS_RX       9
#define SBUS_TX       -1  // TX not used for SBUS, but required by some ESP32 core signatures

// ==========================================
// PCA9685 Driver Class
// ==========================================
class PCA9685 {
private:
    uint8_t _address;
    bool _active;

    void writeRegister(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(_address);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

public:
    PCA9685(uint8_t address = 0x40) : _address(address), _active(false) {}

    void init() {
        writeRegister(0x00, 0x00); // Mode1
        delay(10);
        writeRegister(0x00, 0x10); // Mode1 (Sleep)
        writeRegister(0xFE, 0x79); // Prescale (approx 50Hz)
        writeRegister(0x00, 0xA1); // Mode1 (Auto-increment, Restart)
        
        _active = true;
        Serial.println("I2C Online - Mixing Mode Active");
        digitalWrite(LED_GOOD, HIGH);
        digitalWrite(LED_ERROR, LOW);
    }

    void setPWM(uint8_t channel, int16_t duty_us) {
        if (!_active) return;
        
        // Internal driver safety clamp (1100 to 1900)
        duty_us = constrain(duty_us, 1100, 1900);

        // Convert microseconds to 12-bit duty cycle (0-4095) for 50Hz (20ms period)
        uint16_t duty = (uint16_t)((uint32_t)duty_us * 4096 / 20000);

        uint8_t reg = 0x06 + 4 * channel;
        Wire.beginTransmission(_address);
        Wire.write(reg);
        Wire.write(0);             // LEDx_ON_L
        Wire.write(0);             // LEDx_ON_H
        Wire.write(duty & 0xFF);   // LEDx_OFF_L
        Wire.write(duty >> 8);     // LEDx_OFF_H
        
        if (Wire.endTransmission() != 0) {
            _active = false;
            digitalWrite(LED_GOOD, LOW);
            digitalWrite(LED_ERROR, HIGH);
        }
    }
};

// ==========================================
// SBUS Reader Class
// ==========================================
class SBUSReader {
private:
    HardwareSerial* _uart;
    uint8_t _buffer[25];
    uint8_t _bufIndex;

public:
    int16_t mapped_channels[16];
    bool failsafe;

    SBUSReader() {
        _uart = &Serial1;
        failsafe = true;
        for(int i = 0; i < 16; i++) mapped_channels[i] = 1500;
        _bufIndex = 0;
    }

    void begin() {
        // SBUS is typically 100000 baud, 8 bits, Even parity, 2 stop bits (8E2).
        // Your original MPY code used parity=0 (None), so we use SERIAL_8N2 here.
        // If your receiver requires standard Even parity, change SERIAL_8N2 to SERIAL_8E2.
        // The 'true' at the end enables hardware RX inversion on the ESP32.
        _uart->begin(100000, SERIAL_8N2, SBUS_RX, SBUS_TX, true);
    }

    bool update() {
        while (_uart->available()) {
            uint8_t c = _uart->read();
            
            if (_bufIndex == 0) {
                if (c == 0x0F) {
                    _buffer[0] = c;
                    _bufIndex = 1;
                }
            } else {
                _buffer[_bufIndex++] = c;
                if (_bufIndex == 25) {
                    _bufIndex = 0;
                    // Check end byte (0x00)
                    if (_buffer[24] == 0x00) {
                        decode(&_buffer[1]); // Decode the 24 payload bytes
                        return true;
                    }
                }
            }
        }
        return false;
    }

    void decode(uint8_t* f) {
        int16_t c[16];
        c[0]  = (f[0]  | f[1] << 8) & 0x07FF;
        c[1]  = (f[1] >> 3 | f[2] << 5) & 0x07FF;
        c[2]  = (f[2] >> 6 | f[3] << 2 | f[4] << 10) & 0x07FF;
        c[3]  = (f[4] >> 1 | f[5] << 7) & 0x07FF;
        c[4]  = (f[5] >> 4 | f[6] << 4) & 0x07FF;
        c[5]  = (f[6] >> 7 | f[7] << 1 | f[8] << 9) & 0x07FF;
        c[6]  = (f[8] >> 2 | f[9] << 6) & 0x07FF;
        c[7]  = (f[9] >> 5 | f[10] << 3) & 0x07FF;
        c[8]  = (f[11] | f[12] << 8) & 0x07FF;
        c[9]  = (f[12] >> 3 | f[13] << 5) & 0x07FF;
        c[10] = (f[13] >> 6 | f[14] << 2 | f[15] << 10) & 0x07FF;
        c[11] = (f[15] >> 1 | f[16] << 7) & 0x07FF;
        c[12] = (f[16] >> 4 | f[17] << 4) & 0x07FF;
        c[13] = (f[17] >> 7 | f[18] << 1 | f[19] << 9) & 0x07FF;
        c[14] = (f[19] >> 2 | f[20] << 6) & 0x07FF;
        c[15] = (f[20] >> 5 | f[21] << 3) & 0x07FF;

        failsafe = bool(f[22] & 0x08);

        for (int i = 0; i < 16; i++) {
            // Scale SBUS (172-1811) to PWM (1000-2000)
            int16_t val = (int16_t)((c[i] - 172) * 1000 / 1639 + 1000);
            mapped_channels[i] = val;
        }
    }
};

// ==========================================
// Global Objects & Variables
// ==========================================
PCA9685 pca;
SBUSReader sbus;

unsigned long last_heartbeat = 0;
const unsigned long heartbeat_interval = 500;
const int16_t DEADZONE = 40; 

// ==========================================
// Setup
// ==========================================
void setup() {
    Serial.begin(115200);
    
    pinMode(LED_GOOD, OUTPUT);
    pinMode(LED_ERROR, OUTPUT);
    pinMode(LED_HEARTBEAT, OUTPUT);

    Wire.begin(I2C_SDA, I2C_SCL, 400000);

    pca.init();
    sbus.begin();

    Serial.println("Initializing System...");
    delay(1000);

    Serial.println("Arming Motors (1500us)...");
    for (int x = 0; x < 16; x++) {
        pca.setPWM(x, 1500);
    }
    delay(1000);
    Serial.println("System Ready.");
}

// ==========================================
// Main Loop
// ==========================================
void loop() {
    unsigned long current_time = millis();

    // Non-blocking Heartbeat LED
    if (current_time - last_heartbeat >= heartbeat_interval) {
        digitalWrite(LED_HEARTBEAT, !digitalRead(LED_HEARTBEAT));
        last_heartbeat = current_time;
    }

    if (sbus.update()) {
        if (sbus.failsafe) {
            // Emergency Stop: All motors to neutral
            for (int i = 0; i < 16; i++) {
                pca.setPWM(i, 1500);
            }
        } else {
            int16_t* ch = sbus.mapped_channels;

            // Calculate offsets from neutral (1500)
            int16_t sway_off  = ch[0] - 1500;
            int16_t surge_off = ch[1] - 1500;
            int16_t heave_off = ch[2] - 1500;
            int16_t yaw_off   = ch[3] - 1500;

            // Apply deadzone
            int16_t sway  = abs(sway_off)  > DEADZONE ? sway_off  : 0;
            int16_t surge = abs(surge_off) > DEADZONE ? surge_off : 0;
            int16_t heave = abs(heave_off) > DEADZONE ? heave_off : 0;
            int16_t yaw   = abs(yaw_off)   > DEADZONE ? yaw_off   : 0;

            // 4-Motor Horizontal Mixing
            int16_t p0 = 1500 + surge + sway + yaw;
            int16_t p1 = 1500 + surge - sway - yaw;
            int16_t p2 = 1500 + surge - sway + yaw;
            int16_t p3 = 1500 + surge + sway - yaw;

            // 2-Motor Vertical Mixing
            int16_t p4 = 1500 + heave;
            int16_t p5 = 1500 + heave;

            // Apply mixing (Internal PCA class handles the 1100-1900 clamp)
            pca.setPWM(0, p0);
            pca.setPWM(1, p1);
            pca.setPWM(2, p2);
            pca.setPWM(3, p3);
            pca.setPWM(4, p4);
            pca.setPWM(5, p5);

            // Auxiliary Channels (Map SBUS Ch 5-14 directly to PCA PWM Ch 6-15)
            for (int i = 0; i < 10; i++) { 
                pca.setPWM(i + 6, ch[i + 4]);
            }
        }
    }
    
    delay(1);
}