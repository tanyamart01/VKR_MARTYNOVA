#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdint.h>
#include <Wire.h>

#define DEVICE_ADDRESS 0x05
#define M1_MODE 0x44

// Пины I2C для ESP32 30-pin
#define I2C_SDA 21
#define I2C_SCL 22

// Пины для энкодеров
#define ENC1_A 18 // Левый энкодер (прерывание)
#define ENC1_B 19 // Левый энкодер (направление)
#define ENC2_A 4  // Правый энкодер (прерывание)
#define ENC2_B 5  // Правый энкодер (направление)

// Глобальные переменные энкодеров
volatile int64_t encoder1Count = 0;
volatile int64_t encoder2Count = 0;

bool deviceAvailable = false;

// --- Настройки сети ---
const char *ssid = "ANDROID_LAB_33";
const char *password = "02091991";

// Порты для обмена
const unsigned int localPort = 4210;
const char *remoteIp = "192.168.10.140";
const unsigned int remotePort = 4211;

WiFiUDP udp;

// --- Структуры данных ---
#pragma pack(push, 1)
struct CommandPacket {
    float linear_x;
    float angular_z;
};

struct StatePacket {
    int64_t left_ticks;
    int64_t right_ticks;
};
#pragma pack(pop)

CommandPacket cmd_in = {0.0f, 0.0f};
StatePacket state_out = {0, 0};

// Таймеры
unsigned long last_send_time = 0;
const unsigned long send_interval = 50;

// --- НАСТРОЙКИ PID ---
float Kp = 1;
float Ki = 0.0;
float Kd = 0.0;

double integral_l = 0;
double integral_r = 0;
float prev_error_l = 0.0;
float prev_error_r = 0.0;
float prev_deriv_l = 0.0;
float prev_deriv_r = 0.0;

const float integral_limit = 50.0;

// Целевые скорости (тики/сек)
float target_speed_l = 0;
float target_speed_r = 0;

// Прототипы функций
void initEncoders();
void resetEncoders();
void applyPID(unsigned long current_time);
bool checkDevice();
void sendDualMotorCommand(int p1, int p2);
void scanI2CBus();
void stopMotors();
void receiveCommands();
void sendState();

//-------------------------------------------------------------------------------------------------
// ЭНКОДЕРЫ
//-------------------------------------------------------------------------------------------------
void IRAM_ATTR encoder1ISR() {
    int b = digitalRead(ENC1_B);
    if (b == HIGH) {
        encoder1Count++;
    } else {
        encoder1Count--;
    }
}

void IRAM_ATTR encoder2ISR() {
    int b = digitalRead(ENC2_B);
    if (b == HIGH) {
        encoder2Count--;
    } else {
        encoder2Count++;
    }
}

void initEncoders() {
    pinMode(ENC1_A, INPUT_PULLUP);
    pinMode(ENC1_B, INPUT_PULLUP);
    pinMode(ENC2_A, INPUT_PULLUP);
    pinMode(ENC2_B, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC1_A), encoder1ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A), encoder2ISR, RISING);

    Serial.println("✓ Энкодеры инициализированы");
}

void resetEncoders() {
    encoder1Count = 0;
    encoder2Count = 0;
    Serial.println("Счетчики энкодеров сброшены!");
}

//-------------------------------------------------------------------------------------------------
// PID СКОРОСТИ С ФИЛЬТРАЦИЕЙ
//-------------------------------------------------------------------------------------------------
void applyPID(unsigned long current_time) {
    static unsigned long last_time = 0;
    static double last_enc1 = 0;
    static double last_enc2 = 0;

    if (last_time == 0) {
        last_time = current_time;
        last_enc1 = encoder1Count;
        last_enc2 = encoder2Count;
        return;
    }

    unsigned long dt_ms = current_time - last_time;
    if (dt_ms < 10) return;

    float dt = dt_ms / 1000.0f;
    last_time = current_time;

    double cur_enc1 = encoder1Count;
    double cur_enc2 = encoder2Count;
    float speed_l = (cur_enc1 - last_enc1) / dt;
    float speed_r = (cur_enc2 - last_enc2) / dt;

    last_enc1 = cur_enc1;
    last_enc2 = cur_enc2;

    // --- ПИД для левого колеса ---
    float error_l = target_speed_l - speed_l;
    integral_l += error_l * dt;
    integral_l = constrain(integral_l, -integral_limit/Ki, integral_limit/Ki);

    float derivative_l = (error_l - prev_error_l) / dt;
    derivative_l = 0.7f * prev_deriv_l + 0.3f * derivative_l;
    prev_deriv_l = derivative_l;

    float output_l = Kp * error_l + Ki * integral_l + Kd * derivative_l;
    prev_error_l = error_l;

    // --- ПИД для правого колеса ---
    float error_r = target_speed_r - speed_r;
    integral_r += error_r * dt;
    integral_r = constrain(integral_r, -integral_limit/Ki, integral_limit/Ki);

    float derivative_r = (error_r - prev_error_r) / dt;
    derivative_r = 0.7f * prev_deriv_r + 0.3f * derivative_r;
    prev_deriv_r = derivative_r;

    float output_r = Kp * error_r + Ki * integral_r + Kd * derivative_r;
    prev_error_r = error_r;

    int power_l = constrain((int)output_l, -100, 100);
    int power_r = constrain((int)output_r, -100, 100);

    if (abs(target_speed_l) < 0.5f && abs(target_speed_r) < 0.5f) {
        power_l = 0;
        power_r = 0;
        integral_l = 0;
        integral_r = 0;
        prev_error_l = 0;
        prev_error_r = 0;
        prev_deriv_l = 0;
        prev_deriv_r = 0;
    }

    if (current_time % 1000 < 50) {
        Serial.printf("PID: L_tgt=%.0f spd=%.0f err=%.1f out=%d | R_tgt=%.0f spd=%.0f err=%.1f out=%d\n",
                     target_speed_l, speed_l, error_l, power_l,
                     target_speed_r, speed_r, error_r, power_r);
    }

    sendDualMotorCommand(power_l, power_r);

    
}

//-------------------------------------------------------------------------------------------------
// I2C МОТОРЫ
//-------------------------------------------------------------------------------------------------
bool checkDevice() {
    Wire.beginTransmission(DEVICE_ADDRESS);
    uint8_t error = Wire.endTransmission(true);

    if (error == 0) {
        if (!deviceAvailable) {
            Serial.println("✓ Мотор-контроллер обнаружен!");
            deviceAvailable = true;
        }
        return true;
    } else {
        if (deviceAvailable) {
            Serial.printf("✗ Мотор-контроллер потерян! Ошибка: %d\n", error);
            deviceAvailable = false;
        }
        return false;
    }
}

void sendDualMotorCommand(int p1, int p2) {
    if (!checkDevice()) return;

    p1 = constrain(p1, -100, 100);
    p2 = constrain(p2, -100, 100);

    int8_t m1_val = (int8_t)p1;
    int8_t m2_val = (int8_t)p2;

    Wire.beginTransmission(DEVICE_ADDRESS);
    Wire.write(M1_MODE);
    Wire.write(0x00);
    Wire.write(m1_val);
    Wire.write(m2_val);
    Wire.write(0x00);
    uint8_t error = Wire.endTransmission();

    if (error != 0) Serial.printf("I2C Error: %d\n", error);
}

//-------------------------------------------------------------------------------------------------
// СКАНИРОВАНИЕ I2C
//-------------------------------------------------------------------------------------------------
void scanI2CBus() {
    Serial.println("\n=== СКАНИРОВАНИЕ I2C ШИНЫ ===");
    int nDevices = 0;

    for (uint8_t address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        uint8_t error = Wire.endTransmission(true);

        if (error == 0) {
            Serial.printf("Найдено устройство: 0x%02X\n", address);
            nDevices++;
            if (address == DEVICE_ADDRESS) {
                Serial.println("  >>> Это ваш мотор-контроллер!");
            }
        }
    }

    if (nDevices == 0) {
        Serial.println("Устройства не найдены!");
    }
    Serial.println("=============================\n");
}

void stopMotors() {
    sendDualMotorCommand(0, 0);
    Serial.println("Моторы остановлены");
}

void setup() {
    Serial.begin(115200);

    Serial.print("Connecting to WiFi....");
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println("\nConnected! IP: " + WiFi.localIP().toString());

    udp.begin(localPort);

    initEncoders();
    resetEncoders();

    Serial.printf("Инициализация I2C: SDA=GPIO%d, SCL=GPIO%d\n", I2C_SDA, I2C_SCL);
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(10000);
    delay(100);

    scanI2CBus();

    if (checkDevice()) {
        Serial.println("\n✓ Мотор-контроллер готов к работе!\n");
    }

    delay(2000);
}

void receiveCommands() {
    int packetSize = udp.parsePacket();
    if (packetSize == sizeof(CommandPacket)) {
        udp.read((char *)&cmd_in, sizeof(CommandPacket));

        float k = 100.0;
        target_speed_l = (cmd_in.linear_x - cmd_in.angular_z) * k;
        target_speed_r = (cmd_in.linear_x + cmd_in.angular_z) * k;

    }
}

void sendState() {
    state_out.left_ticks = encoder1Count;
    state_out.right_ticks = encoder2Count;

    udp.beginPacket(remoteIp, remotePort);
    udp.write((const uint8_t *)&state_out, sizeof(StatePacket));
    udp.endPacket();
}

void loop() {
    receiveCommands();
    
    unsigned long current_time = millis();

    sendDualMotorCommand(target_speed_l, target_speed_r);
    
    // applyPID(current_time);

    
    if (current_time - last_send_time >= send_interval) {
        sendState();
        last_send_time = current_time;
    }
}