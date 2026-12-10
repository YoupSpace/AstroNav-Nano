#pragma once

#include <Arduino.h>
#include <SPI.h>

enum class FlightState {
  Booting,
  Calibrating,
  Idle,
  UsbMode,
  Armed,
  Boost,
  Coast,
  Descent,
  Landed,
  Fault
};

struct ImuSample {
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t gx;
  int16_t gy;
  int16_t gz;
};

struct BoardHealth {
  bool coreTickOk = false;
  bool heapOk = false;
  bool spiOk = false;
  bool imuWhoAmIOk = false;
  bool imuConfigOk = false;
  bool imuStreamOk = false;
  bool baroOk = false;
  bool flashFsOk = false;
  bool usbStorageOk = false;
  bool vinOk = false;
  bool warning = false;
  bool critical = false;
};

extern SPISettings spiSettings;
extern BoardHealth boardHealth;
extern float gravityAxisX;
extern float gravityAxisY;
extern float gravityAxisZ;
extern float gyroBiasX;
extern float gyroBiasY;
extern float gyroBiasZ;
// Accelerometer magnitude at rest from the pad calibration (about 1 g; not scale-corrected).
extern float padGravityMagG;
// True when the gyro UI low-pass (ODR/16) was written and read back at IMU configuration.
extern bool imuGyroLpfOk;
// Failed IMU read attempts in readImuFrame (each one costs a 2 ms delay), since boot.
extern uint32_t imuReadRetries;
extern float filteredTemperature;
extern float filteredPressure;
extern float filteredAltitude;
extern float baselinePressureHpa;
extern float currentTemperature;
extern float currentPressure;
extern float currentAltitude;
extern float currentVerticalVelocity;
extern float currentRollDeg;
extern float currentPitchDeg;
extern float currentAx;
extern float currentAy;
extern float currentAz;
extern float currentGx;
extern float currentGy;
extern float currentGz;
extern bool imuInitialized;
extern bool pyroLatched;
extern uint32_t bootMs;
extern uint32_t bootPulseUntilMs;
extern uint32_t pyroPulseUntilMs;

constexpr uint8_t PIN_MISO = 4;
constexpr uint8_t PIN_SCK = 6;
constexpr uint8_t PIN_MOSI = 7;
constexpr uint8_t PIN_CS_IMU = 9;
constexpr uint8_t PIN_CS_BMP = 12;
constexpr uint8_t PIN_PYRO = 1;
constexpr uint8_t PIN_SERVO_1 = 2;
constexpr uint8_t PIN_SERVO_2 = 3;
constexpr uint8_t PIN_BUZZER = 19;  // Nano v1.2 only (BoardHardware::hasBuzzerPad)
constexpr uint8_t PIN_VIN_SENSE = 27;
constexpr uint8_t WS2812_PIN = 0;
// Two WS2812 status LEDs, chained on WS2812_PIN. Both always show the same colour. On a board
// with one LED the data for the second one is simply not used.
constexpr uint16_t STATUS_LED_COUNT = 2;

constexpr uint8_t ICM45686_EXPECTED_ID = 0xE9;
constexpr uint8_t ICM_REG_ACCEL_DATA_X1_UI = 0x00;
constexpr uint8_t ICM_REG_GYRO_DATA_X1_UI = 0x06;
constexpr uint8_t ICM_REG_TEMP_DATA1_UI = 0x0C;
constexpr uint8_t ICM_REG_PWR_MGMT0 = 0x10;
constexpr uint8_t ICM_REG_ACCEL_CONFIG0 = 0x1B;
constexpr uint8_t ICM_REG_GYRO_CONFIG0 = 0x1C;
constexpr uint8_t ICM_REG_REG_MISC2 = 0x7F;
// Indirect register access (DS-000577 section 14 and register map).
constexpr uint8_t ICM_REG_IREG_ADDR_15_8 = 0x7C;
constexpr uint8_t ICM_REG_IREG_DATA = 0x7E;
constexpr uint32_t IMU_IREG_GAP_US = 10;   // datasheet minimum: 4 us
// IPREG_SYS1 base 0xA400 + REG_172 (0xAC): GYRO_UI_LPFBW_SEL in bits 2:0.
constexpr uint16_t ICM_IREG_GYRO_UI_LPF = 0xA4AC;
// 000 bypass, 001 ODR/4, 010 ODR/8, 011 ODR/16, 100 ODR/32, 101 ODR/64, 110/111 ODR/128.
constexpr uint8_t ICM_GYRO_UI_LPFBW_ODR_DIV16 = 0x03;

bool testCoreTick();
bool testHeap();
bool readInputVoltage(float &voltage);
bool readBaroSample(float &temperature, float &pressureHpa);
bool configureBaroFiltering();
bool readImuFrame(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);
bool configureGyroUiLowPass();
// Single attempt, no retry and no delay: for the 200 Hz attitude tick, which must never stall.
bool readImuFrameOnce(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);
bool verifyImuStream();
bool configureImu();
bool calibratePadOrientation();
bool setFlightState(enum FlightState nextState);
void firePyro();
void firePyroTestPulse();
void updatePyroOutput();
void recordFaultAndSafeStop();
uint8_t readRegister(uint8_t csPin, uint8_t regAddr, SPISettings settings);
uint8_t readRegister(uint8_t csPin, uint8_t regAddr);
void writeRegister(uint8_t csPin, uint8_t regAddr, uint8_t value, SPISettings settings);
void writeRegister(uint8_t csPin, uint8_t regAddr, uint8_t value);
ImuSample decodeSample(const uint8_t *rawData);
float magnitude3(float x, float y, float z);  // defined in main.cpp
void runFastImuTick();                         // defined in main.cpp: 200 Hz attitude tick
