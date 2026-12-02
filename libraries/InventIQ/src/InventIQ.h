#ifndef INVENTIQ_H
#define INVENTIQ_H

#include <Arduino.h>
#include <Wire.h>
#include <FastLED.h>
#include <math.h>

// InventIQ is designed for the ESP32-S3-based InventIQ STEM board.
// The ARGB output pin is a FastLED compile-time parameter. Override this macro
// before including InventIQ.h only if you have a different PCB revision.
#ifndef INVENTIQ_ARGB_PIN
#define INVENTIQ_ARGB_PIN 41
#endif

static constexpr uint8_t INVENTIQ_MATRIX_WIDTH  = 5;
static constexpr uint8_t INVENTIQ_MATRIX_HEIGHT = 5;
static constexpr uint8_t INVENTIQ_MATRIX_LEDS   = 25;

struct InventIQConfig {
  // On-board status LEDs
  uint8_t ledPins[2] = {1, 2};

  // Pushbuttons (wired to GND when pressed)
  uint8_t buttonPins[2] = {40, 39};

  // Motor driver inputs: [motor][input 1 or 2]
  // Motor A = MA1 GPIO16, MA2 GPIO15; Motor B = MB1 GPIO18, MB2 GPIO17.
  uint8_t motorPins[2][2] = {{16, 15}, {18, 17}};
  bool invertMotorA = false;
  bool invertMotorB = false;

  // IR sensor analogue outputs in IR1..IR5 order
  uint8_t irSensorPins[5] = {8, 6, 5, 7, 4};
  uint8_t irPowerSwitchPin = 42;  // HIGH enables IR emitters

  // Six touch inputs in the board designer supplied order. These GPIOs are
  // shared with expansion and/or IR functions; see the README shared-pin table.
  uint8_t touchPins[6] = {10, 11, 12, 6, 3, 9};

  // Servo headers: Servo 1 = GPIO13, Servo 2 = GPIO21
  uint8_t servoPins[2] = {13, 21};

  // Passive buzzer
  uint8_t buzzerPin = 38;

  // Battery voltage divider output: GPIO14 (ADC-capable on ESP32-S3).
  uint8_t batterySensePin = 14;
  float batteryDividerHighOhms = 100000.0f;
  float batteryDividerLowOhms  = 100000.0f;

  // Expansion header pins supplied by the board designer. These are shared
  // with on-board functions; only use one function per shared GPIO at a time.
  // Analog: A0=GPIO3, A1=GPIO9, A2=GPIO4.
  // Digital: D0=GPIO12, D1=GPIO11, D2=GPIO10.
  uint8_t expansionAnalogPins[3]  = {3, 9, 4};
  uint8_t expansionDigitalPins[3] = {12, 11, 10};

  // GY-87 I2C bus
  uint8_t i2cSdaPin = 47;
  uint8_t i2cSclPin = 48;
  uint32_t i2cClockHz = 100000;

  // Capacitive touch thresholds. ESP32-S3 touchRead values generally rise
  // when touched. Adjust after checking actual raw readings on your PCB.
  float touchDeltaPercent = 0.05f;
  uint16_t touchMinDelta = 40;
  float touchNoiseMultiplier = 3.0f;
  float touchReleaseRatio = 0.55f;
  float touchFilterAlpha = 0.45f;
};

class InventIQ {
public:
  enum class LED : uint8_t { LED1 = 0, LED2 = 1 };
  enum class Button : uint8_t { BUT1 = 0, BUT2 = 1 };
  enum class Motor : uint8_t { A = 0, B = 1 };
  enum class MotorDirection : uint8_t { Forward, Reverse, Coast, Brake };
  enum class IR : uint8_t { IR1 = 0, IR2 = 1, IR3 = 2, IR4 = 3, IR5 = 4 };
  enum class TouchPad : uint8_t { Pad1 = 0, Pad2 = 1, Pad3 = 2, Pad4 = 3, Pad5 = 4, Pad6 = 5 };
  enum class ServoChannel : uint8_t { Servo1 = 0, Servo2 = 1 };
  enum class ExpansionAnalog : uint8_t { A0 = 0, A1 = 1, A2 = 2 };
  enum class ExpansionDigital : uint8_t { D0 = 0, D1 = 1, D2 = 2 };

  struct IMUStatus {
    bool mpu6050 = false;
    bool hmc5883l = false;
    bool qmc5883l = false;
    bool bmp180 = false;
  };

  struct IMUData {
    bool accelGyroValid = false;
    bool magnetometerValid = false;
    bool barometerValid = false;

    // MPU6050 values: acceleration in g, angular velocity in degrees/second.
    float accelX_g = NAN;
    float accelY_g = NAN;
    float accelZ_g = NAN;
    float gyroX_dps = NAN;
    float gyroY_dps = NAN;
    float gyroZ_dps = NAN;
    float mpuTemperatureC = NAN;

    // Magnetometer values in microtesla (uT), approximate scale factors.
    float magX_uT = NAN;
    float magY_uT = NAN;
    float magZ_uT = NAN;

    // BMP180 values
    float barometerTemperatureC = NAN;
    float pressurePa = NAN;
    float altitudeM = NAN;
  };

  explicit InventIQ(const InventIQConfig &config = InventIQConfig());
  bool begin();
  void update();  // Call regularly in loop(); services non-blocking ARGB animation.

  // On-board LEDs and buttons
  void setLED(LED led, bool on);
  bool readButton(Button button);  // true = pressed; includes software debounce

  // IR sensors: emitter power is off by default.
  void setIRPower(bool enabled, uint16_t settleMs = 5);
  bool isIRPowerEnabled() const;
  uint16_t readIR(IR sensor);             // 12-bit ADC raw value (nominal 0..4095)
  uint32_t readIRMillivolts(IR sensor);   // ADC-calibrated millivolts

  // Capacitive touch
  uint32_t readTouchRaw(TouchPad pad);
  bool calibrateTouchPads(uint8_t samples = 40, uint8_t sampleDelayMs = 3);
  bool isTouched(TouchPad pad);           // Call calibrateTouchPads() first
  void setTouchThresholds(float deltaPercent, uint16_t minDelta,
                          float noiseMultiplier = 3.0f,
                          float releaseRatio = 0.55f);

  // ARGB 5x5 matrix
  void clearMatrix();
  void fillMatrix(const CRGB &color);
  void setMatrixBrightness(uint8_t brightness); // 0..255
  void setPixel(uint8_t row, uint8_t column, const CRGB &color);
  void setPixel(uint8_t row, uint8_t column,
                uint8_t red, uint8_t green, uint8_t blue);
  void setPixelByIndex(uint8_t index, const CRGB &color);
  int16_t matrixIndex(uint8_t row, uint8_t column) const;
  void showMatrix();
  void startRainbow(uint16_t frameIntervalMs = 20, uint8_t hueStep = 7);
  void stopRainbow(bool clear = false);
  bool isRainbowRunning() const;

  // Motors (DRV8833-compatible dual H-bridge semantics).
  // Speed is 0..255. Coast = both inputs LOW; Brake = both inputs HIGH.
  void setMotor(Motor motor, MotorDirection direction, uint8_t speed = 255);
  void stopMotor(Motor motor, bool brake = false);
  void stopAllMotors(bool brake = false);

  // Servos
  bool attachServo(ServoChannel servo, int minPulseUs = 500, int maxPulseUs = 2400);
  void writeServoAngle(ServoChannel servo, int angle); // 0..180 degrees
  void writeServoMicroseconds(ServoChannel servo, int pulseUs);
  void detachServo(ServoChannel servo);
  bool isServoAttached(ServoChannel servo);

  // Passive buzzer
  void playTone(uint16_t frequencyHz, uint32_t durationMs = 0);
  void stopTone();

  // Battery monitoring. Returns NAN unless the configured pin supports ADC
  // and both divider resistor values are configured above zero.
  bool isBatteryMonitoringAvailable() const;
  float readBatteryVoltage();

  // Expansion GPIOs. They overlap with on-board nets; use one function at a
  // time on a shared pin, and do not assume these six connector signals are
  // electrically independent from the on-board sensors.
  uint16_t readExpansionAnalog(ExpansionAnalog pin);
  uint32_t readExpansionAnalogMillivolts(ExpansionAnalog pin);
  void setExpansionDigitalMode(ExpansionDigital pin, uint8_t mode);
  void writeExpansionDigital(ExpansionDigital pin, bool high);
  bool readExpansionDigital(ExpansionDigital pin);

  // GY-87: MPU6050 + HMC5883L or QMC5883L + BMP180.
  // begin() initializes Wire; call beginIMU() to detect/configure sensors.
  bool beginIMU();
  IMUStatus getIMUStatus() const;
  bool readIMU(IMUData &data);

  const InventIQConfig &getConfig() const;

private:
  struct TouchState {
    float baseline = 0.0f;
    float filtered = 0.0f;
    float noise = 0.0f;
    bool calibrated = false;
    bool active = false;
  };

  struct ButtonState {
    bool raw = true;
    bool stable = true;
    uint32_t lastChangeMs = 0;
  };

  struct BMP180Calibration {
    int16_t ac1 = 0, ac2 = 0, ac3 = 0;
    uint16_t ac4 = 0, ac5 = 0, ac6 = 0;
    int16_t b1 = 0, b2 = 0, mb = 0, mc = 0, md = 0;
  };

  InventIQConfig _cfg;
  TouchState _touch[6];
  ButtonState _buttons[2];
  // Servo PWM is implemented with LEDC (not ESP32Servo/MCPWM) to avoid
  // legacy-vs-new MCPWM driver conflicts on newer ESP32 Arduino cores.
  bool _servoAttached[2] = {false, false};
  int _servoMinPulseUs[2] = {500, 500};
  int _servoMaxPulseUs[2] = {2400, 2400};
  int _servoPulseUs[2] = {1500, 1500};
  CRGB _leds[INVENTIQ_MATRIX_LEDS];

  bool _begun = false;
  bool _irPower = false;
  bool _rainbow = false;
  uint8_t _rainbowHue = 0;
  uint16_t _rainbowIntervalMs = 20;
  uint8_t _rainbowHueStep = 7;
  uint8_t _brightness = 32;
  uint32_t _lastRainbowMs = 0;
  uint32_t _lastButtonPollMs[2] = {0, 0};

  IMUStatus _imuStatus;
  BMP180Calibration _bmpCal;
  uint8_t _magKind = 0; // 0=none, 1=HMC5883L, 2=QMC5883L
  uint8_t _mpuAddress = 0x68;

  static uint8_t indexOf(LED v);
  static uint8_t indexOf(Button v);
  static uint8_t indexOf(Motor v);
  static uint8_t indexOf(IR v);
  static uint8_t indexOf(TouchPad v);
  static uint8_t indexOf(ServoChannel v);
  static uint8_t indexOf(ExpansionAnalog v);
  static uint8_t indexOf(ExpansionDigital v);
  static bool isADC1OrADC2PinOnESP32S3(uint8_t pin);

  bool probeI2C(uint8_t address);
  bool writeRegister(uint8_t address, uint8_t reg, uint8_t value);
  bool readRegisters(uint8_t address, uint8_t reg, uint8_t *data, size_t length);
  bool readSigned16(uint8_t address, uint8_t reg, int16_t &value);
  bool beginBMP180();
  bool readMPU6050(IMUData &data);
  bool readMagnetometer(IMUData &data);
  bool readBMP180(IMUData &data);
};

#endif // INVENTIQ_H
