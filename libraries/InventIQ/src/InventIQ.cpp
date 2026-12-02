#include "InventIQ.h"
#include <esp32-hal-ledc.h>

InventIQ::InventIQ(const InventIQConfig &config)
  : _cfg(config) {
  for (uint8_t i = 0; i < INVENTIQ_MATRIX_LEDS; ++i) {
    _leds[i] = CRGB::Black;
  }
}

bool InventIQ::begin() {
  if (_begun) return true;

  analogReadResolution(12);

  for (uint8_t i = 0; i < 2; ++i) {
    pinMode(_cfg.ledPins[i], OUTPUT);
    digitalWrite(_cfg.ledPins[i], LOW);

    pinMode(_cfg.buttonPins[i], INPUT_PULLUP);
    _buttons[i].raw = digitalRead(_cfg.buttonPins[i]);
    _buttons[i].stable = _buttons[i].raw;
    _buttons[i].lastChangeMs = millis();

    pinMode(_cfg.motorPins[i][0], OUTPUT);
    pinMode(_cfg.motorPins[i][1], OUTPUT);
    digitalWrite(_cfg.motorPins[i][0], LOW);
    digitalWrite(_cfg.motorPins[i][1], LOW);
  }

  pinMode(_cfg.irPowerSwitchPin, OUTPUT);
  digitalWrite(_cfg.irPowerSwitchPin, LOW);
  _irPower = false;

  pinMode(_cfg.buzzerPin, OUTPUT);
  digitalWrite(_cfg.buzzerPin, LOW);
  noTone(_cfg.buzzerPin);

  // Configure analogue attenuation for the sensor/expansion ADC pins.
  for (uint8_t i = 0; i < 5; ++i) {
    if (isADC1OrADC2PinOnESP32S3(_cfg.irSensorPins[i])) {
      analogSetPinAttenuation(_cfg.irSensorPins[i], ADC_11db);
    }
  }
  for (uint8_t i = 0; i < 3; ++i) {
    if (isADC1OrADC2PinOnESP32S3(_cfg.expansionAnalogPins[i])) {
      analogSetPinAttenuation(_cfg.expansionAnalogPins[i], ADC_11db);
    }
  }
  if (isADC1OrADC2PinOnESP32S3(_cfg.batterySensePin)) {
    analogSetPinAttenuation(_cfg.batterySensePin, ADC_11db);
  }

  // FastLED needs a compile-time data pin; default is GPIO41.
  FastLED.addLeds<WS2812B, INVENTIQ_ARGB_PIN, GRB>(_leds, INVENTIQ_MATRIX_LEDS);
  FastLED.setBrightness(_brightness);
  FastLED.setDither(false);
  clearMatrix();

  if (Wire.begin(_cfg.i2cSdaPin, _cfg.i2cSclPin)) {
    Wire.setClock(_cfg.i2cClockHz);
  }

  _begun = true;
  return true;
}

void InventIQ::update() {
  if (!_begun || !_rainbow) return;

  const uint32_t now = millis();
  if (now - _lastRainbowMs < _rainbowIntervalMs) return;
  _lastRainbowMs = now;

  fill_rainbow(_leds, INVENTIQ_MATRIX_LEDS, _rainbowHue, _rainbowHueStep);
  ++_rainbowHue;
  FastLED.show();
}

uint8_t InventIQ::indexOf(LED v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(Button v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(Motor v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(IR v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(TouchPad v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(ServoChannel v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(ExpansionAnalog v) { return static_cast<uint8_t>(v); }
uint8_t InventIQ::indexOf(ExpansionDigital v) { return static_cast<uint8_t>(v); }

bool InventIQ::isADC1OrADC2PinOnESP32S3(uint8_t pin) {
  // ESP32-S3 ADC-capable GPIO range is GPIO1..GPIO20. GPIO21 is not ADC-capable.
  return pin >= 1 && pin <= 20;
}

const InventIQConfig &InventIQ::getConfig() const { return _cfg; }

// -----------------------------------------------------------------------------
// On-board LEDs and debounced buttons
// -----------------------------------------------------------------------------
void InventIQ::setLED(LED led, bool on) {
  const uint8_t i = indexOf(led);
  if (i >= 2) return;
  digitalWrite(_cfg.ledPins[i], on ? HIGH : LOW);
}

bool InventIQ::readButton(Button button) {
  const uint8_t i = indexOf(button);
  if (i >= 2) return false;

  const uint32_t now = millis();
  const bool reading = digitalRead(_cfg.buttonPins[i]);
  if (reading != _buttons[i].raw) {
    _buttons[i].raw = reading;
    _buttons[i].lastChangeMs = now;
  }
  if (now - _buttons[i].lastChangeMs >= 25) {
    _buttons[i].stable = _buttons[i].raw;
  }

  // The schematic uses a pull-up and the button shorts to GND when pressed.
  return _buttons[i].stable == LOW;
}

// -----------------------------------------------------------------------------
// IR power and ADC readings
// -----------------------------------------------------------------------------
void InventIQ::setIRPower(bool enabled, uint16_t settleMs) {
  pinMode(_cfg.irPowerSwitchPin, OUTPUT);
  digitalWrite(_cfg.irPowerSwitchPin, enabled ? HIGH : LOW);
  _irPower = enabled;
  if (enabled && settleMs > 0) delay(settleMs);
}

bool InventIQ::isIRPowerEnabled() const { return _irPower; }

uint16_t InventIQ::readIR(IR sensor) {
  const uint8_t i = indexOf(sensor);
  if (i >= 5) return 0;
  return static_cast<uint16_t>(analogRead(_cfg.irSensorPins[i]));
}

uint32_t InventIQ::readIRMillivolts(IR sensor) {
  const uint8_t i = indexOf(sensor);
  if (i >= 5 || !isADC1OrADC2PinOnESP32S3(_cfg.irSensorPins[i])) return 0;
  return static_cast<uint32_t>(analogReadMilliVolts(_cfg.irSensorPins[i]));
}

// -----------------------------------------------------------------------------
// Touch sensing
// -----------------------------------------------------------------------------
uint32_t InventIQ::readTouchRaw(TouchPad pad) {
  const uint8_t i = indexOf(pad);
  if (i >= 6) return 0;
  return static_cast<uint32_t>(touchRead(_cfg.touchPins[i]));
}

bool InventIQ::calibrateTouchPads(uint8_t samples, uint8_t sampleDelayMs) {
  if (samples < 8) samples = 8;

  bool allValid = true;
  for (uint8_t i = 0; i < 6; ++i) {
    uint64_t sum = 0;
    uint64_t sumSquares = 0;
    uint16_t valid = 0;

    for (uint8_t n = 0; n < samples; ++n) {
      const uint32_t raw = touchRead(_cfg.touchPins[i]);
      if (raw != 0) {
        sum += raw;
        sumSquares += static_cast<uint64_t>(raw) * raw;
        ++valid;
      }
      if (sampleDelayMs) delay(sampleDelayMs);
    }

    if (valid == 0) {
      _touch[i].calibrated = false;
      allValid = false;
      continue;
    }

    const float mean = static_cast<float>(sum) / valid;
    const float meanSquare = static_cast<float>(sumSquares) / valid;
    float variance = meanSquare - mean * mean;
    if (variance < 0.0f) variance = 0.0f;

    _touch[i].baseline = mean;
    _touch[i].filtered = mean;
    _touch[i].noise = sqrtf(variance);
    _touch[i].active = false;
    _touch[i].calibrated = true;
  }
  return allValid;
}

void InventIQ::setTouchThresholds(float deltaPercent, uint16_t minDelta,
                                  float noiseMultiplier, float releaseRatio) {
  _cfg.touchDeltaPercent = (deltaPercent < 0.0f) ? 0.0f : deltaPercent;
  _cfg.touchMinDelta = minDelta;
  _cfg.touchNoiseMultiplier = (noiseMultiplier < 0.0f) ? 0.0f : noiseMultiplier;
  if (releaseRatio < 0.1f) releaseRatio = 0.1f;
  if (releaseRatio > 0.95f) releaseRatio = 0.95f;
  _cfg.touchReleaseRatio = releaseRatio;
}

bool InventIQ::isTouched(TouchPad pad) {
  const uint8_t i = indexOf(pad);
  if (i >= 6 || !_touch[i].calibrated) return false;

  const uint32_t raw = touchRead(_cfg.touchPins[i]);
  if (raw == 0) return false;

  TouchState &s = _touch[i];
  s.filtered += _cfg.touchFilterAlpha * (static_cast<float>(raw) - s.filtered);

  float percentDelta = s.baseline * _cfg.touchDeltaPercent;
  float noiseDelta = s.noise * _cfg.touchNoiseMultiplier;
  float delta = static_cast<float>(_cfg.touchMinDelta);
  if (percentDelta > delta) delta = percentDelta;
  if (noiseDelta > delta) delta = noiseDelta;

  const float pressThreshold = s.baseline + delta;
  const float releaseThreshold = s.baseline + delta * _cfg.touchReleaseRatio;

  if (!s.active) {
    if (s.filtered > pressThreshold) {
      s.active = true;
    } else if (s.filtered < s.baseline + delta * 0.30f) {
      // Very slow drift compensation, only while well below press threshold.
      s.baseline += (s.filtered - s.baseline) * 0.0005f;
    }
  } else if (s.filtered < releaseThreshold) {
    s.active = false;
  }

  return s.active;
}

// -----------------------------------------------------------------------------
// ARGB matrix
// -----------------------------------------------------------------------------
void InventIQ::clearMatrix() {
  _rainbow = false;
  fill_solid(_leds, INVENTIQ_MATRIX_LEDS, CRGB::Black);
  FastLED.show();
}

void InventIQ::fillMatrix(const CRGB &color) {
  _rainbow = false;
  fill_solid(_leds, INVENTIQ_MATRIX_LEDS, color);
  FastLED.show();
}

void InventIQ::setMatrixBrightness(uint8_t brightness) {
  _brightness = brightness;
  FastLED.setBrightness(_brightness);
  FastLED.show();
}

int16_t InventIQ::matrixIndex(uint8_t row, uint8_t column) const {
  if (row >= INVENTIQ_MATRIX_HEIGHT || column >= INVENTIQ_MATRIX_WIDTH) return -1;
  // Coordinates: row 0 is top; column 0 is left.
  // The first serial LED is at the top-right, so even rows run right-to-left.
  const uint8_t offset = (row % 2 == 0)
      ? static_cast<uint8_t>((INVENTIQ_MATRIX_WIDTH - 1) - column)
      : column;
  return static_cast<int16_t>(row * INVENTIQ_MATRIX_WIDTH + offset);
}

void InventIQ::setPixel(uint8_t row, uint8_t column, const CRGB &color) {
  const int16_t index = matrixIndex(row, column);
  if (index < 0) return;
  _leds[index] = color;
}

void InventIQ::setPixel(uint8_t row, uint8_t column,
                        uint8_t red, uint8_t green, uint8_t blue) {
  setPixel(row, column, CRGB(red, green, blue));
}

void InventIQ::setPixelByIndex(uint8_t index, const CRGB &color) {
  if (index >= INVENTIQ_MATRIX_LEDS) return;
  _leds[index] = color;
}

void InventIQ::showMatrix() {
  _rainbow = false;
  FastLED.show();
}

void InventIQ::startRainbow(uint16_t frameIntervalMs, uint8_t hueStep) {
  _rainbow = true;
  _rainbowIntervalMs = (frameIntervalMs == 0) ? 1 : frameIntervalMs;
  _rainbowHueStep = hueStep;
  _lastRainbowMs = 0;
}

void InventIQ::stopRainbow(bool clear) {
  _rainbow = false;
  if (clear) {
    fill_solid(_leds, INVENTIQ_MATRIX_LEDS, CRGB::Black);
    FastLED.show();
  }
}

bool InventIQ::isRainbowRunning() const { return _rainbow; }

// -----------------------------------------------------------------------------
// Motors - two-input H-bridge logic compatible with DRV8833
// -----------------------------------------------------------------------------
void InventIQ::setMotor(Motor motor, MotorDirection direction, uint8_t speed) {
  const uint8_t m = indexOf(motor);
  if (m >= 2) return;

  const uint8_t pin1 = _cfg.motorPins[m][0];
  const uint8_t pin2 = _cfg.motorPins[m][1];
  const bool inverted = (m == 0) ? _cfg.invertMotorA : _cfg.invertMotorB;

  if (direction == MotorDirection::Coast) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
    return;
  }
  if (direction == MotorDirection::Brake) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, HIGH);
    return;
  }

  bool forward = direction == MotorDirection::Forward;
  if (inverted) forward = !forward;

  // Break-before-make when reversing the input polarity.
  analogWrite(pin1, 0);
  analogWrite(pin2, 0);
  delayMicroseconds(5);

  if (speed == 0) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
    return;
  }

  if (forward) {
    analogWrite(pin1, speed);
    digitalWrite(pin2, LOW);
  } else {
    digitalWrite(pin1, LOW);
    analogWrite(pin2, speed);
  }
}

void InventIQ::stopMotor(Motor motor, bool brake) {
  setMotor(motor, brake ? MotorDirection::Brake : MotorDirection::Coast, 0);
}

void InventIQ::stopAllMotors(bool brake) {
  stopMotor(Motor::A, brake);
  stopMotor(Motor::B, brake);
}

// -----------------------------------------------------------------------------
// Servos
// -----------------------------------------------------------------------------
namespace {
constexpr uint32_t INVENTIQ_SERVO_FREQUENCY_HZ = 50;
constexpr uint8_t INVENTIQ_SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t INVENTIQ_SERVO_PERIOD_US = 1000000UL / INVENTIQ_SERVO_FREQUENCY_HZ;
constexpr uint32_t INVENTIQ_SERVO_MAX_DUTY = (1UL << INVENTIQ_SERVO_RESOLUTION_BITS) - 1UL;
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
// Reserve two LEDC channels for servos when using Arduino-ESP32 2.x.
constexpr uint8_t INVENTIQ_SERVO_LEDC_CHANNELS[2] = {6, 7};
#endif
}

bool InventIQ::attachServo(ServoChannel servo, int minPulseUs, int maxPulseUs) {
  const uint8_t i = indexOf(servo);
  if (i >= 2) return false;
  if (_servoAttached[i]) return true;
  if (minPulseUs < 400) minPulseUs = 400;
  if (maxPulseUs > 2600) maxPulseUs = 2600;
  if (maxPulseUs <= minPulseUs) return false;

  const uint8_t pin = _cfg.servoPins[i];
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(pin, INVENTIQ_SERVO_FREQUENCY_HZ, INVENTIQ_SERVO_RESOLUTION_BITS)) {
    return false;
  }
#else
  const uint8_t channel = INVENTIQ_SERVO_LEDC_CHANNELS[i];
  if (ledcSetup(channel, INVENTIQ_SERVO_FREQUENCY_HZ, INVENTIQ_SERVO_RESOLUTION_BITS) <= 0) {
    return false;
  }
  ledcAttachPin(pin, channel);
#endif

  _servoMinPulseUs[i] = minPulseUs;
  _servoMaxPulseUs[i] = maxPulseUs;
  _servoAttached[i] = true;
  _servoPulseUs[i] = 1500;
  writeServoMicroseconds(servo, _servoPulseUs[i]);
  return true;
}

void InventIQ::writeServoAngle(ServoChannel servo, int angle) {
  const uint8_t i = indexOf(servo);
  if (i >= 2) return;
  if (!_servoAttached[i] && !attachServo(servo)) return;
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  const int pulseUs = _servoMinPulseUs[i] +
      ((int32_t)(_servoMaxPulseUs[i] - _servoMinPulseUs[i]) * angle) / 180;
  writeServoMicroseconds(servo, pulseUs);
}

void InventIQ::writeServoMicroseconds(ServoChannel servo, int pulseUs) {
  const uint8_t i = indexOf(servo);
  if (i >= 2) return;
  if (!_servoAttached[i] && !attachServo(servo)) return;
  if (pulseUs < _servoMinPulseUs[i]) pulseUs = _servoMinPulseUs[i];
  if (pulseUs > _servoMaxPulseUs[i]) pulseUs = _servoMaxPulseUs[i];
  _servoPulseUs[i] = pulseUs;

  uint32_t duty = ((uint64_t)pulseUs * INVENTIQ_SERVO_MAX_DUTY) /
                  INVENTIQ_SERVO_PERIOD_US;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(_cfg.servoPins[i], duty);
#else
  ledcWrite(INVENTIQ_SERVO_LEDC_CHANNELS[i], duty);
#endif
}

void InventIQ::detachServo(ServoChannel servo) {
  const uint8_t i = indexOf(servo);
  if (i >= 2 || !_servoAttached[i]) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(_cfg.servoPins[i]);
#else
  ledcDetachPin(_cfg.servoPins[i]);
#endif
  _servoAttached[i] = false;
}

bool InventIQ::isServoAttached(ServoChannel servo) {
  const uint8_t i = indexOf(servo);
  return i < 2 && _servoAttached[i];
}

// -----------------------------------------------------------------------------
// Passive buzzer
// -----------------------------------------------------------------------------
void InventIQ::playTone(uint16_t frequencyHz, uint32_t durationMs) {
  if (frequencyHz == 0) {
    stopTone();
    return;
  }
  if (durationMs == 0) tone(_cfg.buzzerPin, frequencyHz);
  else tone(_cfg.buzzerPin, frequencyHz, durationMs);
}

void InventIQ::stopTone() { noTone(_cfg.buzzerPin); }

// -----------------------------------------------------------------------------
// Battery measurement
// -----------------------------------------------------------------------------
bool InventIQ::isBatteryMonitoringAvailable() const {
  return isADC1OrADC2PinOnESP32S3(_cfg.batterySensePin) &&
         _cfg.batteryDividerHighOhms > 0.0f &&
         _cfg.batteryDividerLowOhms > 0.0f;
}

float InventIQ::readBatteryVoltage() {
  if (!isBatteryMonitoringAvailable()) return NAN;

  const float pinVoltage = analogReadMilliVolts(_cfg.batterySensePin) / 1000.0f;
  const float scale = (_cfg.batteryDividerHighOhms + _cfg.batteryDividerLowOhms) /
                      _cfg.batteryDividerLowOhms;
  return pinVoltage * scale;
}

// -----------------------------------------------------------------------------
// Expansion pins (shared nets)
// -----------------------------------------------------------------------------
uint16_t InventIQ::readExpansionAnalog(ExpansionAnalog pin) {
  const uint8_t i = indexOf(pin);
  if (i >= 3 || !isADC1OrADC2PinOnESP32S3(_cfg.expansionAnalogPins[i])) return 0;
  return static_cast<uint16_t>(analogRead(_cfg.expansionAnalogPins[i]));
}

uint32_t InventIQ::readExpansionAnalogMillivolts(ExpansionAnalog pin) {
  const uint8_t i = indexOf(pin);
  if (i >= 3 || !isADC1OrADC2PinOnESP32S3(_cfg.expansionAnalogPins[i])) return 0;
  return static_cast<uint32_t>(analogReadMilliVolts(_cfg.expansionAnalogPins[i]));
}

void InventIQ::setExpansionDigitalMode(ExpansionDigital pin, uint8_t mode) {
  const uint8_t i = indexOf(pin);
  if (i >= 3) return;
  pinMode(_cfg.expansionDigitalPins[i], mode);
}

void InventIQ::writeExpansionDigital(ExpansionDigital pin, bool high) {
  const uint8_t i = indexOf(pin);
  if (i >= 3) return;
  digitalWrite(_cfg.expansionDigitalPins[i], high ? HIGH : LOW);
}

bool InventIQ::readExpansionDigital(ExpansionDigital pin) {
  const uint8_t i = indexOf(pin);
  if (i >= 3) return false;
  return digitalRead(_cfg.expansionDigitalPins[i]) == HIGH;
}

// -----------------------------------------------------------------------------
// I2C helpers and GY-87 drivers
// -----------------------------------------------------------------------------
bool InventIQ::probeI2C(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool InventIQ::writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool InventIQ::readRegisters(uint8_t address, uint8_t reg, uint8_t *data, size_t length) {
  if (length == 0 || length > 32) return false;

  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  const uint8_t received = Wire.requestFrom(address, static_cast<uint8_t>(length));
  if (received != length) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (size_t i = 0; i < length; ++i) {
    if (!Wire.available()) return false;
    data[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool InventIQ::readSigned16(uint8_t address, uint8_t reg, int16_t &value) {
  uint8_t b[2];
  if (!readRegisters(address, reg, b, 2)) return false;
  value = static_cast<int16_t>((static_cast<uint16_t>(b[0]) << 8) | b[1]);
  return true;
}

bool InventIQ::beginIMU() {
  _imuStatus = IMUStatus();
  _magKind = 0;

  if (probeI2C(0x68)) _mpuAddress = 0x68;
  else if (probeI2C(0x69)) _mpuAddress = 0x69;

  if (probeI2C(_mpuAddress)) {
    // Wake MPU6050 and set ±2 g / ±250 degrees-per-second ranges.
    const bool wake = writeRegister(_mpuAddress, 0x6B, 0x00);
    writeRegister(_mpuAddress, 0x1B, 0x00);
    writeRegister(_mpuAddress, 0x1C, 0x00);
    writeRegister(_mpuAddress, 0x1A, 0x03); // modest digital low-pass filtering
    delay(10);
    _imuStatus.mpu6050 = wake;
  }

  if (probeI2C(0x1E)) {
    // HMC5883L: 8-sample average, 15 Hz, ±1.3 gauss, continuous mode.
    const bool a = writeRegister(0x1E, 0x00, 0x70);
    const bool b = writeRegister(0x1E, 0x01, 0x20);
    const bool c = writeRegister(0x1E, 0x02, 0x00);
    _imuStatus.hmc5883l = a && b && c;
    if (_imuStatus.hmc5883l) _magKind = 1;
  } else if (probeI2C(0x0D)) {
    // QMC5883L-compatible clone.
    writeRegister(0x0D, 0x0B, 0x01); // soft reset
    delay(5);
    const bool config = writeRegister(0x0D, 0x09, 0x1D);
    _imuStatus.qmc5883l = config;
    if (_imuStatus.qmc5883l) _magKind = 2;
  }

  _imuStatus.bmp180 = beginBMP180();
  return _imuStatus.mpu6050 || _imuStatus.hmc5883l ||
         _imuStatus.qmc5883l || _imuStatus.bmp180;
}

InventIQ::IMUStatus InventIQ::getIMUStatus() const { return _imuStatus; }

bool InventIQ::readMPU6050(IMUData &data) {
  if (!_imuStatus.mpu6050) return false;

  uint8_t b[14];
  if (!readRegisters(_mpuAddress, 0x3B, b, sizeof(b))) return false;

  auto signedAt = [&b](uint8_t i) -> int16_t {
    return static_cast<int16_t>((static_cast<uint16_t>(b[i]) << 8) | b[i + 1]);
  };

  const int16_t ax = signedAt(0);
  const int16_t ay = signedAt(2);
  const int16_t az = signedAt(4);
  const int16_t temp = signedAt(6);
  const int16_t gx = signedAt(8);
  const int16_t gy = signedAt(10);
  const int16_t gz = signedAt(12);

  data.accelX_g = ax / 16384.0f;
  data.accelY_g = ay / 16384.0f;
  data.accelZ_g = az / 16384.0f;
  data.gyroX_dps = gx / 131.0f;
  data.gyroY_dps = gy / 131.0f;
  data.gyroZ_dps = gz / 131.0f;
  data.mpuTemperatureC = (temp / 340.0f) + 36.53f;
  data.accelGyroValid = true;
  return true;
}

bool InventIQ::readMagnetometer(IMUData &data) {
  uint8_t b[6];

  if (_magKind == 1 && _imuStatus.hmc5883l) {
    if (!readRegisters(0x1E, 0x03, b, 6)) return false;

    // HMC5883L register order is X, Z, Y; samples are big-endian.
    const int16_t x = static_cast<int16_t>((b[0] << 8) | b[1]);
    const int16_t z = static_cast<int16_t>((b[2] << 8) | b[3]);
    const int16_t y = static_cast<int16_t>((b[4] << 8) | b[5]);

    constexpr float UT_PER_COUNT = 100.0f / 1090.0f; // ±1.3 gauss setting
    data.magX_uT = x * UT_PER_COUNT;
    data.magY_uT = y * UT_PER_COUNT;
    data.magZ_uT = z * UT_PER_COUNT;
    data.magnetometerValid = true;
    return true;
  }

  if (_magKind == 2 && _imuStatus.qmc5883l) {
    if (!readRegisters(0x0D, 0x00, b, 6)) return false;

    const int16_t x = static_cast<int16_t>((b[1] << 8) | b[0]);
    const int16_t y = static_cast<int16_t>((b[3] << 8) | b[2]);
    const int16_t z = static_cast<int16_t>((b[5] << 8) | b[4]);

    // Approximate scale for QMC5883L configured for ±8 gauss.
    constexpr float UT_PER_COUNT = 1.0f / 30.0f;
    data.magX_uT = x * UT_PER_COUNT;
    data.magY_uT = y * UT_PER_COUNT;
    data.magZ_uT = z * UT_PER_COUNT;
    data.magnetometerValid = true;
    return true;
  }

  return false;
}

bool InventIQ::beginBMP180() {
  uint8_t id = 0;
  if (!readRegisters(0x77, 0xD0, &id, 1) || id != 0x55) return false;

  uint8_t b[22];
  if (!readRegisters(0x77, 0xAA, b, sizeof(b))) return false;

  auto signedAt = [&b](uint8_t i) -> int16_t {
    return static_cast<int16_t>((static_cast<uint16_t>(b[i]) << 8) | b[i + 1]);
  };
  auto unsignedAt = [&b](uint8_t i) -> uint16_t {
    return static_cast<uint16_t>((static_cast<uint16_t>(b[i]) << 8) | b[i + 1]);
  };

  _bmpCal.ac1 = signedAt(0);
  _bmpCal.ac2 = signedAt(2);
  _bmpCal.ac3 = signedAt(4);
  _bmpCal.ac4 = unsignedAt(6);
  _bmpCal.ac5 = unsignedAt(8);
  _bmpCal.ac6 = unsignedAt(10);
  _bmpCal.b1  = signedAt(12);
  _bmpCal.b2  = signedAt(14);
  _bmpCal.mb  = signedAt(16);
  _bmpCal.mc  = signedAt(18);
  _bmpCal.md  = signedAt(20);
  return true;
}

bool InventIQ::readBMP180(IMUData &data) {
  if (!_imuStatus.bmp180) return false;

  // Uncompensated temperature.
  if (!writeRegister(0x77, 0xF4, 0x2E)) return false;
  delay(5);
  uint8_t tempBytes[2];
  if (!readRegisters(0x77, 0xF6, tempBytes, 2)) return false;
  const int32_t ut = (static_cast<uint16_t>(tempBytes[0]) << 8) | tempBytes[1];

  const int32_t x1t = ((ut - static_cast<int32_t>(_bmpCal.ac6)) *
                       static_cast<int32_t>(_bmpCal.ac5)) >> 15;
  const int32_t denominator = x1t + _bmpCal.md;
  if (denominator == 0) return false;
  const int32_t x2t = (static_cast<int32_t>(_bmpCal.mc) << 11) / denominator;
  const int32_t b5 = x1t + x2t;
  data.barometerTemperatureC = ((b5 + 8) >> 4) / 10.0f;

  // Pressure, oversampling setting OSS=0.
  if (!writeRegister(0x77, 0xF4, 0x34)) return false;
  delay(5);
  uint8_t pBytes[3];
  if (!readRegisters(0x77, 0xF6, pBytes, 3)) return false;
  const int32_t up = ((static_cast<int32_t>(pBytes[0]) << 16) |
                      (static_cast<int32_t>(pBytes[1]) << 8) |
                      pBytes[2]) >> 8;

  const int32_t b6 = b5 - 4000;
  int32_t x1 = (static_cast<int32_t>(_bmpCal.b2) * ((b6 * b6) >> 12)) >> 11;
  int32_t x2 = (static_cast<int32_t>(_bmpCal.ac2) * b6) >> 11;
  int32_t x3 = x1 + x2;
  const int32_t b3 = (((static_cast<int32_t>(_bmpCal.ac1) * 4 + x3) + 2) >> 2);

  x1 = (static_cast<int32_t>(_bmpCal.ac3) * b6) >> 13;
  x2 = (static_cast<int32_t>(_bmpCal.b1) * ((b6 * b6) >> 12)) >> 16;
  x3 = (x1 + x2 + 2) >> 2;
  const uint32_t b4 = (static_cast<uint32_t>(_bmpCal.ac4) *
                       static_cast<uint32_t>(x3 + 32768)) >> 15;
  if (b4 == 0 || up < b3) return false;

  const uint32_t b7 = static_cast<uint32_t>(up - b3) * 50000UL;
  int32_t pressure;
  if (b7 < 0x80000000UL) pressure = static_cast<int32_t>((b7 * 2UL) / b4);
  else pressure = static_cast<int32_t>((b7 / b4) * 2UL);

  x1 = (pressure >> 8) * (pressure >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357L * pressure) >> 16;
  pressure += (x1 + x2 + 3791) >> 4;

  data.pressurePa = static_cast<float>(pressure);
  if (data.pressurePa > 0.0f) {
    data.altitudeM = 44330.0f * (1.0f - powf(data.pressurePa / 101325.0f, 0.19029495f));
  }
  data.barometerValid = true;
  return true;
}

bool InventIQ::readIMU(IMUData &data) {
  data = IMUData();
  const bool a = readMPU6050(data);
  const bool m = readMagnetometer(data);
  const bool b = readBMP180(data);
  return a || m || b;
}
