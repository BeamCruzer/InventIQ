# InventIQ Arduino Library

**Version 1.0.0**

A beginner-friendly hardware abstraction library for the custom InventIQ board built around the **ESP32-S3-WROOM-1-N16R2**. It gives projects readable functions for board devices, so classroom activities can focus on the concept rather than repeatedly writing low-level pin configuration.

This package intentionally does **not** include the serial-menu I/O test sketch yet; that will be built as the next step on top of this API.

## Installation

1. Install the **FastLED** library using Arduino IDE → Library Manager. Servo outputs use the Arduino-ESP32 LEDC PWM API; ESP32Servo is not required.
2. In Arduino IDE, choose **Sketch → Include Library → Add .ZIP Library…** and select `InventIQ_Library.zip`.
3. Select **ESP32S3 Dev Module** as the board.
4. For native USB serial logging, select **USB CDC On Boot = Enabled**. That is a board-package setting, not a library requirement.

## First use

```cpp
#include <InventIQ.h>

InventIQ board;

void setup() {
  Serial.begin(115200);
  board.begin();        // IR emitters OFF, onboard LEDs OFF, motors stopped, ARGB matrix black
  board.setLED(InventIQ::LED::LED1, true);
}

void loop() {
  board.update();       // Call regularly to service non-blocking ARGB animations
}
```

## API overview

### Onboard LEDs and buttons

```cpp
board.setLED(InventIQ::LED::LED1, true);
board.setLED(InventIQ::LED::LED2, false);

if (board.readButton(InventIQ::Button::BUT1)) {
  // Button is pressed (debounced; buttons connect to GND when pressed)
}
```

### Motors

The defaults match the DRV8833-style four input signals on the schematic. Speed is 0–255.

```cpp
board.setMotor(InventIQ::Motor::A, InventIQ::MotorDirection::Forward, 180);
board.setMotor(InventIQ::Motor::B, InventIQ::MotorDirection::Reverse, 180);
board.stopMotor(InventIQ::Motor::A);       // Coast
board.stopMotor(InventIQ::Motor::B, true); // Brake
board.stopAllMotors();
```

`Forward` means IN1 active and IN2 low. Since the two motors may be mounted in mirrored directions, use `InventIQConfig::invertMotorA` / `invertMotorB` if the chassis' physical forward direction is reversed.

### Servo headers

Servo 1 is GPIO13 and Servo 2 is GPIO21.

```cpp
board.attachServo(InventIQ::ServoChannel::Servo1);
board.writeServoAngle(InventIQ::ServoChannel::Servo1, 90);
board.writeServoMicroseconds(InventIQ::ServoChannel::Servo2, 1500);
board.detachServo(InventIQ::ServoChannel::Servo1);
```

The servo supply must be able to handle the servos' current; do not assume an ESP32 GPIO can power a servo directly.

### IR sensor power and readings

The IR emitter power switch is **off by default**. Set it high to enable the emitters. `readIR()` returns a nominal 12-bit ADC value (0–4095); `readIRMillivolts()` returns the calibrated ADC millivolts.

```cpp
board.setIRPower(true); // Waits briefly for the sensor circuit to settle
uint16_t left = board.readIR(InventIQ::IR::IR1);
uint16_t right = board.readIR(InventIQ::IR::IR5);
board.setIRPower(false);
```

IR channels follow the schematic labels: IR1=GPIO8, IR2=GPIO6, IR3=GPIO5, IR4=GPIO7, IR5=GPIO4.

### Capacitive touch

Call calibration once with all pads untouched. `readTouchRaw()` is also available for diagnostics.

```cpp
bool calibrated = board.calibrateTouchPads();
if (calibrated && board.isTouched(InventIQ::TouchPad::Pad1)) {
  // Pad 1 is touched
}
```

Thresholds can be adjusted after looking at the raw values:

```cpp
board.setTouchThresholds(0.05f, 40, 3.0f, 0.55f);
```

The arguments are touch delta as a fraction of baseline, minimum delta, noise multiplier, and release-threshold ratio. Touch detection assumes the ESP32-S3 reading increases when touched; always verify this using `readTouchRaw()` on the actual board.

### 5×5 ARGB matrix

The matrix uses WS2812B-compatible LEDs, GPIO41, 25 pixels, and GRB color order. `setPixel()` edits the framebuffer; call `showMatrix()` to transmit the frame. Coordinates are `(row, column)`, rows 0–4 from top to bottom and columns 0–4 from left to right.

```cpp
board.clearMatrix();
board.setMatrixBrightness(10);
board.setPixel(0, 4, CRGB::Red);  // top-right in the conventional row-serpentine mapping
board.showMatrix();

board.startRainbow(20, 7); // frame interval in ms, hue step
// Call board.update() regularly in loop().
board.stopRainbow(true);    // Stop and clear to black
```

`setPixelByIndex(0..24, color)` is available when working directly with the serial LED index. The library's conventional row-serpentine map starts at top-right. **A standard row-wise serpentine with five rows ends at bottom-left, not bottom-right.** The provided description “start top-right and end bottom-right” conflicts with a standard 5×5 row-serpentine path; confirm the actual physical LED chain order and adjust `matrixIndex()` if the PCB uses a different wiring route.

The FastLED data pin is a compile-time template argument. The default is GPIO41 for this PCB. For another PCB revision, change `INVENTIQ_ARGB_PIN` in `src/InventIQ.h` (or set it as a compiler build flag) and rebuild the library.

### Passive buzzer

```cpp
board.playTone(523);       // Continuous 523 Hz tone
board.playTone(659, 250);  // 659 Hz for 250 ms
board.stopTone();
```

### Expansion I/O

```cpp
uint16_t analogValue = board.readExpansionAnalog(InventIQ::ExpansionAnalog::A0);
uint32_t millivolts = board.readExpansionAnalogMillivolts(InventIQ::ExpansionAnalog::A0);

board.setExpansionDigitalMode(InventIQ::ExpansionDigital::D0, OUTPUT);
board.writeExpansionDigital(InventIQ::ExpansionDigital::D0, HIGH);
```

Default expansion mapping (as supplied by the board designer):

- Analog A0/A1/A2: GPIO3 / GPIO9 / GPIO4
- Digital D0/D1/D2: GPIO12 / GPIO11 / GPIO10

These six signals are **multiplexed/shared with onboard functions**. In particular:

- D0/GPIO12, D1/GPIO11, and D2/GPIO10 also appear in the six-pad touch mapping.
- A0/GPIO3 and A1/GPIO9 also appear in the six-pad touch mapping.
- A2/GPIO4 is also IR5.
- GPIO6 is both IR2 and Touch Pad 4.

Treat each shared GPIO as one physical signal. Do not use its onboard and expansion functions simultaneously. For example, don't use D2 as a digital output while trying to read Touch Pad 1 on GPIO10.

Connector pins H4/H5 from the supplied schematic:

- H4: RX, TX, I2C_SCL, I2C_SDA, IR5, T6
- H5: T3, T2, T1, T5, 3V3, GND

UART0 signals are TX=GPIO43 and RX=GPIO44. I2C is **SDA=GPIO47 and SCL=GPIO48**.

### GY-87 sensor board

The built-in I2C driver supports the typical GY-87 combination: MPU6050 accelerometer/gyroscope, HMC5883L or QMC5883L magnetometer, and BMP180 barometer. Because clone modules vary, detected sensors are reported individually.

```cpp
board.begin();
board.beginIMU();
InventIQ::IMUStatus status = board.getIMUStatus();
InventIQ::IMUData sample;
if (board.readIMU(sample)) {
  if (sample.accelGyroValid) {
    // sample.accelX_g, sample.gyroX_dps, sample.mpuTemperatureC
  }
  if (sample.magnetometerValid) {
    // sample.magX_uT, sample.magY_uT, sample.magZ_uT
  }
  if (sample.barometerValid) {
    // sample.pressurePa, sample.barometerTemperatureC, sample.altitudeM
  }
}
```

The magnetometer scale factors are approximate; calibrate the installed sensor before using magnetic field data for heading. Altitude assumes standard sea-level pressure (101325 Pa); use local sea-level pressure for better absolute altitude accuracy.

### Battery voltage monitoring

The battery sense divider output is connected to **GPIO14**, which is ADC-capable on the ESP32-S3. The default divider values in `InventIQConfig` are 100 kΩ high-side and 100 kΩ low-side; verify these values against your actual battery divider before using the calculated voltage.

```cpp
if (board.isBatteryMonitoringAvailable()) {
  float batteryV = board.readBatteryVoltage();
  Serial.printf("Battery: %.2f V\n", batteryV);
}
```

The measured ADC pin voltage is scaled by `(R_high + R_low) / R_low`. If your board uses different divider resistances, set them in the configuration:

```cpp
InventIQConfig cfg;
cfg.batterySensePin = 14;
cfg.batteryDividerHighOhms = 100000.0f; // Set to the actual resistor value
cfg.batteryDividerLowOhms = 100000.0f;  // Set to the actual resistor value
InventIQ board(cfg);
```

## Default board pin map

| Function | Default GPIO / mapping |
|---|---|
| LED1 / LED2 | GPIO1 / GPIO2 |
| BUT1 / BUT2 | GPIO40 / GPIO39 (active low) |
| Passive buzzer | GPIO38 |
| IR power switch | GPIO42 (active high; off by default) |
| ARGB matrix | GPIO41, 25 WS2812B-compatible LEDs |
| Motor A MA1 / MA2 | GPIO16 / GPIO15 |
| Motor B MB1 / MB2 | GPIO18 / GPIO17 |
| Servo 1 / Servo 2 | **GPIO13 / GPIO21** |
| IR1 / IR2 / IR3 / IR4 / IR5 | GPIO8 / GPIO6 / GPIO5 / GPIO7 / GPIO4 |
| Touch Pad1..Pad6 | GPIO10 / GPIO11 / GPIO12 / GPIO6 / GPIO3 / GPIO9 |
| Expansion analog A0 / A1 / A2 | **GPIO3 / GPIO9 / GPIO4** |
| Expansion digital D0 / D1 / D2 | **GPIO12 / GPIO11 / GPIO10** |
| Battery sense | **GPIO14** |
| I2C SDA / SCL | **GPIO47 / GPIO48** |
| UART0 TX / RX | GPIO43 / GPIO44 |

## Shared-pin notes

The expansion pins intentionally reuse GPIOs that are also connected to onboard components. This library exposes both sets of APIs for convenience, but they are **not electrically independent**:

- Expansion D0=GPIO12, D1=GPIO11 and D2=GPIO10 overlap with touch-pad GPIOs.
- Expansion A0=GPIO3 and A1=GPIO9 overlap with touch-pad GPIOs.
- Expansion A2=GPIO4 overlaps with IR5.
- Touch Pad 4=GPIO6 overlaps with IR2.

Use only one function on a shared GPIO at a time. The IR emitter switch GPIO42 should be LOW while using touch pads, because the IR circuit is multiplexed with onboard signals.

The ARGB matrix is addressed with `(row, column)`, row 0 at the top. `matrixIndex()` implements a row-wise serpentine mapping with the first LED at the top-right. The physical last pixel position depends on the exact PCB routing; use `setPixelByIndex()` if you need to address the raw WS2812 chain without coordinate mapping.

## Dependencies and compatibility

- Arduino-ESP32 core for ESP32-S3
- FastLED

The library was written for the Arduino framework. The package includes its own basic GY-87 register-level implementation to avoid requiring separate MPU6050, magnetometer, and BMP180 libraries.

## Compile compatibility note

Servo signals are generated with the Arduino-ESP32 LEDC PWM API, not ESP32Servo/MCPWM. This avoids the legacy/new MCPWM driver conflict seen on some newer cores. Core 3.x/4.x use ledcAttach()/ledcWrite(); core 2.x uses LEDC channels 6 and 7. Wi-Fi and BLE diagnostics are provided by the separate InventIQ Serial I/O Tester sketch and use the ESP32 Arduino core built-in networking libraries.
