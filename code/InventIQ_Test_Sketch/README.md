# InventIQ Serial I/O Test Sketch

This sketch uses the InventIQ Arduino library to test one subsystem at a time from Arduino IDE Serial Monitor.

## Setup

1. Install the InventIQ library ZIP in Arduino IDE.
2. Install **FastLED** from Library Manager. The InventIQ library drives the servos using Arduino-ESP32 LEDC PWM.
3. Select **ESP32S3 Dev Module**.
4. For native USB serial, set **USB CDC On Boot = Enabled** and select the COM port for the InventIQ board (not an external USB-to-UART adapter's port).
5. Upload this sketch and open Serial Monitor at **115200 baud**, with a newline line ending. Type `help`.

## Commands

- `help`, `status`, `safe`, `monitor off`
- `led 1 on`, `led 2 off`, `led all on`
- `button read`, `buttons monitor`
- `motor A forward 180`, `motor B reverse 150`, `motor all stop`, `motor A brake`
- `servo 1 90`, `servo 2 0`, `servo 1 us 1500`, `servo 2 detach`
- `ir on`, `ir off`, `ir read`, `ir monitor`
- `touch calibrate`, `touch read`, `touch raw`, `touch monitor`, `touch off`
- `matrix off`, `matrix rainbow`, `matrix color 255 0 0`, `matrix pixel 0 255 0 0`, `matrix brightness 10`
- `buzzer tone 523`, `buzzer tone 659 250`, `buzzer stop`
- `battery`, `battery monitor`
- `imu scan`, `imu monitor`, `imu off`
- `exp analog A0`, `exp analog monitor`
- `exp mode D0 input`, `exp mode D1 pullup`, `exp mode D2 output`
- `exp read D0`, `exp write D2 high`, `exp monitor digital`, `exp off`

Continuous monitoring prints every 1000 ms. Use `monitor off` to stop it.

## Safety / shared pins

- Startup state: motors coast, buzzer off, onboard LEDs off, IR emitters off, ARGB matrix black.
- `safe` applies those states again and stops continuous monitoring.
- Motors can move unexpectedly. Lift the chassis wheels off the ground before testing and use a motor supply able to handle startup current.
- Servos require a suitable supply; do not power a servo directly from an ESP32 GPIO.
- The IR emitters are controlled as one group via GPIO42; the sketch cannot switch each emitter independently.
- Expansion pins are multiplexed/shared: D0=GPIO12, D1=GPIO11, D2=GPIO10 share GPIOs with touch pads; A0=GPIO3 and A1=GPIO9 share GPIOs with touch; A2=GPIO4 shares the IR5 signal; IR2 GPIO6 shares Touch Pad 4. Do not use shared functions simultaneously. Expansion commands disable IR emitter power and stop touch-monitor modes before taking over shared GPIOs.
- `touch calibrate` must be run with all touch pads untouched. `touch raw` works without calibration and is useful for diagnosing touch sensitivity.
- Battery voltage assumes the library's default 100 kΩ / 100 kΩ voltage divider. Confirm the actual board resistor values before trusting the displayed voltage.
- `matrix pixel N ...` uses raw data-chain index N (0..24), not row/column coordinates, to avoid assuming a physical serpentine orientation.
- IMU support depends on the exact GY-87 clone fitted; `imu scan` reports the supported MPU6050, HMC5883L/QMC5883L and BMP180 devices detected by the library.

This sketch passed a C++ syntax check against lightweight compatibility stubs. It has not been compiled with your exact Arduino-ESP32 package or verified on physical hardware.

## Wi-Fi and BLE tests

- `wifi scan` lists nearby 2.4 GHz Wi-Fi access points and RSSI.
- `wifi connect "SSID" "PASSWORD"` starts a non-blocking station connection. Use quotes for spaces and preserve the exact case of SSID/password. For an open network, omit the password. `wifi status` reports connection state, IP, gateway, MAC, and RSSI.
- `wifi disconnect` disconnects from the AP; `wifi off` turns the radio off.
- `ble start ["DEVICE NAME"]` starts a connectable BLE GATT service and read/write characteristic. Use a BLE scanner app such as nRF Connect to find/connect and read or write the test characteristic.
- `ble scan [seconds]` scans for BLE advertisers for 2–15 seconds. The first BLE command initializes the BLE stack; if `ble scan` is first, the device name defaults to `InventIQ-Test` for this boot. Reboot to choose a different name.
- `ble stop` stops advertising, and `ble status` reports state. ESP32-S3 provides BLE; it does not support Bluetooth Classic/SPP.
- Arduino-ESP32 core 3.x uses the classic `BLEDevice.h` API; core 4.x uses the refactored `BLE.h` API. The sketch has conditional code for both API families.

Wi-Fi scanning and BLE scanning temporarily block command handling while the scan runs. Wi-Fi credentials are case-sensitive; enter them exactly.
