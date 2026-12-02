#include <Arduino.h>
#include <InventIQ.h>
#include <WiFi.h>
#include <esp_arduino_version.h>

// Arduino-ESP32 4.x refactored the BLE API. Use the API matching the installed core.
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  #include <BLE.h>
  #include <BLEScan.h>
  #include <BLEAdvertisedDevice.h>
#else
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLEService.h>
  #include <BLECharacteristic.h>
  #include <BLEAdvertising.h>
  #include <BLEScan.h>
  #include <BLEAdvertisedDevice.h>
#endif

#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// InventIQ board library must be installed in Arduino IDE.
// For native USB serial, use ESP32S3 Dev Module and USB CDC On Boot = Enabled.

InventIQ board;

static constexpr uint32_t SERIAL_BAUD = 115200;
static constexpr uint32_t MONITOR_INTERVAL_MS = 1000;
static constexpr size_t COMMAND_BUFFER_SIZE = 128;

char commandBuffer[COMMAND_BUFFER_SIZE];
size_t commandLength = 0;

enum MonitorMode : uint8_t {
  MONITOR_NONE,
  MONITOR_BUTTONS,
  MONITOR_BATTERY,
  MONITOR_IR,
  MONITOR_TOUCH_RAW,
  MONITOR_TOUCH_DETECT,
  MONITOR_EXP_ANALOG,
  MONITOR_EXP_DIGITAL,
  MONITOR_IMU
};

MonitorMode monitorMode = MONITOR_NONE;
uint32_t lastMonitorMs = 0;
bool touchCalibrated = false;
bool imuScanned = false;
bool imuFound = false;
bool expansionModeSet[3] = {false, false, false};
uint8_t expansionModes[3] = {INPUT, INPUT, INPUT};
bool buttonStateCache[2] = {false, false};

// Networking diagnostics. ESP32-S3 supports Wi-Fi and Bluetooth Low Energy (BLE),
// but does not support Bluetooth Classic/SPP.
bool bleInitialized = false;
bool bleAdvertising = false;
void stopBLEAdvertising();
char bleDeviceName[32] = "InventIQ-Test";
static constexpr char BLE_SERVICE_UUID[] = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr char BLE_CHARACTERISTIC_UUID[] = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
#if ESP_ARDUINO_VERSION_MAJOR >= 4
BLEServer bleServer;
BLEService bleService;
BLECharacteristic bleCharacteristic;
#else
BLEServer *bleServer = nullptr;
BLEService *bleService = nullptr;
BLECharacteristic *bleCharacteristic = nullptr;
#endif

// ---------- Common helpers ----------
void printHelp() {
  Serial.println();
  Serial.println(F("========== InventIQ I/O TESTER =========="));
  Serial.println(F("General:"));
  Serial.println(F("  help                         Show this menu"));
  Serial.println(F("  status                       Show board/test status"));
  Serial.println(F("  monitor off                  Stop continuous monitoring"));
  Serial.println(F("  safe                         Stop motors/tone, LEDs off, IR off, ARGB black"));
  Serial.println();
  Serial.println(F("Onboard LEDs and buttons:"));
  Serial.println(F("  led 1 on|off                 Control LED1"));
  Serial.println(F("  led 2 on|off                 Control LED2"));
  Serial.println(F("  led all on|off               Control both onboard LEDs"));
  Serial.println(F("  button read                  Read both debounced buttons once"));
  Serial.println(F("  buttons monitor              Continuously display both buttons"));
  Serial.println();
  Serial.println(F("Motors (speed 0..255):"));
  Serial.println(F("  motor A forward [speed]      Motor A forward"));
  Serial.println(F("  motor A reverse [speed]      Motor A reverse"));
  Serial.println(F("  motor B forward [speed]      Motor B forward"));
  Serial.println(F("  motor B reverse [speed]      Motor B reverse"));
  Serial.println(F("  motor all forward|reverse [speed]"));
  Serial.println(F("  motor A|B|all coast|stop|brake"));
  Serial.println();
  Serial.println(F("Servos:"));
  Serial.println(F("  servo 1 <angle 0..180>       Set Servo 1 angle"));
  Serial.println(F("  servo 2 <angle 0..180>       Set Servo 2 angle"));
  Serial.println(F("  servo 1 us <pulse_us>        Set Servo 1 pulse width"));
  Serial.println(F("  servo 2 us <pulse_us>        Set Servo 2 pulse width"));
  Serial.println(F("  servo 1|2 detach             Detach a servo"));
  Serial.println();
  Serial.println(F("IR sensors (IR emitters share one power switch):"));
  Serial.println(F("  ir on                         Enable all IR emitters"));
  Serial.println(F("  ir off                        Disable all IR emitters"));
  Serial.println(F("  ir read                       Read all five IR sensors once"));
  Serial.println(F("  ir monitor                    Stream all five IR sensor values"));
  Serial.println();
  Serial.println(F("Touch pads:"));
  Serial.println(F("  touch calibrate               Calibrate with pads untouched"));
  Serial.println(F("  touch read                    Read six raw values once"));
  Serial.println(F("  touch raw                     Stream six raw values"));
  Serial.println(F("  touch monitor                 Stream detected pressed/released states"));
  Serial.println(F("  touch off                     Stop touch monitor"));
  Serial.println();
  Serial.println(F("ARGB matrix (pixel index 0..24 is raw LED-chain order):"));
  Serial.println(F("  matrix off                    Clear matrix to black"));
  Serial.println(F("  matrix rainbow [ms] [hueStep] Start rainbow (defaults 20, 7)"));
  Serial.println(F("  matrix color R G B            Fill all 25 pixels"));
  Serial.println(F("  matrix pixel N R G B          Set raw pixel N (0..24)"));
  Serial.println(F("  matrix brightness N           Set brightness 0..255"));
  Serial.println();
  Serial.println(F("Buzzer:"));
  Serial.println(F("  buzzer tone <Hz> [duration_ms] Play tone; omit duration for continuous"));
  Serial.println(F("  buzzer stop                   Stop buzzer"));
  Serial.println();
  Serial.println(F("Battery and IMU:"));
  Serial.println(F("  battery                       Read battery voltage once"));
  Serial.println(F("  battery monitor               Stream battery voltage"));
  Serial.println(F("  imu scan                      Detect GY-87 sensor components"));
  Serial.println(F("  imu monitor                   Stream available IMU values"));
  Serial.println(F("  imu off                       Stop IMU monitor"));
  Serial.println();
  Serial.println(F("Expansion connector (shared GPIOs):"));
  Serial.println(F("  exp analog A0|A1|A2           Read one analog input"));
  Serial.println(F("  exp analog monitor             Stream A0, A1, A2"));
  Serial.println(F("  exp mode D0|D1|D2 input|pullup|output"));
  Serial.println(F("  exp read D0|D1|D2             Read digital input"));
  Serial.println(F("  exp write D0|D1|D2 high|low   Configure output and write"));
  Serial.println(F("  exp monitor digital            Stream D0, D1, D2"));
  Serial.println(F("  exp off                        Stop expansion monitor"));
  Serial.println();
  Serial.println(F("Wi-Fi testing (2.4 GHz):"));
  Serial.println(F("  wifi scan                     Scan nearby access points"));
  Serial.println(F("  wifi connect \"SSID\" [\"PASSWORD\"]  Connect; quote spaces/case-sensitive text"));
  Serial.println(F("  wifi status                   Show connection/IP/RSSI"));
  Serial.println(F("  wifi disconnect               Disconnect from access point"));
  Serial.println(F("  wifi off                      Turn Wi-Fi radio off"));
  Serial.println();
  Serial.println(F("Bluetooth Low Energy (BLE; not Bluetooth Classic):"));
  Serial.println(F("  ble start [\"DEVICE NAME\"]   Start connectable BLE test service"));
  Serial.println(F("  ble stop                      Stop BLE advertising"));
  Serial.println(F("  ble scan [seconds]            Scan nearby BLE advertisers (2..15 s)"));
  Serial.println(F("  ble status                    Show BLE stack/advertising state"));
  Serial.println(F("  BLE GATT service: 6e400001-b5a3-f393-e0a9-e50e24dcca9e"));
  Serial.println(F("  BLE read/write characteristic: 6e400002-b5a3-f393-e0a9-e50e24dcca9e"));
  Serial.println();
  Serial.println(F("IMPORTANT: shared pins must only be used for one function at a time."));
  Serial.println(F("Touch/expansion share GPIO10, 11, 12, 3, 9; IR5 shares GPIO4 with A2."));
  Serial.println(F("GPIO6 is both IR2 and Touch Pad 4. IR emitters are enabled together."));
  Serial.println(F("========================================="));
}

void startMonitor(MonitorMode mode, const char *message) {
  monitorMode = mode;
  lastMonitorMs = millis() - MONITOR_INTERVAL_MS; // print immediately
  Serial.print(F("Monitoring: "));
  Serial.println(message);
  Serial.println(F("Type 'monitor off' to stop."));
}

void stopMonitor() {
  monitorMode = MONITOR_NONE;
  Serial.println(F("Continuous monitoring stopped."));
}

bool parseLongInRange(const char *text, long minValue, long maxValue, long &value) {
  if (!text || !*text) return false;
  char *end = nullptr;
  long parsed = strtol(text, &end, 10);
  if (end == text || *end != '\0' || parsed < minValue || parsed > maxValue) return false;
  value = parsed;
  return true;
}

bool parseMotorName(const char *text, InventIQ::Motor &motor) {
  if (strcmp(text, "a") == 0 || strcmp(text, "1") == 0) {
    motor = InventIQ::Motor::A;
    return true;
  }
  if (strcmp(text, "b") == 0 || strcmp(text, "2") == 0) {
    motor = InventIQ::Motor::B;
    return true;
  }
  return false;
}

bool parseDirection(const char *text, InventIQ::MotorDirection &direction) {
  if (strcmp(text, "forward") == 0 || strcmp(text, "fwd") == 0) {
    direction = InventIQ::MotorDirection::Forward;
    return true;
  }
  if (strcmp(text, "reverse") == 0 || strcmp(text, "rev") == 0) {
    direction = InventIQ::MotorDirection::Reverse;
    return true;
  }
  if (strcmp(text, "coast") == 0 || strcmp(text, "stop") == 0) {
    direction = InventIQ::MotorDirection::Coast;
    return true;
  }
  if (strcmp(text, "brake") == 0) {
    direction = InventIQ::MotorDirection::Brake;
    return true;
  }
  return false;
}

bool parseExpansionAnalog(const char *text, InventIQ::ExpansionAnalog &pin, uint8_t &index) {
  if (strcmp(text, "a0") == 0) { pin = InventIQ::ExpansionAnalog::A0; index = 0; return true; }
  if (strcmp(text, "a1") == 0) { pin = InventIQ::ExpansionAnalog::A1; index = 1; return true; }
  if (strcmp(text, "a2") == 0) { pin = InventIQ::ExpansionAnalog::A2; index = 2; return true; }
  return false;
}

bool parseExpansionDigital(const char *text, InventIQ::ExpansionDigital &pin, uint8_t &index) {
  if (strcmp(text, "d0") == 0) { pin = InventIQ::ExpansionDigital::D0; index = 0; return true; }
  if (strcmp(text, "d1") == 0) { pin = InventIQ::ExpansionDigital::D1; index = 1; return true; }
  if (strcmp(text, "d2") == 0) { pin = InventIQ::ExpansionDigital::D2; index = 2; return true; }
  return false;
}

void printBatteryReading() {
  if (!board.isBatteryMonitoringAvailable()) {
    Serial.println(F("Battery monitoring unavailable: check ADC pin and divider configuration."));
    return;
  }
  float voltage = board.readBatteryVoltage();
  if (isnan(voltage)) {
    Serial.println(F("Battery reading is NAN."));
  } else {
    Serial.printf("Battery_V:%.3f\n", voltage);
  }
}

void printIRReadings() {
  Serial.printf("IR1:%u\tIR2:%u\tIR3:%u\tIR4:%u\tIR5:%u\n",
                board.readIR(InventIQ::IR::IR1),
                board.readIR(InventIQ::IR::IR2),
                board.readIR(InventIQ::IR::IR3),
                board.readIR(InventIQ::IR::IR4),
                board.readIR(InventIQ::IR::IR5));
}

void printTouchRaw() {
  Serial.printf("T1:%lu\tT2:%lu\tT3:%lu\tT4:%lu\tT5:%lu\tT6:%lu\n",
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad1),
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad2),
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad3),
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad4),
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad5),
                (unsigned long)board.readTouchRaw(InventIQ::TouchPad::Pad6));
}

void printButtonStates() {
  // The library debouncer needs repeated calls over time. This helper is for a one-shot read.
  for (uint8_t n = 0; n < 4; ++n) {
    buttonStateCache[0] = board.readButton(InventIQ::Button::BUT1);
    buttonStateCache[1] = board.readButton(InventIQ::Button::BUT2);
    delay(10);
  }
  Serial.printf("BUT1:%s\tBUT2:%s\n",
                buttonStateCache[0] ? "PRESSED" : "RELEASED",
                buttonStateCache[1] ? "PRESSED" : "RELEASED");
}

void printIMUStatus() {
  InventIQ::IMUStatus status = board.getIMUStatus();
  Serial.printf("MPU6050:%s\tHMC5883L:%s\tQMC5883L:%s\tBMP180:%s\n",
                status.mpu6050 ? "YES" : "NO",
                status.hmc5883l ? "YES" : "NO",
                status.qmc5883l ? "YES" : "NO",
                status.bmp180 ? "YES" : "NO");
}

void scanIMU() {
  Serial.println(F("Scanning GY-87 components on SDA=GPIO47, SCL=GPIO48..."));
  imuFound = board.beginIMU();
  imuScanned = true;
  printIMUStatus();
  if (!imuFound) {
    Serial.println(F("No supported GY-87 sensor detected. Check wiring, power, and module variant."));
  }
}

void printIMUData() {
  InventIQ::IMUData data;
  if (!board.readIMU(data)) {
    Serial.println(F("IMU read failed or no supported sensor is available."));
    return;
  }

  bool first = true;
  if (data.accelGyroValid) {
    Serial.printf("AX_g:%.3f\tAY_g:%.3f\tAZ_g:%.3f\tGX_dps:%.2f\tGY_dps:%.2f\tGZ_dps:%.2f\tMPU_T_C:%.2f",
                  data.accelX_g, data.accelY_g, data.accelZ_g,
                  data.gyroX_dps, data.gyroY_dps, data.gyroZ_dps,
                  data.mpuTemperatureC);
    first = false;
  }
  if (data.magnetometerValid) {
    if (!first) Serial.print('\t');
    Serial.printf("MAGX_uT:%.2f\tMAGY_uT:%.2f\tMAGZ_uT:%.2f",
                  data.magX_uT, data.magY_uT, data.magZ_uT);
    first = false;
  }
  if (data.barometerValid) {
    if (!first) Serial.print('\t');
    Serial.printf("BARO_T_C:%.2f\tPRESSURE_Pa:%.0f\tALTITUDE_m:%.2f",
                  data.barometerTemperatureC, data.pressurePa, data.altitudeM);
    first = false;
  }
  Serial.println();
}

void printStatus() {
  Serial.println(F("\n--- InventIQ Status ---"));
  Serial.printf("Monitor mode: %u\n", (unsigned)monitorMode);
  Serial.printf("IR emitter power: %s\n", board.isIRPowerEnabled() ? "ON" : "OFF");
  Serial.printf("Battery measurement: %s\n", board.isBatteryMonitoringAvailable() ? "available" : "unavailable");
  Serial.printf("ARGB rainbow: %s\n", board.isRainbowRunning() ? "running" : "stopped");
  Serial.printf("Touch calibrated in this sketch: %s\n", touchCalibrated ? "YES" : "NO");
  Serial.printf("IMU scanned: %s; supported sensor found: %s\n",
                imuScanned ? "YES" : "NO", imuFound ? "YES" : "NO");
  Serial.printf("Wi-Fi: %s\n", WiFi.getMode() == WIFI_OFF ? "OFF" :
                (WiFi.status() == WL_CONNECTED ? "connected" : "enabled/disconnected"));
  Serial.printf("BLE: %s; advertising: %s\n",
                bleInitialized ? "initialized" : "not initialized",
                bleAdvertising ? "yes" : "no");
  Serial.println(F("Pin sharing: D0/D1/D2 share GPIO12/11/10 with touch; A0/A1 share GPIO3/9 with touch; A2/GPIO4 shares IR5; GPIO6 shares IR2 and Touch Pad 4."));
}

void doSafeState() {
  stopMonitor();
  board.stopAllMotors(false);
  board.stopTone();
  board.setIRPower(false);
  board.setLED(InventIQ::LED::LED1, false);
  board.setLED(InventIQ::LED::LED2, false);
  board.stopRainbow(true);
  board.clearMatrix();
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_OFF);
  if (bleAdvertising) stopBLEAdvertising();
  Serial.println(F("Safe state applied: motors coast, buzzer off, onboard LEDs off, IR off, ARGB black, Wi-Fi off, BLE advertising stopped."));
}

// Tokenize command input in-place, supporting quoted SSIDs, passwords and BLE names.
int tokenizeCommand(char *line, char *argv[], int maxArgs) {
  char *readPtr = line;
  char *writePtr = line;
  int argc = 0;

  while (*readPtr) {
    while (*readPtr && isspace((unsigned char)*readPtr)) ++readPtr;
    if (!*readPtr || argc >= maxArgs) break;

    argv[argc++] = writePtr;
    bool inQuotes = false;

    while (*readPtr) {
      char ch = *readPtr++;
      if (ch == '"') {
        inQuotes = !inQuotes;
        continue;
      }
      if (!inQuotes && isspace((unsigned char)ch)) break;
      *writePtr++ = ch;
    }
    *writePtr++ = '\0';
  }

  return argc;
}

void lowercaseToken(char *text) {
  for (char *p = text; *p; ++p) {
    *p = (char)tolower((unsigned char)*p);
  }
}

void printWiFiStatus() {
  const wl_status_t status = WiFi.status();
  Serial.printf("Wi-Fi mode: %s\n", WiFi.getMode() == WIFI_OFF ? "OFF" : "ON");
  Serial.printf("Wi-Fi status code: %d\n", (int)status);
  if (status == WL_CONNECTED) {
    Serial.printf("SSID: %s\n", WiFi.SSID().c_str());
    Serial.printf("RSSI: %d dBm\n", WiFi.RSSI());
    Serial.print(F("IP: "));
    Serial.println(WiFi.localIP());
    Serial.print(F("Gateway: "));
    Serial.println(WiFi.gatewayIP());
    Serial.print(F("MAC: "));
    Serial.println(WiFi.macAddress());
  } else {
    Serial.println(F("Not connected to an access point."));
  }
}

void scanWiFiNetworks() {
  Serial.println(F("Scanning Wi-Fi networks (2.4 GHz)..."));
  WiFi.mode(WIFI_STA);
  const int count = WiFi.scanNetworks(false, true);
  if (count < 0) {
    Serial.printf("Wi-Fi scan failed; result=%d\n", count);
    return;
  }
  if (count == 0) {
    Serial.println(F("No networks found."));
  } else {
    Serial.printf("Found %d network(s):\n", count);
    Serial.println(F("# | SSID | RSSI dBm | CH | Auth code"));
    for (int i = 0; i < count; ++i) {
      Serial.printf("%d | %s | %d | %d | %d\n",
                    i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i),
                    WiFi.channel(i), (int)WiFi.encryptionType(i));
    }
  }
  WiFi.scanDelete();
}

bool ensureBLEStarted(const char *requestedName) {
  if (bleInitialized) return true;
  const char *nameToUse = (requestedName && *requestedName) ? requestedName : "InventIQ-Test";
  strncpy(bleDeviceName, nameToUse, sizeof(bleDeviceName) - 1);
  bleDeviceName[sizeof(bleDeviceName) - 1] = '\0';

#if ESP_ARDUINO_VERSION_MAJOR >= 4
  BTStatus beginStatus = BLE.begin(bleDeviceName);
  if (!beginStatus) {
    Serial.printf("BLE initialization failed: %s\n", beginStatus.toString().c_str());
    return false;
  }
  bleServer = BLE.createServer();
  if (!bleServer) {
    Serial.println(F("BLE server creation failed."));
    return false;
  }
  bleService = bleServer.createService(BLE_SERVICE_UUID);
  if (!bleService) {
    Serial.println(F("BLE service creation failed."));
    return false;
  }
  bleCharacteristic = bleService.createCharacteristic(
      BLE_CHARACTERISTIC_UUID,
      BLEProperty::Read | BLEProperty::Write,
      BLEPermission::ReadOpen | BLEPermission::WriteOpen);
  if (!bleCharacteristic) {
    Serial.println(F("BLE characteristic creation failed."));
    return false;
  }
  bleCharacteristic.setValue("InventIQ BLE test");
  bleServer.start();
#else
  BLEDevice::init(bleDeviceName);
  bleServer = BLEDevice::createServer();
  if (!bleServer) {
    Serial.println(F("BLE server creation failed."));
    return false;
  }
  bleService = bleServer->createService(BLE_SERVICE_UUID);
  if (!bleService) {
    Serial.println(F("BLE service creation failed."));
    return false;
  }
  bleCharacteristic = bleService->createCharacteristic(
      BLE_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  if (!bleCharacteristic) {
    Serial.println(F("BLE characteristic creation failed."));
    return false;
  }
  bleCharacteristic->setValue("InventIQ BLE test");
  bleService->start();
#endif

  bleInitialized = true;
  Serial.printf("BLE stack ready. Device name: %s\n", bleDeviceName);
  return true;
}

void startBLEAdvertising(const char *requestedName = nullptr) {
  if (!ensureBLEStarted(requestedName)) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  BLEAdvertising advertising = BLE.getAdvertising();
  advertising.addServiceUUID(BLE_SERVICE_UUID);
  BTStatus status = advertising.start();
  if (!status) {
    Serial.printf("BLE advertising failed: %s\n", status.toString().c_str());
    return;
  }
#else
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
#endif
  bleAdvertising = true;
  Serial.printf("BLE advertising started as '%s'.\n", bleDeviceName);
  Serial.println(F("Use a BLE scanner app to find and connect to this device."));
  Serial.println(F("The test characteristic supports read/write operations."));
}

void stopBLEAdvertising() {
  if (!bleInitialized || !bleAdvertising) {
    Serial.println(F("BLE is not currently advertising."));
    return;
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  BLE.getAdvertising().stop();
#else
  BLEDevice::getAdvertising()->stop();
#endif
  bleAdvertising = false;
  Serial.println(F("BLE advertising stopped; BLE stack remains initialized."));
}

void scanBLEDevices(uint8_t seconds) {
  // If scanning initialized BLE first, use a default name; choose the advertised
  // device name on the first 'ble start' if that command is used first instead.
  if (!ensureBLEStarted("InventIQ-Test")) return;
  const bool resumeAdvertising = bleAdvertising;
  if (resumeAdvertising) stopBLEAdvertising();

  Serial.printf("Scanning for BLE advertisements for %u second(s)...\n", seconds);
#if ESP_ARDUINO_VERSION_MAJOR >= 4
  BLEScan scanner = BLE.getScan();
  scanner.setActiveScan(true);
  auto results = scanner.startBlocking((uint32_t)seconds * 1000U);
  uint32_t count = 0;
  for (const BLEAdvertisedDevice &device : results) {
    const std::string address = device.getAddress().toString();
    const std::string name = device.getName();
    Serial.printf("%lu | %s | %s | RSSI %d dBm\n",
                  (unsigned long)(++count), address.c_str(),
                  name.empty() ? "(no name)" : name.c_str(), device.getRSSI());
  }
  Serial.printf("BLE scan complete: %lu device(s).\n", (unsigned long)count);
  scanner.clearResults();
#else
  BLEScan *scanner = BLEDevice::getScan();
  scanner->setActiveScan(true);
  scanner->setInterval(100);
  scanner->setWindow(99);
  BLEScanResults *results = scanner->start(seconds, false);
  const int count = results ? results->getCount() : 0;
  for (int i = 0; i < count; ++i) {
    BLEAdvertisedDevice device = results->getDevice(i);
    const String address = device.getAddress().toString();
    const String name = device.getName();
    Serial.printf("%d | %s | %s | RSSI %d dBm\n",
                  i + 1, address.c_str(),
                  name.isEmpty() ? "(no name)" : name.c_str(), device.getRSSI());
  }
  Serial.printf("BLE scan complete: %d device(s).\n", count);
  scanner->clearResults();
#endif

  if (resumeAdvertising) startBLEAdvertising();
}

void processCommand(char *line) {
  // Commands are case-insensitive; Wi-Fi credentials and BLE names preserve case.
  char *argv[8] = {nullptr};
  int argc = tokenizeCommand(line, argv, 8);
  if (argc == 0) return;

  lowercaseToken(argv[0]);
  if (argc >= 2) lowercaseToken(argv[1]);
  const bool preserveWifiCredentials = argc >= 3 &&
      strcmp(argv[0], "wifi") == 0 && strcmp(argv[1], "connect") == 0;
  const bool preserveBleName = argc >= 3 &&
      strcmp(argv[0], "ble") == 0 && strcmp(argv[1], "start") == 0;
  for (int i = 2; i < argc; ++i) {
    if (preserveWifiCredentials || preserveBleName) continue;
    lowercaseToken(argv[i]);
  }

  if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0 || strcmp(argv[0], "menu") == 0) {
    printHelp();
    return;
  }
  if (strcmp(argv[0], "status") == 0) {
    printStatus();
    return;
  }
  if (strcmp(argv[0], "safe") == 0) {
    doSafeState();
    return;
  }
  if (strcmp(argv[0], "monitor") == 0 && argc >= 2 && strcmp(argv[1], "off") == 0) {
    stopMonitor();
    return;
  }

  // Wi-Fi controls: ESP32-S3 supports 2.4 GHz Wi-Fi.
  if (strcmp(argv[0], "wifi") == 0) {
    if (argc < 2) {
      Serial.println(F("Usage: wifi scan|status|disconnect|off|connect \"SSID\" [\"PASSWORD\"]"));
      return;
    }
    if (strcmp(argv[1], "scan") == 0) {
      stopMonitor();
      scanWiFiNetworks();
    } else if (strcmp(argv[1], "status") == 0) {
      printWiFiStatus();
    } else if (strcmp(argv[1], "connect") == 0) {
      if (argc < 3) {
        Serial.println(F("Usage: wifi connect \"SSID\" [\"PASSWORD\"]"));
        return;
      }
      stopMonitor();
      WiFi.mode(WIFI_STA);
      WiFi.begin(argv[2], argc >= 4 ? argv[3] : "");
      Serial.printf("Connecting to SSID '%s' (case-sensitive)...\n", argv[2]);
      Serial.println(F("Use 'wifi status' to check progress. Connection is asynchronous."));
    } else if (strcmp(argv[1], "disconnect") == 0) {
      WiFi.disconnect(false, false);
      Serial.println(F("Wi-Fi disconnected from access point."));
    } else if (strcmp(argv[1], "off") == 0) {
      WiFi.disconnect(false, false);
      WiFi.mode(WIFI_OFF);
      Serial.println(F("Wi-Fi radio turned off."));
    } else {
      Serial.println(F("Usage: wifi scan|status|disconnect|off|connect \"SSID\" [\"PASSWORD\"]"));
    }
    return;
  }

  // BLE is supported by ESP32-S3; Bluetooth Classic/SPP is not.
  if (strcmp(argv[0], "ble") == 0 || strcmp(argv[0], "bluetooth") == 0) {
    if (argc < 2) {
      Serial.println(F("Usage: ble start [\"DEVICE NAME\"]|stop|scan [seconds]|status"));
      return;
    }
    if (strcmp(argv[1], "start") == 0) {
      startBLEAdvertising(argc >= 3 ? argv[2] : nullptr);
    } else if (strcmp(argv[1], "stop") == 0) {
      stopBLEAdvertising();
    } else if (strcmp(argv[1], "scan") == 0) {
      long seconds = 5;
      if (argc >= 3 && !parseLongInRange(argv[2], 2, 15, seconds)) {
        Serial.println(F("BLE scan duration must be 2..15 seconds."));
        return;
      }
      stopMonitor();
      scanBLEDevices((uint8_t)seconds);
    } else if (strcmp(argv[1], "status") == 0) {
      Serial.printf("BLE stack: %s\n", bleInitialized ? "initialized" : "not initialized");
      Serial.printf("BLE advertising: %s\n", bleAdvertising ? "requested/on" : "off");
      if (bleInitialized) Serial.printf("Device name: %s\n", bleDeviceName);
      Serial.println(F("ESP32-S3 supports BLE, not Bluetooth Classic/SPP."));
    } else {
      Serial.println(F("Usage: ble start [\"DEVICE NAME\"]|stop|scan [seconds]|status"));
    }
    return;
  }

  // Onboard LEDs: led 1 on|off, led 2 on|off, led all on|off
  if (strcmp(argv[0], "led") == 0) {
    if (argc != 3 || (strcmp(argv[2], "on") != 0 && strcmp(argv[2], "off") != 0)) {
      Serial.println(F("Usage: led 1|2|all on|off")); return;
    }
    bool on = strcmp(argv[2], "on") == 0;
    if (strcmp(argv[1], "1") == 0 || strcmp(argv[1], "all") == 0)
      board.setLED(InventIQ::LED::LED1, on);
    if (strcmp(argv[1], "2") == 0 || strcmp(argv[1], "all") == 0)
      board.setLED(InventIQ::LED::LED2, on);
    if (strcmp(argv[1], "1") != 0 && strcmp(argv[1], "2") != 0 && strcmp(argv[1], "all") != 0)
      Serial.println(F("LED selector must be 1, 2, or all."));
    return;
  }

  if (strcmp(argv[0], "button") == 0 && argc >= 2 && strcmp(argv[1], "read") == 0) {
    printButtonStates();
    return;
  }
  if (strcmp(argv[0], "buttons") == 0 && argc >= 2 && strcmp(argv[1], "monitor") == 0) {
    startMonitor(MONITOR_BUTTONS, "onboard buttons");
    return;
  }

  // Motors: motor A forward 180, motor all stop, etc.
  if (strcmp(argv[0], "motor") == 0) {
    if (argc < 3) { Serial.println(F("Usage: motor A|B|all forward|reverse|coast|stop|brake [speed 0..255]")); return; }
    InventIQ::MotorDirection direction;
    if (!parseDirection(argv[2], direction)) {
      Serial.println(F("Invalid direction. Use forward, reverse, coast, stop, or brake.")); return;
    }
    long speedValue = 255;
    if (argc >= 4 && !parseLongInRange(argv[3], 0, 255, speedValue)) {
      Serial.println(F("Speed must be 0..255.")); return;
    }
    if (strcmp(argv[1], "all") == 0) {
      board.setMotor(InventIQ::Motor::A, direction, (uint8_t)speedValue);
      board.setMotor(InventIQ::Motor::B, direction, (uint8_t)speedValue);
      Serial.printf("Both motors: %s, speed=%ld\n", argv[2], speedValue);
    } else {
      InventIQ::Motor motor;
      if (!parseMotorName(argv[1], motor)) { Serial.println(F("Motor must be A, B, or all.")); return; }
      board.setMotor(motor, direction, (uint8_t)speedValue);
      Serial.printf("Motor %s: %s, speed=%ld\n", argv[1], argv[2], speedValue);
    }
    return;
  }

  // Servos: servo 1 90 / servo 2 us 1500 / servo 1 detach
  if (strcmp(argv[0], "servo") == 0) {
    if (argc < 3 || (strcmp(argv[1], "1") != 0 && strcmp(argv[1], "2") != 0)) {
      Serial.println(F("Usage: servo 1|2 <angle 0..180|detach|us pulse_us>")); return;
    }
    InventIQ::ServoChannel servo = (strcmp(argv[1], "1") == 0)
        ? InventIQ::ServoChannel::Servo1 : InventIQ::ServoChannel::Servo2;
    if (strcmp(argv[2], "detach") == 0) {
      board.detachServo(servo);
      Serial.printf("Servo %s detached.\n", argv[1]);
      return;
    }
    if (strcmp(argv[2], "us") == 0) {
      long pulse = 0;
      if (argc < 4 || !parseLongInRange(argv[3], 400, 2600, pulse)) {
        Serial.println(F("Usage: servo 1|2 us <pulse_us, 400..2600>")); return;
      }
      board.writeServoMicroseconds(servo, (int)pulse);
      Serial.printf("Servo %s pulse: %ld us\n", argv[1], pulse);
      return;
    }
    long angle = 0;
    if (!parseLongInRange(argv[2], 0, 180, angle)) {
      Serial.println(F("Servo angle must be 0..180, or use 'detach' or 'us <pulse>'.")); return;
    }
    board.writeServoAngle(servo, (int)angle);
    Serial.printf("Servo %s angle: %ld degrees\n", argv[1], angle);
    return;
  }

  // All five IR emitters share a single power switch.
  if (strcmp(argv[0], "ir") == 0) {
    if (argc < 2) { Serial.println(F("Usage: ir on|off|read|monitor")); return; }
    if (strcmp(argv[1], "on") == 0) {
      if (monitorMode == MONITOR_TOUCH_RAW || monitorMode == MONITOR_TOUCH_DETECT) stopMonitor();
      board.setIRPower(true, 10);
      Serial.println(F("All IR emitters enabled."));
    } else if (strcmp(argv[1], "off") == 0) {
      board.setIRPower(false);
      if (monitorMode == MONITOR_IR) stopMonitor();
      Serial.println(F("IR emitters disabled."));
    } else if (strcmp(argv[1], "read") == 0) {
      if (!board.isIRPowerEnabled()) {
        Serial.println(F("IR power is OFF. Run 'ir on' first, or use 'ir monitor'.")); return;
      }
      if (monitorMode == MONITOR_TOUCH_RAW || monitorMode == MONITOR_TOUCH_DETECT) stopMonitor();
      printIRReadings();
    } else if (strcmp(argv[1], "monitor") == 0) {
      if (monitorMode == MONITOR_TOUCH_RAW || monitorMode == MONITOR_TOUCH_DETECT) stopMonitor();
      board.setIRPower(true, 10);
      startMonitor(MONITOR_IR, "five IR sensor ADC values; emitters enabled");
    } else {
      Serial.println(F("Usage: ir on|off|read|monitor"));
    }
    return;
  }

  // Touch API: raw read can be used before calibration; detection requires calibration.
  if (strcmp(argv[0], "touch") == 0) {
    if (argc < 2) { Serial.println(F("Usage: touch calibrate|read|raw|monitor|off")); return; }
    if (strcmp(argv[1], "calibrate") == 0) {
      stopMonitor();
      board.setIRPower(false); // IR2 and IR emitters are multiplexed with onboard functions.
      Serial.println(F("Keep all touch pads untouched. Calibrating..."));
      board.setTouchThresholds(0.05f, 40, 3.0f, 0.55f);
      touchCalibrated = board.calibrateTouchPads(40, 3);
      Serial.println(touchCalibrated ? F("Touch calibration successful.") : F("Touch calibration failed: one or more channels returned no valid readings."));
    } else if (strcmp(argv[1], "read") == 0) {
      stopMonitor();
      board.setIRPower(false);
      printTouchRaw();
    } else if (strcmp(argv[1], "raw") == 0) {
      board.setIRPower(false);
      startMonitor(MONITOR_TOUCH_RAW, "six raw touch readings; IR emitters off");
    } else if (strcmp(argv[1], "monitor") == 0 || strcmp(argv[1], "detect") == 0) {
      board.setIRPower(false);
      if (!touchCalibrated) {
        Serial.println(F("Calibrate first: run 'touch calibrate' with all pads untouched.")); return;
      }
      startMonitor(MONITOR_TOUCH_DETECT, "touch detection states; IR emitters off");
    } else if (strcmp(argv[1], "off") == 0) {
      if (monitorMode == MONITOR_TOUCH_RAW || monitorMode == MONITOR_TOUCH_DETECT) stopMonitor();
    } else {
      Serial.println(F("Usage: touch calibrate|read|raw|monitor|off"));
    }
    return;
  }

  // ARGB matrix: raw LED-chain indexing avoids assuming matrix wiring orientation.
  if (strcmp(argv[0], "matrix") == 0) {
    if (argc < 2) { Serial.println(F("Usage: matrix off|rainbow|color|pixel|brightness ...")); return; }
    if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "clear") == 0) {
      board.stopRainbow(true);
      board.clearMatrix();
      Serial.println(F("ARGB matrix cleared to black."));
    } else if (strcmp(argv[1], "rainbow") == 0) {
      long interval = 20, hueStep = 7;
      if (argc >= 3 && !parseLongInRange(argv[2], 1, 5000, interval)) { Serial.println(F("Frame interval must be 1..5000 ms.")); return; }
      if (argc >= 4 && !parseLongInRange(argv[3], 0, 255, hueStep)) { Serial.println(F("Hue step must be 0..255.")); return; }
      board.startRainbow((uint16_t)interval, (uint8_t)hueStep);
      Serial.printf("Rainbow started: interval=%ld ms, hueStep=%ld.\n", interval, hueStep);
    } else if (strcmp(argv[1], "color") == 0) {
      long r, g, b;
      if (argc < 5 || !parseLongInRange(argv[2], 0, 255, r) || !parseLongInRange(argv[3], 0, 255, g) || !parseLongInRange(argv[4], 0, 255, b)) {
        Serial.println(F("Usage: matrix color <R 0..255> <G 0..255> <B 0..255>")); return;
      }
      board.stopRainbow(false);
      board.fillMatrix(CRGB((uint8_t)r, (uint8_t)g, (uint8_t)b));
      Serial.printf("Matrix color set to R=%ld G=%ld B=%ld.\n", r, g, b);
    } else if (strcmp(argv[1], "pixel") == 0) {
      long index, r, g, b;
      if (argc < 6 || !parseLongInRange(argv[2], 0, 24, index) || !parseLongInRange(argv[3], 0, 255, r) || !parseLongInRange(argv[4], 0, 255, g) || !parseLongInRange(argv[5], 0, 255, b)) {
        Serial.println(F("Usage: matrix pixel <index 0..24> <R 0..255> <G 0..255> <B 0..255>")); return;
      }
      board.stopRainbow(false);
      board.setPixelByIndex((uint8_t)index, CRGB((uint8_t)r, (uint8_t)g, (uint8_t)b));
      board.showMatrix();
      Serial.printf("Raw LED index %ld set to R=%ld G=%ld B=%ld.\n", index, r, g, b);
    } else if (strcmp(argv[1], "brightness") == 0) {
      long brightness;
      if (argc < 3 || !parseLongInRange(argv[2], 0, 255, brightness)) { Serial.println(F("Usage: matrix brightness <0..255>")); return; }
      board.setMatrixBrightness((uint8_t)brightness);
      Serial.printf("Matrix brightness: %ld/255\n", brightness);
    } else {
      Serial.println(F("Usage: matrix off|rainbow [ms] [hueStep]|color R G B|pixel N R G B|brightness N"));
    }
    return;
  }

  // Passive buzzer.
  if (strcmp(argv[0], "buzzer") == 0) {
    if (argc < 2) { Serial.println(F("Usage: buzzer tone <Hz> [duration_ms] | buzzer stop")); return; }
    if (strcmp(argv[1], "stop") == 0) {
      board.stopTone();
      Serial.println(F("Buzzer stopped."));
    } else if (strcmp(argv[1], "tone") == 0) {
      long frequency, duration = 0;
      if (argc < 3 || !parseLongInRange(argv[2], 1, 20000, frequency)) { Serial.println(F("Frequency must be 1..20000 Hz.")); return; }
      if (argc >= 4 && !parseLongInRange(argv[3], 0, 600000, duration)) { Serial.println(F("Duration must be 0..600000 ms.")); return; }
      board.playTone((uint16_t)frequency, (uint32_t)duration);
      Serial.printf("Buzzer tone: %ld Hz, duration=%ld ms%s\n", frequency, duration, duration == 0 ? " (continuous)" : "");
    } else {
      Serial.println(F("Usage: buzzer tone <Hz> [duration_ms] | buzzer stop"));
    }
    return;
  }

  // Battery voltage reading.
  if (strcmp(argv[0], "battery") == 0) {
    if (argc >= 2 && strcmp(argv[1], "monitor") == 0) {
      startMonitor(MONITOR_BATTERY, "battery voltage");
    } else {
      printBatteryReading();
    }
    return;
  }

  // GY-87 scan and monitor.
  if (strcmp(argv[0], "imu") == 0) {
    if (argc < 2) { Serial.println(F("Usage: imu scan|monitor|off")); return; }
    if (strcmp(argv[1], "scan") == 0) {
      scanIMU();
    } else if (strcmp(argv[1], "monitor") == 0) {
      if (!imuScanned) scanIMU();
      if (!imuFound) {
        Serial.println(F("IMU monitor not started because no supported sensor was detected.")); return;
      }
      startMonitor(MONITOR_IMU, "available GY-87 values");
    } else if (strcmp(argv[1], "off") == 0) {
      if (monitorMode == MONITOR_IMU) stopMonitor();
    } else {
      Serial.println(F("Usage: imu scan|monitor|off"));
    }
    return;
  }

  // Expansion GPIOs. These pins overlap with onboard functions.
  if (strcmp(argv[0], "exp") == 0) {
    if (argc < 2) { Serial.println(F("Usage: exp analog|mode|read|write|monitor|off ...")); return; }
    // Expansion lines overlap with touch and IR nets. Stop other sensor monitors
    // before taking ownership of these GPIOs.
    if (monitorMode != MONITOR_EXP_ANALOG && monitorMode != MONITOR_EXP_DIGITAL) stopMonitor();
    board.setIRPower(false);

    if (strcmp(argv[1], "analog") == 0) {
      if (argc >= 3 && strcmp(argv[2], "monitor") == 0) {
        startMonitor(MONITOR_EXP_ANALOG, "expansion analog A0/A1/A2; IR emitters off");
      } else if (argc >= 3) {
        InventIQ::ExpansionAnalog pin;
        uint8_t index;
        if (!parseExpansionAnalog(argv[2], pin, index)) { Serial.println(F("Select A0, A1, or A2.")); return; }
        Serial.printf("%s: raw=%u, mV=%lu\n", argv[2], board.readExpansionAnalog(pin), (unsigned long)board.readExpansionAnalogMillivolts(pin));
      } else {
        Serial.println(F("Usage: exp analog A0|A1|A2 or exp analog monitor"));
      }
    } else if (strcmp(argv[1], "mode") == 0) {
      if (argc < 4) { Serial.println(F("Usage: exp mode D0|D1|D2 input|pullup|output")); return; }
      InventIQ::ExpansionDigital pin;
      uint8_t index;
      if (!parseExpansionDigital(argv[2], pin, index)) { Serial.println(F("Select D0, D1, or D2.")); return; }
      uint8_t mode;
      if (strcmp(argv[3], "input") == 0) mode = INPUT;
      else if (strcmp(argv[3], "pullup") == 0) mode = INPUT_PULLUP;
      else if (strcmp(argv[3], "output") == 0) mode = OUTPUT;
      else { Serial.println(F("Mode must be input, pullup, or output.")); return; }
      board.setExpansionDigitalMode(pin, mode);
      expansionModes[index] = mode;
      expansionModeSet[index] = true;
      Serial.printf("%s mode set.\n", argv[2]);
    } else if (strcmp(argv[1], "write") == 0) {
      if (argc < 4) { Serial.println(F("Usage: exp write D0|D1|D2 high|low")); return; }
      InventIQ::ExpansionDigital pin;
      uint8_t index;
      if (!parseExpansionDigital(argv[2], pin, index)) { Serial.println(F("Select D0, D1, or D2.")); return; }
      bool high;
      if (strcmp(argv[3], "high") == 0 || strcmp(argv[3], "1") == 0) high = true;
      else if (strcmp(argv[3], "low") == 0 || strcmp(argv[3], "0") == 0) high = false;
      else { Serial.println(F("Value must be high/1 or low/0.")); return; }
      if (!expansionModeSet[index] || expansionModes[index] != OUTPUT) {
        board.setExpansionDigitalMode(pin, OUTPUT);
        expansionModes[index] = OUTPUT;
        expansionModeSet[index] = true;
      }
      board.writeExpansionDigital(pin, high);
      Serial.printf("%s=%s\n", argv[2], high ? "HIGH" : "LOW");
    } else if (strcmp(argv[1], "read") == 0) {
      if (argc < 3) { Serial.println(F("Usage: exp read D0|D1|D2")); return; }
      InventIQ::ExpansionDigital pin;
      uint8_t index;
      if (!parseExpansionDigital(argv[2], pin, index)) { Serial.println(F("Select D0, D1, or D2.")); return; }
      if (!expansionModeSet[index]) {
        board.setExpansionDigitalMode(pin, INPUT);
        expansionModes[index] = INPUT;
        expansionModeSet[index] = true;
      }
      Serial.printf("%s:%s\n", argv[2], board.readExpansionDigital(pin) ? "HIGH" : "LOW");
    } else if (strcmp(argv[1], "monitor") == 0 && argc >= 3 && strcmp(argv[2], "digital") == 0) {
      for (uint8_t i = 0; i < 3; ++i) {
        InventIQ::ExpansionDigital pin = static_cast<InventIQ::ExpansionDigital>(i);
        board.setExpansionDigitalMode(pin, INPUT);
        expansionModes[i] = INPUT;
        expansionModeSet[i] = true;
      }
      startMonitor(MONITOR_EXP_DIGITAL, "expansion digital D0/D1/D2; IR emitters off");
    } else if (strcmp(argv[1], "off") == 0) {
      if (monitorMode == MONITOR_EXP_ANALOG || monitorMode == MONITOR_EXP_DIGITAL) stopMonitor();
    } else {
      Serial.println(F("Usage: exp analog A0|A1|A2|monitor; exp mode D# input|pullup|output; exp read D#; exp write D# high|low; exp monitor digital; exp off"));
    }
    return;
  }

  Serial.print(F("Unknown command: "));
  Serial.println(argv[0]);
  Serial.println(F("Type 'help' to see the available commands."));
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      commandBuffer[commandLength] = '\0';
      processCommand(commandBuffer);
      commandLength = 0;
    } else if (commandLength < COMMAND_BUFFER_SIZE - 1) {
      commandBuffer[commandLength++] = c;
    } else {
      commandLength = 0;
      Serial.println(F("Command too long; discarded. Type 'help'."));
    }
  }
}

void updateMonitor(uint32_t now) {
  if (monitorMode == MONITOR_NONE || now - lastMonitorMs < MONITOR_INTERVAL_MS) return;
  lastMonitorMs = now;

  switch (monitorMode) {
    case MONITOR_BUTTONS:
      Serial.printf("BUT1:%u\tBUT2:%u\n", buttonStateCache[0] ? 1 : 0, buttonStateCache[1] ? 1 : 0);
      break;

    case MONITOR_BATTERY:
      printBatteryReading();
      break;

    case MONITOR_IR:
      printIRReadings();
      break;

    case MONITOR_TOUCH_RAW:
      printTouchRaw();
      break;

    case MONITOR_TOUCH_DETECT:
      Serial.printf("T1:%u\tT2:%u\tT3:%u\tT4:%u\tT5:%u\tT6:%u\n",
                    board.isTouched(InventIQ::TouchPad::Pad1) ? 1 : 0,
                    board.isTouched(InventIQ::TouchPad::Pad2) ? 1 : 0,
                    board.isTouched(InventIQ::TouchPad::Pad3) ? 1 : 0,
                    board.isTouched(InventIQ::TouchPad::Pad4) ? 1 : 0,
                    board.isTouched(InventIQ::TouchPad::Pad5) ? 1 : 0,
                    board.isTouched(InventIQ::TouchPad::Pad6) ? 1 : 0);
      break;

    case MONITOR_EXP_ANALOG:
      Serial.printf("A0:%u\tA1:%u\tA2:%u\n",
                    board.readExpansionAnalog(InventIQ::ExpansionAnalog::A0),
                    board.readExpansionAnalog(InventIQ::ExpansionAnalog::A1),
                    board.readExpansionAnalog(InventIQ::ExpansionAnalog::A2));
      break;

    case MONITOR_EXP_DIGITAL:
      Serial.printf("D0:%u\tD1:%u\tD2:%u\n",
                    board.readExpansionDigital(InventIQ::ExpansionDigital::D0) ? 1 : 0,
                    board.readExpansionDigital(InventIQ::ExpansionDigital::D1) ? 1 : 0,
                    board.readExpansionDigital(InventIQ::ExpansionDigital::D2) ? 1 : 0);
      break;

    case MONITOR_IMU:
      printIMUData();
      break;

    default:
      break;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  uint32_t serialStart = millis();
  while (!Serial && millis() - serialStart < 4000) delay(10);

  Serial.println();
  Serial.println(F("InventIQ board self-test starting..."));

  if (!board.begin()) {
    Serial.println(F("ERROR: InventIQ.begin() failed."));
    return;
  }

  // Explicit safe defaults for the test session.
  board.stopAllMotors(false);   // coast both motors
  board.stopTone();
  board.setIRPower(false);      // IR emitters off unless requested
  board.setLED(InventIQ::LED::LED1, false);
  board.setLED(InventIQ::LED::LED2, false);
  board.setMatrixBrightness(10);
  board.clearMatrix();          // ARGB matrix black at startup

  Serial.println(F("Board initialized."));
  Serial.println(F("Native USB Serial: set USB CDC On Boot = Enabled; baud = 115200."));
  Serial.println(F("Type 'help' to see commands."));
  printHelp();
}

void loop() {
  readSerialCommands();

  // Poll buttons regularly so the library's debounce state remains current.
  buttonStateCache[0] = board.readButton(InventIQ::Button::BUT1);
  buttonStateCache[1] = board.readButton(InventIQ::Button::BUT2);

  // Required by the library for non-blocking ARGB effects, e.g. matrix rainbow.
  board.update();

  updateMonitor(millis());
}
