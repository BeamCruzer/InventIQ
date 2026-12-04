# 🤖 InventIQ · ESP32-S3 STEM robotics board

InventIQ is a custom controller I developed during my electronics R&D internship at **StepSTEM**. A student can start by lighting an LED with a pushbutton, then use the same board to read a line with five infrared sensors, drive two N20 motors, or display a pattern on the 5 × 5 RGB matrix.

![Assembled InventIQ controller, top view](images/top.jpeg)

## 📌 Features and components

| Subsystem | Hardware | What you can try |
| --- | --- | --- |
| Controller | ESP32-S3-WROOM-1-N16R2, native USB-C | Upload a sketch, open a serial console, scan Wi-Fi or advertise over BLE |
| Motion | DRV8833 dual H-bridge, two N20 motor connections, two servo headers | Vary wheel speed and direction or position a servo |
| Sensors | Five reflectance IR channels, six touch pads, GY-87 IMU header | Compare dark and light surfaces, detect a touch or scan the fitted IMU |
| User interface | Two pushbuttons, two status LEDs, passive buzzer, 25 WS2812-family pixels | Make a button play a tone or change the matrix colour |
| Power | Single 18650 cell, USB-C charging, separate TPS61023 boost stages for logic and peripheral loads | Monitor the switched input voltage through the onboard divider |

## 🔌 Circuit diagram and PCB

[![InventIQ original schematic rendered from the PDF](images/schematic.png)](hardware/schematic.pdf)

Schematic preview rendered directly from the [original PDF](hardware/schematic.pdf). Open the PDF to zoom into the exact circuits and component labels.

[Full schematic](hardware/schematic.pdf) · [PCB layers and 3D views](hardware/pcb.pdf) · [Bill of materials](hardware/InventIQ_BOM.xlsx) · [Gerber archive](hardware/InventIQ_Gerber.zip)

### Key connections

| Function | ESP32-S3 GPIOs in board-label order |
| --- | --- |
| LED1, LED2 / BUT1, BUT2 | 1, 2 / 40, 39 (buttons active low) |
| Motor A inputs / Motor B inputs | 16, 15 / 18, 17 |
| Servo 1, Servo 2 / buzzer / RGB data | 13, 21 / 38 / 41 |
| IR1–IR5 / emitter enable | 8, 6, 5, 7, 4 / 42 (active high) |
| T1–T6 | 10, 11, 12, 6, 3, 9 |
| Expansion D0–D2 / A0–A2 (library mapping) | 12, 11, 10 / 3, 9, 4 |
| IMU SDA, SCL / voltage sense | 47, 48 / 14 |

**Shared pins matter during testing.** T4 and IR2 both use GPIO6. D0–D2 share T3–T1, A0 and A1 share T5 and T6, and A2 shares IR5. Use one function per shared pin at a time. Check the expansion connector against the assembled board before wiring it, as the schematic header labels and silkscreen differ. The voltage divider measures the switched input rail, so a reading taken with USB attached can reflect USB power.

## 💻 Arduino code

The [InventIQ library](libraries/InventIQ) wraps the board peripherals in a C++ API. This first sketch lights LED1 while you hold BUT1. It needs no external wiring.

```cpp
#include <InventIQ.h>

InventIQ board;

void setup() {
  board.begin();
}

void loop() {
  bool pressed = board.readButton(InventIQ::Button::BUT1);
  board.setLED(InventIQ::LED::LED1, pressed);
  board.update();
}
```

## 🚀 Upload and run the Serial I/O Tester

1. Download and extract this repository. In Arduino IDE, install **esp32 by Espressif Systems** in Boards Manager and **FastLED** in Library Manager.
2. Choose **Sketch → Include Library → Add .ZIP Library** and select the included [InventIQ library ZIP](downloads/InventIQ_Library.zip).
3. Connect the board with a USB-C data cable. Select **ESP32S3 Dev Module**, **16 MB flash**, **QSPI PSRAM**, **USB CDC On Boot → Enabled**, and **Upload Mode → UART0 / Hardware CDC**. Select the board's USB port.
4. Open [InventIQ_Test_Sketch.ino](code/InventIQ_Test_Sketch/InventIQ_Test_Sketch.ino) and upload. Open Serial Monitor at **115200 baud**, set the line ending to **Newline**, and send `help`.
5. Send `led 1 on` and `led 1 off` to verify communication. Try the commands below one at a time. Use `monitor off` to leave a continuous monitor and `safe` to return the outputs to their startup state.

| Try this | What to look for |
| --- | --- |
| `buttons monitor` | Press each button and watch its reported state change. |
| `matrix brightness 10`, then `matrix rainbow` | A low-brightness animation across the front matrix. |
| `ir on`, then `ir read` | Compare the five readings over light and dark surfaces. |
| `ir off`, then `touch calibrate`, then `touch monitor` | Leave all pads untouched during calibration, then touch one at a time. |
| `imu scan` | Identify which sensors respond on the fitted GY-87 module. |
| `motor A forward 100`, then `motor all stop` | With wheels lifted, check Motor A direction and stop it. |

The [tester command guide](code/InventIQ_Test_Sketch/README.md) covers servos, expansion pins, wireless diagnostics and the remaining commands.

## 📸 Fabrication and assembly

| Fabricated boards | Assembled underside |
| --- | --- |
| ![InventIQ PCBs after fabrication](images/fabricated.jpeg) | ![Assembled InventIQ board viewed from below](images/bottom.jpeg) |

## 🧠 What I learned

A native USB enumeration failure during bring-up came down to solder joints on the USB-C connector. Reworking the connector restored programming. Testing the IR and touch inputs separately also made a shared-pin issue easier to understand. Both lessons shaped the board's one-subsystem-at-a-time tester.

## 🙌 Author

**Spandan Choudhury** · Electronics R&D internship at StepSTEM · [@BeamCruzer](https://github.com/BeamCruzer)
