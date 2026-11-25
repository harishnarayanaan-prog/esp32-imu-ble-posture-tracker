# Hardware Setup & Interconnect Specification

## 1. Bill of Materials (BOM)

| Component | Part / Spec | Function | Notes |
| :--- | :--- | :--- | :--- |
| **Microcontroller** | ESP32 DevKit V1 (30-pin / 38-pin) | Master controller, BLE transceiver | 3.3V logic levels |
| **Sensor** | InvenSense MPU6050 breakout (GY-521) | 6-DoF accelerometer + gyroscope | Includes 3.3V LDO on GY-521 |
| **Pull-Up Resistors** | 4.7 kΩ (2x) | I2C SDA / SCL bus pull-up to 3.3V | GY-521 boards typically have onboard 4.7kΩ |
| **Decoupling Capacitors** | 0.1 µF (100 nF) ceramic + 10 µF electrolytic | Power supply decoupling | Placed close to VCC/GND rails |
| **Jumper Wires** | 22 AWG Dupont wires | Interconnect | Keep I2C lines under 15 cm |

---

## 2. Pin Mapping & Wiring Table

| ESP32 Pin | MPU6050 Pin | Signal Name | Description | Pull-Up / Pull-Down |
| :--- | :--- | :--- | :--- | :--- |
| **3V3** | **VCC** | Power (3.3V DC) | Regulated 3.3V supply from ESP32 | N/A |
| **GND** | **GND** | Common Ground | Reference ground plane | N/A |
| **GPIO 21** | **SDA** | I2C Serial Data | Bidirectional open-drain serial data | 4.7 kΩ to 3.3V |
| **GPIO 22** | **SCL** | I2C Serial Clock | Bidirectional open-drain serial clock | 4.7 kΩ to 3.3V |
| **GND** | **AD0** | Address Select | Sets I2C address to `0x68` (Primary) | Pulled to GND |
| *NC / GPIO 19* | **INT** | Data Ready Interrupt | Optional hardware DRDY interrupt | Active HIGH push-pull |

> [!IMPORTANT]
> **I2C Address Selection:**
> - Connecting **AD0 to GND** configures the I2C address to `0x68` (default).
> - Connecting **AD0 to 3.3V (VCC)** configures the I2C address to `0x69`.
> - The firmware driver incorporates auto-detection: if `0x68` fails to ACK, it probes `0x69` automatically.

---

## 3. Power Integrity & Electrical Considerations

1. **Supply Voltage Range:**
   - The MPU6050 silicon operates at 2.375V to 3.46V (nominal 3.3V).
   - Most GY-521 breakout modules include an onboard KB33 or 662K 3.3V LDO regulator. When using GY-521, supply 3.3V directly to the VCC pin from the ESP32's regulated 3.3V pin.
   - **Do not connect 5V to GY-521 VCC unless confirmed that the module has a functional 5V-to-3.3V regulator**, and never subject the ESP32 GPIO lines (SDA/SCL) to 5V logic.

2. **I2C Bus Characteristics:**
   - Configured Bus Clock: **400 kHz (Fast Mode)**.
   - Wire Length: Keep I2C bus wiring as short as possible (< 15 cm / 6 inches) to prevent excessive capacitive loading, signal edge degradation, and crosstalk.
   - Shielding: When building the physical wearable cable harness, run a ground conductor between SDA and SCL or use twisted pair with GND.

---

## 4. Physical Wearable Placement & Orientation

For spinal posture tracking:
- **Mounting Site:** Upper thoracic spine between the shoulder blades (T1–T4 vertebral levels).
- **Enclosure:** Lightweight 3D-printed enclosure secured with hypoallergenic elastic medical harness or adhesive tape.
- **Reference Orientation:**
  - Back plate flat against the interscapular region.
  - Sensor +Z or +Y aligned with gravity when the user sits in an upright, ergonomically optimal posture.
