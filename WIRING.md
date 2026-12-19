# Wiring Guide: 12V DC Motor, AS5600, HW-095 (L298N) & Raspberry Pi Pico

## ⚠️ Safety & Jumper Checklist
* **Common Ground:** The `GND` of the 12V power supply, the HW-095 driver, and the Raspberry Pi Pico **must** all be connected together.
* **Voltage Protection:** Never connect `12V` or the HW-095 `5V` pin to any GPIO pin on the Raspberry Pi Pico (the Pico uses 3.3V logic).
* **HW-095 Jumpers:**
  * **5V-EN Jumper:** Keep **installed** (enables the onboard 5V logic regulator for the L298N).
  * **ENA Jumper:** **Remove** this jumper cap so the Pico can control motor speed via PWM.
  * **ENB, IN3, IN4, OUT3, OUT4:** Leave **disconnected** (unused second motor channel).

---

## 1. Power & Motor Connections (HW-095 Screw Terminals)

| From Component | Pin / Wire | To Component | Pin / Terminal | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **12V Power Supply** | `+12V` (Positive) | **HW-095** | `12V` (VMS) | Powers the DC motor |
| **12V Power Supply** | `GND` (Negative) | **HW-095** | `GND` | Shared power & logic ground |
| **12V DC Motor** | Motor Wire 1 | **HW-095** | `OUT1` | Swap wires if spin direction is reversed |
| **12V DC Motor** | Motor Wire 2 | **HW-095** | `OUT2` | Swap wires if spin direction is reversed |

---

## 2. Motor Driver Logic Connections (HW-095 to Raspberry Pi Pico)

| From Component | Pin | To Component | Pin (Physical Pin #) | Function |
| :--- | :--- | :--- | :--- | :--- |
| **HW-095** | `GND` | **Raspberry Pi Pico** | `GND` (Pin 18) | Common ground reference |
| **HW-095** | `ENA` | **Raspberry Pi Pico** | `GP13` (Pin 17) | PWM Speed Control |
| **HW-095** | `IN1` | **Raspberry Pi Pico** | `GP14` (Pin 19) | Direction Control A |
| **HW-095** | `IN2` | **Raspberry Pi Pico** | `GP15` (Pin 20) | Direction Control B |
| **HW-095** | `5V` | *Leave Disconnected* | — | Pico is powered via USB |

---

## 3. Magnetic Encoder Connections (AS5600 to Raspberry Pi Pico)

| From Component | Pin | To Component | Pin (Physical Pin #) | Function |
| :--- | :--- | :--- | :--- | :--- |
| **AS5600** | `VCC` | **Raspberry Pi Pico** | `3V3(OUT)` (Pin 36) | 3.3V sensor power |
| **AS5600** | `GND` | **Raspberry Pi Pico** | `GND` (Pin 38) | Sensor ground |
| **AS5600** | `SDA` | **Raspberry Pi Pico** | `GP0` (Pin 1) | I2C0 Data |
| **AS5600** | `SCL` | **Raspberry Pi Pico** | `GP1` (Pin 2) | I2C0 Clock |

---

## 4. Quick Text Diagram

```text
[12V Power Supply]
  ├── +12V ──────────────────────> [HW-095: 12V]
  └── GND  ──┬───────────────────> [HW-095: GND]
             │
             └───────────────────> [Pico: GND (Pin 18)]

[12V DC Motor]
  ├── Wire 1 ────────────────────> [HW-095: OUT1]
  └── Wire 2 ────────────────────> [HW-095: OUT2]

[HW-095 Driver]                    [Raspberry Pi Pico]
  ├── ENA (Jumper Removed) ──────> GP13 (Pin 17)
  ├── IN1 ───────────────────────> GP14 (Pin 19)
  └── IN2 ───────────────────────> GP15 (Pin 20)

[AS5600 Encoder]                   [Raspberry Pi Pico]
  ├── VCC ───────────────────────> 3V3(OUT) (Pin 36)
  ├── GND ───────────────────────> GND (Pin 38)
  ├── SDA ───────────────────────> GP0 (Pin 1)
  └── SCL ───────────────────────> GP1 (Pin 2)
```

---
