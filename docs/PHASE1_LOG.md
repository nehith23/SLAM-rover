# Phase 1 — Calibration & Wiring Log

**Target:** 1.5-2 weeks | Concepts: sensor calibration, embedded comms, PWM motor control

## Status

**This Session Summary:**
- IMU verification: ✅ DONE
- ROS 2 Humble: ✅ installed on Linux
- Soldering iron + wire stripper: 🚚 ordered, in transit
- **NEW BLOCKER:** Chassis design — zero files exist yet

### ✅ Completed

- **IMU Verification (Software)**
  - I2C scanner ran successfully
  - MPU6050 confirmed at address 0x68
  - Serial comms working

- **ESP32 Power Rail**
  - 3V3 and GND columns established on mini breadboard
  - Measured 3.27V under load — acceptable
  - Multimeter workflow solidified (continuity vs. resistance, mini-breadboard column isolation understood)

- **MPU6050 IMU Wiring & Validation**
  - VCC → 3V3, GND → GND
  - SDA → D21, SCL → D22 (GPIO 21, 22 are ESP32's I2C pins)
  - **Bug caught and fixed:** Initial attempt put SDA/SCL on D22/D23; continuity testing caught this *before* power-on — avoided damage
  - Ready for software verification (I2C scanner)

- **Multimeter Proficiency**
  - Continuity mode located and tested
  - Resistance measurement understood
  - Mini-breadboard layout (isolated 5-hole columns, no dedicated power rails) verified through hands-on testing

### ⏳ Critical Blocker — Chassis Design

**Base design chosen:** `pliam1105/3D-Printed-ROS-SLAM-Robot` (MIT license, GitHub)
- Reason: well-tested SLAM robot, encoder odometry architecture matches your EKF design, CAD source available for modification

**Required redesigns before chassis print:**

1. **Motor Mount (Resize for N20)**
   - Base design built for larger 12V motors; N20 is smaller (~22mm length, ~12mm diameter)
   - Must resize mounting brackets and axle holes
   - Action: Download base STL, measure N20 geometry, redesign in Fusion 360
   - Platform: Windows or Mac (no native Linux Fusion 360)
   - Status: not started

2. **Camera + IMU Mount (Design from Scratch)**
   - Base design is LiDAR-only; no camera or IMU brackets exist
   - Requirements:
     - Rigid, zero-flex (mount tolerance directly affects SLAM accuracy — see TECHNICAL_NOTES.md)
     - Forward-facing cameras (stereo or mono)
     - IMU co-mounted with fixed relative transform (measure in Phase 1, hard-code in TF tree)
   - Action: Design rigid bracket assembly mounting to chassis frame
   - Platform: Windows or Mac (Fusion 360)
   - Status: not started

3. **Motor Selection — ENCODER-EQUIPPED CRITICAL**
   - Your architecture (EKF fusion) depends on wheel encoder odometry feeding prediction
   - Base design assumes encoders; so must yours
   - Action: Order N20 + integral encoder (48 or 64 CPR typical), NOT bare motors
   - Add to BOM: motor + encoder + gearbox ratio (to be measured on receipt)
   - Status: not started

### ⏳ Blocked / Not Yet Started

- **TB6612FNG Motor Driver**
  - Board arrived without pins soldered
  - **Blocker:** need soldering iron (not yet purchased)
  - Pin assignment already planned:
    - VCC → 3V3, STBY → 3V3 (standby enable)
    - GND → GND
    - PWMA → D2, AIN1 → D4, AIN2 → D5 (motor A)
    - B-channel pins (motor B) deferred until second motor needed
  - Continuity check planned before power-on (established protocol)

- **I2C Scanner Sketch (Software)**
  - **Blocker:** Arduino IDE + ESP32 board package not yet installed
  - Target: Linux machine (Alienware), not Windows
  - Will verify I2C comms with IMU at ~100 kHz
  - Once installed, check:
    - `Wire.begin()` on D21/D22
    - MPU6050 default I2C address: 0x68
    - Read WHO_AM_I register (0x75) should return 0x68

## Next Session Options

**Option A (chassis CAD path — now critical):**
1. Download `pliam1105/3D-Printed-ROS-SLAM-Robot` from GitHub
2. Review base design STLs, identify motor mount and overall frame geometry
3. Boot Windows or Mac, open Fusion 360
4. Redesign motor mounts for N20 (smaller, different axle hole)
5. Design camera+IMU bracket assembly (rigid, forward-facing)
6. Export STLs, validate fit with dry parts (if printed base available)
7. Once soldering iron arrives: motor driver soldering + breadboard wiring can happen in parallel

**Option B (software path — secondary, lower priority now):**
1. Boot Linux machine
2. Install Arduino IDE (apt-based or from arduino.cc)
3. Install ESP32 board package (Board Manager → esp32 → version TBD)
4. Load I2C scanner sketch to ESP32
5. Open Serial Monitor, confirm `MPU6050 found at 0x68`

**Option B (hardware path):**
1. Purchase soldering iron + solder
2. Solder 38 pins to TB6612FNG breakout
3. Continuity-test all pin-to-pad connections before breadboard insertion
4. Seat motor driver on breadboard, verify 3V3/GND/signal routing

**Why both exist in parallel:** Option B's components (motors) won't arrive until after chassis is printed and measured, so no rush. Option A unblocks the software validation that both projects need.

---

## Hardware Wiring Schematic (Current State)

```
┌─────────────────────────────────────────────────────────────────┐
│                      Mini Breadboard 1                           │
│                                                                   │
│  [ 3V3 Rail ]    [ GND Rail ]                                    │
│       │                │                                          │
│       ├─ ESP32 pin 3V3 │                                          │
│       │                │                                          │
│       └─ (reserved for MPU6050 VCC)                              │
│                        │                                          │
│  [ MPU6050 Breakout ]  │                                          │
│  ┌──────────────────┐  │                                          │
│  │ VCC ─────────────┤──┘                                          │
│  │ GND ─────────────┼─────────── ESP32 GND                       │
│  │ SDA ─────────────┼─────────── ESP32 D21 (GPIO 21)             │
│  │ SCL ─────────────┼─────────── ESP32 D22 (GPIO 22)             │
│  │ (AD0, INT unused)│                                            │
│  └──────────────────┘                                            │
│                                                                   │
└─────────────────────────────────────────────────────────────────┘

[ TB6612FNG Motor Driver ] — not yet soldered, will occupy breadboard row X-Y
   Planned wiring (once pins soldered):
   - VCC/STBY → 3V3
   - GND → GND
   - PWMA → D2, AIN1 → D4, AIN2 → D5
   - (Motor B pins deferred)
```

## Bill of Materials — Phase 1

| Part | Status | Notes |
|---|---|---|
| ESP32 DevKitC-32D | ✅ In hand | WROOM-32D, 38-pin |
| MPU6050 IMU (GY-521) | ✅ In hand | Wired, awaiting I2C scan |
| Mini breadboards ×2 | ✅ In hand | Isolated columns, no power rails |
| Dupont jumpers (M-M, M-F, F-F) | ✅ In hand | Sufficient for current wiring |
| TB6612FNG breakout | ✅ In hand | No pins soldered — needs iron |
| Multimeter (AstroAI AM33D) | ✅ In hand | Continuity/resistance mode tested |
| Soldering iron | 🚚 In transit | Needed before motor driver goes live |
| Arduino IDE | ✅ Installed | Linux setup done (I2C scanner verified) |
| ESP32 board package | ✅ Installed | I2C scanner passed |
| N20 motors + encoders | ❌ Not ordered yet | **CRITICAL** — encoder-equipped, not bare |
| Fusion 360 | ✅ Available | On Windows/Mac machine (not Linux) |
| Chassis base design | ❌ Not downloaded yet | pliam1105 repo, MIT license |

---

## Known Issues & Gotchas

### Multimeter Continuity Testing
- Confirmed: continuity beep = ~0.1Ω (good connection)
- High resistance (no beep) = open circuit
- Mini-breadboards have isolated columns; jumpers in separate columns are not connected

### I2C Address Conflicts
- MPU6050 default: 0x68
- AD0 pin ties to GND (ours is untied, floating — may default to 0x68 or 0x69)
- Will verify with I2C scanner; if issues, tie AD0 to GND explicitly

### Arduino IDE Board Selection
- Do NOT use "ESP32 Dev Module" if a more specific "ESP32 DevKitC" or "WROOM-32D" profile exists
- Current board: likely matches "ESP32" or "DOIT ESP32 DEVKIT V1" profiles
- TBD after board package install — may need to test multiple options

---

## LinkedIn Content (Phase 1 Writeup)

**Planned angle:** Wiring+verification, the bug catch (SDA/SCL on wrong pins), and why continuity testing before power-on matters.

**Key points:**
- "Caught a potential short before it happened" (saves credibility)
- IMU calibration workflow: datasheet → wiring → multimeter check → software scan
- Mini-breadboard gotchas (isolated columns) aren't obvious until hands-on
