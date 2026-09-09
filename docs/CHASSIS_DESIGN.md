# Chassis Design Plan

**Status:** Design phase, blocking prints  
**Base design:** `pliam1105/3D-Printed-ROS-SLAM-Robot` (MIT license)  
**CAD platform:** Fusion 360 on Windows/Mac (not Linux)  
**Target print start:** Once redesigns finalized and STLs validated

---

## Why This Base Design

- **Tested SLAM architecture:** differential drive + wheel encoders + EKF (matches your stack)
- **MIT license:** can modify and redistribute
- **Encoder integration:** base design already assumes encoder odometry → `/odom` topic
- **Active community:** GitHub issues, CAD files available, design rationale documented

---

## Three Required Modifications

### 1. Motor Mount — Resize for N20

**Current state:** Base design uses larger 12V motors (typical dimensions ~35mm length, ~20mm diameter).

**N20 specs (typical):**
- Length: ~22 mm (shaft to back of motor)
- Diameter: 12 mm
- Shaft diameter: 2 mm (varies by encoder model)
- Encoder output shaft: ~2-3 mm diameter, extends ~5-10 mm

**Redesign checklist:**
- [ ] Download base STL (motor mount component)
- [ ] Measure base mounting hole spacing and axle hole diameter
- [ ] Design new mounting bracket: adjustable clamp or new mount plate
- [ ] Ensure axle hole (typically 4-6 mm diameter in base) sized for N20's 2 mm shaft + wheel hub collar
- [ ] Add encoder cable routing: encoder PCB must clear chassis frame
- [ ] Test fit: mock up with base frame or print one test bracket
- [ ] Export STL with 2 variants (left + right, or symmetric)

**Success criterion:** N20 motor + encoder sits flush, axles align, encoder cable doesn't pinch.

---

### 2. Camera + IMU Mount (Design from Scratch)

**Current state:** Base design is LiDAR-only; no optical sensors.

**Your requirements:**
- **Rigidity:** non-flexing, <0.5 mm tolerance (mount wobble = SLAM feature distortion)
- **Camera:** forward-facing, horizontal plane, lens optical axis parallel to robot's motion
- **IMU:** fixed relative position to camera (measure in Phase 1, publish in TF tree)
- **Cables:** routing clearance (USB camera, IMU I2C wires don't interfere)
- **Accessibility:** can remove for testing without disassembling chassis

**Design approach:**
1. **Bracket:** rigid aluminum angle or 3D-printed composite (rigid resin + carbon fiber, or PLA+ with thick walls)
2. **Positioning:** typically mounted on front or top of chassis:
   - Front: camera sees obstacles first, simpler SLAM (monocular)
   - Top: camera looks down at floor (unusual for monocular, useful for dense mapping)
3. **Extrinsics (measure after print):**
   - Distance from wheel center (x, y, z) in meters
   - Rotation offset (pitch, roll, yaw)
   - Hard-code into ROS 2 launch file's TF tree

**Design checklist:**
- [ ] Sketch mounting location on base frame (Fusion 360 assembly)
- [ ] Design bracket: camera holder + IMU holder, single rigid piece
- [ ] Camera specs: Logitech C270, ~26 mm diameter lens ring
- [ ] IMU (MPU6050): GY-521 breakout, ~20×16 mm PCB
- [ ] Allow 50 mm clearance for USB cable exit (C270's cable is stiff)
- [ ] Add cable tie slots (zip ties to secure wires)
- [ ] 3D print test bracket first (before committing to full assembly)
- [ ] Verify zero-flex: hand-push on bracket, no visible movement

**CAD output:** mount_bracket.STL, dimensions +/- 0.5 mm tolerance

---

### 3. Motor Selection — Encoder-Equipped N20 (Not Bare)

**Why this matters (EKF requirement):**
Your Phase 3 EKF fuses three sensor streams:
1. IMU (100 Hz, drift-prone)
2. Wheel encoders (10-50 Hz, slow drift, needs acceleration)
3. SLAM pose (5-20 Hz, tracking loss risk)

The filter's process model assumes odometry (`/odom`) is fed by wheel encoders. Without encoders, you have no odometry baseline → EKF cannot validate SLAM or correct IMU drift → Phase 3 tuning will be impossible.

**Motor + Encoder Spec:**

| Spec | Value | Notes |
|---|---|---|
| Motor type | N20 / TT gear motor | 3-6V, ~200-300 RPM typical |
| Encoder type | Magnetic or optical | Integral (built into motor), NOT external |
| Counts per rotation (CPR) | 48 or 64 | Most common; verify on purchase |
| Gearbox ratio | TBD on receipt | Measure: input (motor shaft) RPM vs. output (wheel) RPM |
| Output shaft diameter | 2-3 mm | Depends on encoder; measure to design wheel hub |
| Voltage rating | 3-6V | Match your ESP32's 3V3 rail + battery voltage |
| Quantity | 2 (+ 1 spare) | Left + right wheels, keep 1 spare |

**Shopping checklist:**
- [ ] Verify encoder equipped (not bare N20s)
- [ ] Confirm encoder is integrated (not separate sensor to glue on)
- [ ] Check output shaft specifications
- [ ] Note motor RPM (no-load vs. rated load)
- [ ] Confirm datasheet includes encoder pinout (typically 3 wires: +5V/GND/signal)
- [ ] Request sample encoders before committing to 10-unit batch

**BOM addition:**
```
2x N20 motor + integral encoder (48 CPR, 1:100 gearbox typical)
  Cost: ~$8-12 per unit
  Supplier: DF Robot, Pololu, or AliExpress (check reviews)
  Lead time: check before ordering
```

---

## CAD Workflow (Windows/Mac)

### Step 1: Prepare Base Design

```bash
# On Linux, download the repo
cd ~/Desktop/"SLAM Rover"/cad
git clone https://github.com/pliam1105/3D-Printed-ROS-SLAM-Robot.git
# Or download ZIP from GitHub, extract to cad/

# Move to Windows/Mac for Fusion 360 work
```

### Step 2: Fusion 360 Modifications

1. Open base assembly in Fusion 360
2. Import N20 motor dimensions (datasheet PDF or model)
3. Modify motor mount:
   - Scale bracket hole spacing
   - Adjust axle hole diameter
   - Add encoder cable routing
4. Add new camera + IMU mount:
   - Insert Logitech C270 model (find on GrabCAD or sketch dimensions)
   - Position at front/top of chassis
   - Create bracket for rigid attachment
5. Verify assembly (no interference, all parts clear each other)
6. Export three STLs: `motor_mount_left.stl`, `motor_mount_right.stl`, `camera_imu_bracket.stl`

### Step 3: Validate Designs

- [ ] Measure base frame dimensions (capture from PDF datasheet or base STL)
- [ ] Check motor mount clearance (motors don't hit wheels or caster)
- [ ] Check camera sightline (front-facing, can see at least 45° forward)
- [ ] Verify cable paths (USB camera, I2C IMU, motor power don't cross)
- [ ] Estimate print time and filament (Bambu Studio preview)

### Step 4: Print Strategy

Once STLs finalized:
1. **Print order:** motor_mount_left → motor_mount_right → camera_imu_bracket → base_frame (last, biggest print)
2. **Settings:** PLA+ orange, 0.2mm layer height, 15% infill (motor mounts can be lower; bracket must be rigid, so higher infill)
3. **Dry assembly:** before printing all parts, print one motor mount + bracket, test fit with real motors and camera
4. **Tolerances:** ±0.3-0.5 mm typical for Bambu A1 at these settings

---

## Print Timeline Estimate

| Component | Dimensions (approx) | Time | Notes |
|---|---|---|---|
| Motor mount (each) | 50×40×30 mm | 2-4 hrs | 2 copies needed |
| Camera+IMU bracket | 80×50×40 mm | 3-5 hrs | Rigid, thicker walls |
| Base frame | 200×150×100 mm | 12-20 hrs | Largest; schedule early |
| Wheels (if printing) | 60 mm diameter | 6-8 hrs | 2 copies |
| **Total** | — | ~30-50 hrs | Can be parallelized with soldering iron arrival |

---

## Immediate Next Steps

1. **Download repo:** `pliam1105/3D-Printed-ROS-SLAM-Robot` from GitHub
2. **Review base design:** open STLs in a viewer (MeshLab, Cura, or Fusion 360), understand overall geometry
3. **Boot Windows/Mac machine**, open Fusion 360
4. **N20 motor research:** find exact supplier with encoder-equipped variant, verify specs
5. **Start redesign:** begin motor mount CAD (simpler than bracket, good warm-up)
6. **Parallel:** Once soldering iron arrives, can solder motor driver while CAD work progresses

---

## Risk Factors & Mitigation

| Risk | Impact | Mitigation |
|---|---|---|
| Motor mount doesn't fit N20 after print | 3-day reprint cycle | Print test mount first (2-4 hrs), before full assembly |
| Camera not rigidly mounted (flex) | SLAM accuracy degraded | Use thicker walls in bracket design, test by hand-push |
| Encoder cable routing forgotten | Cable pinch/damage | Sketch cable paths before printing; add 5mm clearance zones |
| Motors/encoders don't arrive in time | Print blocked | Order encoder motors **immediately**, 2-week lead time typical |
| Fusion 360 learning curve | Design delays | Start with motor mount (simpler geometry), bracket is more complex |

