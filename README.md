# 🔭 E-Tech LiDAR — Open Source Scanning Laser Rangefinder

> **A fully open-source, triangulation-based 2D LiDAR system built from scratch — custom PCB, 3D-printed housing, STM32 firmware, and ROS integration. Designed for robotics, autonomous navigation, and SLAM applications.**

---

## 📌 Table of Contents

1. [What is a LiDAR?](#1-what-is-a-lidar)
2. [How Triangulation Works](#2-how-triangulation-works)
3. [Project Overview & Goals](#3-project-overview--goals)
4. [Hardware Architecture](#4-hardware-architecture)
5. [Bill of Materials (BOM)](#5-bill-of-materials-bom)
6. [Day 1 — PCB Electronics Assembly](#6-day-1--pcb-electronics-assembly)
7. [Day 1 — Optics Assembly](#7-day-1--optics-assembly)
8. [Day 1 — Laser Power & Optical Alignment](#8-day-1--laser-power--optical-alignment)
9. [Day 2 — Encoder Ring Assembly & Signal Validation](#9-day-2--encoder-ring-assembly--signal-validation)
10. [Day 2 — Firmware Upload & Initial Tests](#10-day-2--firmware-upload--initial-tests)
11. [Day 2 — Motor Pulley Mechanism & Rotation Speed](#11-day-2--motor-pulley-mechanism--rotation-speed)
12. [Day 3 — Laser Unit Validation](#12-day-3--laser-unit-validation)
13. [Day 3 — Calibration with SciDAVis](#13-day-3--calibration-with-scidavis)
14. [Day 3 — ROS Integration & Driver Improvement](#14-day-3--ros-integration--driver-improvement)
15. [Miniaturisation Roadmap](#15-miniaturisation-roadmap)
16. [UART Communication Protocol](#16-uart-communication-protocol)
17. [Contributing & Documentation Standards](#17-contributing--documentation-standards)
18. [License](#18-license)

---

## 1. What is a LiDAR?

**LiDAR** stands for **Light Detection and Ranging**. It is a remote sensing technology that uses laser pulses to measure distances to objects in the surrounding environment. The sensor emits laser light, which bounces off surfaces and returns to the detector. By precisely measuring the time of flight or the geometric shift of the returned beam, the system calculates the exact distance to each surface point it illuminates.

In its scanning form — which is what this project implements — the laser and detector assembly rotates continuously (360°), building up a dense 2D ring of distance measurements called a **point cloud**. This ring of data describes the geometry of the environment in a single horizontal plane, like a radar sweep, but with centimetre-level precision.

### Why LiDAR Matters for Robotics

In the field of autonomous mobile robotics, LiDAR is one of the most important sensors available. It enables robots to:

- **Localise themselves** within a space using SLAM (Simultaneous Localisation and Mapping).
- **Detect obstacles** in real time, regardless of lighting conditions, making it superior to cameras in dark or high-contrast environments.
- **Navigate autonomously** by building and maintaining maps of the environment.
- **Plan collision-free paths** for both mobile robots and autonomous vehicles.

Commercial LiDAR units (such as the SICK LMS 200 or Velodyne HDL-64E) can cost thousands of dollars and are not accessible to individual researchers, students, or small robotics teams. This project was born out of the need for a **sub-$35 open-source alternative** that sacrifices minimal performance while being fully reproducible.

---

## 2. How Triangulation Works

This LiDAR does **not** use time-of-flight (ToF) measurement, which requires extremely precise nanosecond timing hardware. Instead, it uses **optical triangulation** — a technique that is simpler, cheaper, and very effective at short to medium ranges (up to ~4 metres).

### Principle of Operation

```
         Laser
           |
           |  (beam)
           ↓
        [Object]  ← reflected light
           ↓
    [M12 Lens 16MP 1/3"]
           ↓
    [TSL1401CL Linear Image Sensor]
           ↓
    [STM32 reads pixel position]
           ↓
    [Distance calculated via geometry]
```

Here is what happens step by step:

1. The **780 nm IR laser** emits a narrow, focused beam toward the target object.
2. The object reflects a portion of that light back toward the sensor head.
3. The **M12 lens** focuses the reflected light onto the **TSL1401CL linear image sensor**, which has 128 pixels arranged in a line.
4. Depending on how far away the object is, the focused laser dot lands on a **different pixel position** on the sensor. A close object produces a reflection that hits one side of the sensor; a distant object shifts it toward the other side.
5. The **STM32 microcontroller** reads the pixel array, finds the position of the brightest pixel (the laser dot), and converts that pixel position into a distance value using a pre-calculated or calibrated geometric formula.

The mathematical relationship between pixel position **p** and distance **d** is approximately:

```
d = f * B / (p - p0)
```

Where:
- `f` = focal length of the lens
- `B` = baseline distance between laser and lens centre
- `p0` = pixel offset for a reference distance
- `p` = measured pixel position

This formula is refined during the **SciDAVis calibration phase** described in Step 13.

---

## 3. Project Overview & Goals

| Parameter | Value |
|---|---|
| Measurement method | Optical triangulation |
| Rotation speed | 5 rotations per second (5 RPS) |
| Angular resolution | 2° per measurement (180 measurements per rotation) |
| Maximum range | ~4 metres |
| Accuracy | ~5 cm at 2 m, ~10 cm at 3 m |
| Laser wavelength | 780 nm (near-IR) |
| MCU | STM32F030F4P6 |
| Image sensor | TSL1401CL (128-pixel linear array) |
| Power | 3.3 V regulated via TPS76333 |
| Interface | UART serial |
| Target platform | ROS (Robot Operating System) |
| Estimated component cost | Under $35 USD (excluding shipping) |

The project is structured as a **3-day hands-on build sprint** followed by ongoing firmware, calibration, and documentation work. All hardware files (PCB Gerbers, 3D models, BOM) and all software (firmware, ROS driver, calibration utilities) are maintained openly on GitHub.

---

## 4. Hardware Architecture

The LiDAR system is composed of two main physical subsystems:

### 4.1 Scanning Head (Rotating)

This is the part that spins. It carries all the optical and sensing electronics. It contains:

- **Main PCB** — the custom-designed circuit board you are assembling, carrying the STM32, TSL1401CL, TPS76333 voltage regulator, 8 MHz crystal oscillator, bypass capacitors, and all supporting passives.
- **M12 Lens (16MP 1/3" format)** — a wide-aperture, short focal-length machine vision lens mounted in a threaded M12 holder directly above the TSL1401CL sensor. The lens can be focused by rotating it on its thread.
- **3D-printed laser holder** — a precision-angled bracket that holds the 780 nm IR laser at approximately 11–12 degrees from the optical axis of the lens. This angle is the geometric baseline for triangulation.
- **IR laser module (780 nm)** — a compact laser diode torch. The power level is adjustable and must be tuned carefully to maximise signal intensity on the TSL1401CL without saturating it.
- **Slip ring** — a rotary electrical connector that passes 5 V power and UART signals between the spinning head and the stationary base without tangling wires.
- **Encoder disk** — a small disk with precisely spaced holes (or slots), fixed to the PCB holder, used to generate a reference pulse once per revolution for zero-angle detection and RPM calculation.

### 4.2 Stationary Base

This is the fixed platform that supports and drives the scanning head. It contains:

- **Base plate** — machined from 5 mm acrylic or 3D-printed, drilled to accept the ball bearing.
- **Ball bearing** — the main structural element. The scanning head's PCB holder sits on the inner race of this bearing, allowing low-friction, high-speed rotation.
- **DC motor** — a small hobby-grade DC motor mounted to the base plate.
- **Rubber belt + pulley** — transmits rotational force from the motor shaft to the PCB holder, achieving the target 5 RPS.
- **Optical encoder sensor (RPI-352)** — a slotted optical interrupter mounted on the base plate, aligned to read the holes in the encoder disk as the head rotates.
- **Motor driver PCB** — a small secondary board (can be cut from the main PCB panel in the v1.1 design) containing a DC-DC buck converter that supplies a stable, regulated voltage to the motor.

---

## 5. Bill of Materials (BOM)

Below is the primary component list. The full BOM with part numbers and supplier links is maintained in the `TotalBOM` file in this repository.

| # | Component | Description | Qty |
|---|---|---|---|
| 1 | STM32F030F4P6 | ARM Cortex-M0 MCU, TSSOP-20, 48 MHz | 1 |
| 2 | TSL1401CL | 128-pixel linear CCD image sensor | 1 |
| 3 | TPS76333 | 3.3 V LDO voltage regulator | 1 |
| 4 | Crystal 8 MHz | SMD crystal oscillator for MCU clock | 1 |
| 5 | IR Laser 780 nm | Compact near-IR laser diode module | 1 |
| 6 | M12 Lens 16MP 1/3" | Machine vision lens for triangulation | 1 |
| 7 | M12 Lens Holder | Threaded M12 mount, PCB-compatible | 1 |
| 8 | Slip Ring | 6-wire, for passing power/signal to rotating head | 1 |
| 9 | Encoder RPI-352 | Slotted optical interrupter sensor | 1 |
| 10 | DC Motor | 3–6 V hobby DC motor | 1 |
| 11 | Rubber Belt | For motor-to-holder power transmission | 1 |
| 12 | Ball Bearing | Main rotary bearing for scanning head | 1 |
| 13 | IR Interference Filter | Bandpass filter at 780 nm (optional but recommended) | 1 |
| 14 | Custom PCB | Designed in KiCad, manufactured via PCBWay | 1 |
| 15 | 3D Printed Parts | PCB holder, laser holder, base plate | 1 set |
| 16 | SMD Passives | Resistors, capacitors, connectors | Assorted |

> **Note:** Where a component value is not listed above, refer to the schematic in the `/PCB` directory of this repository. All Gerber files for ordering the PCB from your preferred manufacturer (e.g., PCBWay, JLCPCB) are also located there.

---

## 6. Day 1 — PCB Electronics Assembly

> **Objective:** Solder all SMD and through-hole components onto the main PCB and verify power rails before proceeding to optics.

### 6.1 Tools Required

- Temperature-controlled soldering iron (preferably with a fine chisel or conical tip)
- Solder paste or 63/37 rosin-core solder wire (0.5 mm recommended for SMD work)
- Flux pen or liquid flux (no-clean)
- Fine-tip tweezers
- Magnifying glass or USB microscope
- Multimeter

### 6.2 Component Placement Order

Always solder from the **smallest and lowest-profile components first**, progressing to larger ones. This prevents previously-soldered taller components from interfering with your iron or tweezers.

**Recommended sequence:**

**Step 1 — Passive SMD components (resistors and capacitors)**

Begin with all 0402 and 0603 resistors and capacitors. These are the voltage dividers, bypass capacitors, and pull-up/pull-down resistors that support the active ICs. Apply a small amount of solder to one pad, place the component with tweezers, reflow that one side, then solder the second pad. Check orientation is correct (polarity matters for electrolytic and tantalum capacitors).

**Step 2 — TPS76333 Voltage Regulator**

The TPS76333 is a low-dropout linear regulator that supplies a stable 3.3 V to the MCU and sensor from the 5 V slip ring input. It comes in a small SOT-23-5 package. Align it carefully with the silk-screen marking and solder each pin individually. Verify the output with a multimeter before proceeding — a missing or reversed regulator will destroy the MCU.

> 📷 *Photo suggestion: Add a close-up photo of the TPS76333 footprint on your PCB with the IC correctly placed.*

**Step 3 — 8 MHz Crystal Oscillator**

The STM32F030 requires an external crystal for accurate timing, especially since the LiDAR's distance calculations depend on the precise timing of the sensor readout cycle. The 8 MHz SMD crystal is a two-terminal device and has no polarity. Solder it flat against the PCB surface and ensure the two load capacitors specified in the schematic (typically 12–18 pF) are also populated nearby.

**Step 4 — TSL1401CL Linear Image Sensor**

This is the most technically challenging component to solder manually. The TSL1401CL is a 128-pixel linear CCD sensor in an SOIC-8-like package, **but its solder pads are located underneath the body** rather than on the sides. This is effectively a bottom-terminated package.

Recommended approach:
1. Apply solder paste to the PCB pads using a syringe or stencil.
2. Place the TSL1401CL carefully, ensuring the sensor window faces upward and the orientation marker (pin 1 dot) aligns with the silkscreen.
3. Use a reflow oven or hot air rework station to solder it. Do not attempt to iron-drag solder this component — you risk solder bridges underneath.
4. After cooling, inspect with a USB microscope or dental mirror to verify all 8 pads have made contact.

> ⚠️ **Critical note:** The TSL1401CL is sensitive to electrostatic discharge (ESD). Handle with ESD-safe gloves or a grounded wrist strap. Avoid touching the transparent sensor window.

> 📷 *Photo suggestion: Add a photo showing the TSL1401CL placed on the PCB with the sensor window clearly visible.*

**Step 5 — STM32F030F4P6 MCU**

The STM32F030F4P6 is a 20-pin TSSOP package ARM Cortex-M0 microcontroller. It has a 0.65 mm pin pitch, which requires a steady hand and good flux technique.

1. Apply liquid flux to all 20 pads on the PCB.
2. Place the IC, aligning pin 1 (marked with a dot on the IC body) with the matching indicator on the silkscreen.
3. Tack two corner pins to hold the chip in place, check alignment again, then solder all remaining pins.
4. Inspect each pin under magnification for solder bridges. If bridges exist, apply additional flux and drag lightly with the iron tip to wick the solder apart.
5. Clean the board with isopropyl alcohol (IPA) and a soft brush to remove flux residue.

> 📷 *Photo suggestion: Show both the soldered TSL1401CL and STM32F030 on the same PCB board, with an inset showing the TSSOP pin alignment.*

**Step 6 — Connectors and Miscellaneous**

Solder the 3.5 mm jack connector used for the SWD programmer (ST-Link) connection. Also solder any power input pads, UART pads, and the motor board connector if included. Refer to the PCB schematic in `/PCB/schematic.pdf` for exact net names and pin assignments.

### 6.3 Post-Assembly Electrical Checks

Before applying power for the first time, perform these checks:

- **Continuity check:** With a multimeter in continuity mode, verify there are no solder bridges between VCC and GND on the power rails.
- **Resistance check:** Measure resistance between 3.3 V and GND — it should be several kilohms or more (not near zero, which would indicate a short).
- **Visual inspection:** Under magnification, inspect all IC pins, especially the TSL1401CL and STM32.
- **Power-up check:** Apply 5 V via the slip ring pads and measure the output of the TPS76333 — it should read 3.28–3.32 V.

---

## 7. Day 1 — Optics Assembly

> **Objective:** Mount the IR laser, lens, and all optical components onto the PCB and its 3D-printed housing in the correct geometric configuration for triangulation.

### 7.1 Understanding the Optical Geometry

Before assembling the optics, it is essential to understand why the geometry matters so much. In a triangulation LiDAR:

- The **lens** defines a fixed "viewing axis" pointing straight ahead.
- The **laser** is angled at approximately **11–12 degrees** from the lens axis.
- This angle creates the baseline distance `B` between where the laser beam exits and where the lens optical centre is located.
- Any deviation from this designed angle will directly cause systematic distance measurement errors across all ranges.

Therefore, the 3D-printed laser holder is not just a convenience — it is a precision optical component. Treat it accordingly.

### 7.2 Assembling the Lens and Holder

1. **Install the M12 lens holder** onto the PCB. The lens holder is a threaded brass insert that mounts directly over the TSL1401CL sensor. Ensure the holder is pressed flush against the PCB surface and secured — a tilted holder will cause the focal plane to land at an angle across the sensor pixels, blurring the laser dot image.

2. **Thread the M12 lens** into the holder. Do not fully tighten it yet — the lens will be focused precisely in Step 8. Leave it slightly loose so it can rotate freely on its threads.

3. If you are using an **IR interference bandpass filter** (strongly recommended for outdoor or mixed-light use), install it now between the lens and the sensor. The filter is a glass disk that passes only wavelengths near 780 nm and blocks ambient white light, fluorescent light, and sunlight — all of which would otherwise saturate the sensor and corrupt distance measurements.

> 📷 *Photo suggestion: Photo of the M12 lens holder installed on the PCB, with the lens partially threaded in.*

### 7.3 Mounting the Laser Holder and Laser

1. **3D-print the laser holder** if not already done. The STL file is located at `/3D_Models/laser_holder_v1.0.stl`. Print in PLA or PETG at 0.2 mm layer height, 30% infill minimum. The part must be dimensionally accurate, so calibrate your printer's extrusion multiplier before printing.

2. **Seat the IR laser module** into the laser holder. The laser module is a small cylindrical torch-style package. Press it firmly into the cylindrical bore of the holder. Secure with hot-melt adhesive or a small dab of UV-cure glue. Ensure the laser aperture faces forward (toward the expected target area) and is not blocked by glue.

3. **Mount the laser holder to the PCB** using two M3 screws at the designated mounting holes. The holder positions the laser at the pre-calculated 11–12 degree offset angle relative to the lens axis. Do not modify this angle at this stage.

> 📷 *Photo suggestion: Side-by-side comparison of empty laser holder and holder with laser installed. Then a photo of the complete PCB assembly with lens and laser holder both mounted.*

---

## 8. Day 1 — Laser Power & Optical Alignment

> **Objective:** Tune the laser output power for optimal signal on the TSL1401CL, align the laser angle, and focus the lens to produce a sharp dot image on the sensor.

### 8.1 Laser Power Regulation

The IR laser module's output power must be set carefully. Too little power and the sensor cannot detect the reflected dot at longer ranges. Too much power and the sensor saturates, causing the peak-finding algorithm to fail (the pixel array will show a wide, flat-topped plateau instead of a sharp peak).

The laser power is controlled by adjusting the current through the laser module, typically via a resistor or trimmer potentiometer in the drive circuit. Using the PC monitoring utility (described in Step 10), observe the live pixel readout from the TSL1401CL while pointing the LiDAR at a white wall approximately 1–2 metres away:

- **Ideal:** A single sharp Gaussian-shaped peak covering 3–6 pixels, with the peak amplitude reaching approximately 70–85% of the sensor's full-scale output.
- **Underdriven:** A very low, barely visible peak that is difficult for the firmware to detect reliably.
- **Overdriven:** A wide, flat-topped peak or a "clip" at the maximum ADC value — this means the sensor is saturated and distance readings will be incorrect.

> 📷 *Photo suggestion: Screenshot of the PC utility showing three conditions: underdriven (flat line), correctly driven (sharp peak), and overdriven (clipped plateau).*

### 8.2 Lens Focusing

With the laser power roughly set:

1. Point the assembled PCB (without the full housing) at a flat white surface approximately 1.5–2 metres away.
2. Open the PC monitoring utility and observe the live pixel array display.
3. **Rotate the M12 lens** slowly on its threads — one direction will sharpen the laser dot image (narrow the peak), the other will blur it (widen the peak).
4. Continue rotating until the peak is as narrow and sharp as possible — ideally 2–4 pixels wide at the 50% amplitude level.
5. Once the optimal focus position is found, **lock the lens** using the set-screw on the lens holder. This screw presses against the lens barrel and prevents it from rotating. If your lens holder does not have a set-screw hole, apply a thin ring of thread-locking compound (e.g., Loctite 243) to the lens threads.

> 📷 *Photo suggestion: Two screenshots of the PC utility side-by-side: unfocused (wide blurry peak) vs. focused (sharp narrow peak).*

### 8.3 Laser Angle Alignment

The angle of the laser beam relative to the lens axis determines the triangulation baseline and therefore the sensitivity and range of the sensor. The 3D-printed holder provides the gross angle, but fine alignment is done using a small M3 adjustment screw that presses against the bottom of the laser holder, slightly tilting the laser up or down.

1. Position the LiDAR to face a target at **maximum intended range** (3–4 metres away). It is important to align at maximum range because angle errors produce larger pixel-position errors at longer distances.
2. Observe the pixel position of the peak in the PC utility.
3. Adjust the laser alignment screw and observe how the peak position shifts.
4. Maximise the **amplitude** of the received signal, not the position — the highest amplitude means the laser beam is perfectly intersecting the lens's field of view, maximising the number of photons hitting the sensor.
5. Once maximum signal amplitude is achieved, lock the screw in place.

> ⚠️ **Safety note:** The 780 nm laser is in the near-infrared range and **is not visible to the naked eye**, but it can still cause permanent retinal damage. Never look directly into the laser aperture. Use a camera (most smartphone cameras can see 780 nm IR) to verify beam presence and direction instead.

---

## 9. Day 2 — Encoder Ring Assembly & Signal Validation

> **Objective:** Install the optical encoder system, verify that it produces a clean, reliable signal, and confirm the firmware can correctly detect zero-angle crossings.

### 9.1 The Role of the Encoder

The encoder system solves a fundamental problem in scanning LiDAR: knowing **which direction** the sensor is pointing at any given moment. Without angular reference, the distance measurements cannot be assigned to a bearing, making the data useless for mapping.

The encoder in this system consists of two parts:

- **Encoder disk:** A circular disk with **15 evenly spaced holes** or slots around its perimeter (plus one missing slot or a different-sized slot for the index/zero position). This disk is glued to the PCB holder and rotates with the scanning head.
- **Encoder sensor (RPI-352):** A slotted optical interrupter fixed to the stationary base plate. As the encoder disk rotates, the holes pass through the beam of the RPI-352, generating a series of pulses. The firmware counts these pulses to track angular position.

The index hole (different from the others) generates a distinct pulse once per revolution — this is the **zero-angle reference** that tells the firmware when a new scan begins.

### 9.2 Mechanical Assembly

1. Print or obtain the encoder disk. The drawing file is at `/Files/Encoder_ring.png`. If you are machining it from metal (aluminium is ideal), use a CNC drill press or laser cutter for the 15 hole positions. The holes must be evenly spaced at 24 degrees apart (360° / 15 = 24°) for correct angular resolution between encoder pulses.

2. **Glue the encoder disk** to the PCB holder using a thin layer of cyanoacrylate (super glue) or epoxy. Ensure it is centred — an off-centre disk will produce uneven spacing between pulses and corrupt angular position tracking.

3. **Mount the RPI-352 encoder sensor** to the main base plate at the correct radial position to align with the holes in the disk. The sensor must be positioned so the encoder disk's holes pass cleanly through its slot without touching the sides.

> 📷 *Photo suggestion: Top-down photo of the encoder disk glued to the PCB holder, with the RPI-352 sensor visible on the base plate.*

### 9.3 Signal Validation

Before running the full firmware, write or flash a simple **encoder test program** onto the STM32 that does nothing except blink the onboard LED each time an encoder pulse is received. This is an extremely valuable diagnostic step.

1. Flash the encoder test firmware.
2. Manually rotate the PCB holder by hand (before the motor belt is installed).
3. Observe the LED — it should blink 15 times per complete revolution, with a slightly different blink pattern (or an additional blink) for the index pulse.
4. Connect an oscilloscope to the encoder output pin and verify the pulse train. You are looking for:
   - Clean, square-wave transitions with minimal noise or ringing.
   - Consistent pulse widths and spacing.
   - No false pulses between the actual holes.

> ⚠️ **Known issue:** UART communication activity on the STM32 can inject electrical noise onto the encoder signal line. If the oscilloscope shows noise-induced false pulses coinciding with UART transmissions, add a 100 nF decoupling capacitor close to the encoder sensor's power pins and a 10 kΩ pull-up resistor on the signal line.

> 📷 *Photo suggestion: Oscilloscope screenshot showing a clean encoder pulse train with 15 evenly spaced pulses per revolution.*

---

## 10. Day 2 — Firmware Upload & Initial Tests

> **Objective:** Flash the production firmware onto the STM32, confirm data output over UART, and observe live sensor data in the PC monitoring utility.

### 10.1 Programming Setup

The STM32F030F4P6 is programmed using **SWD (Serial Wire Debug)** via an ST-Link V2 programmer, connected through the 3.5 mm jack connector on the PCB.

**Required tools:**
- ST-Link V2 programmer (widely available online for under $5)
- STM32CubeProgrammer or ST-Link Utility software (free from STMicroelectronics)
- The compiled firmware binary from this repository at `/Firmware/OpenSimpleLidar.bin`

**Programming steps:**

1. Connect the ST-Link V2 to your PC via USB.
2. Connect the ST-Link SWD pins (SWDIO, SWDCLK, GND, 3.3 V) to the corresponding pads on the 3.5 mm jack connector. The pin mapping is documented in the schematic at `/PCB/schematic.pdf`.
3. Open STM32CubeProgrammer and connect to the target MCU.
4. Load the firmware binary and click "Download."
5. After a successful flash, disconnect the programmer and power-cycle the PCB.

### 10.2 Verifying UART Output

The firmware communicates distance measurement data to a host computer over UART at 115200 baud. To verify correct operation:

1. Connect the LiDAR's UART TX/RX lines to a USB-UART bridge (e.g., CP2102 or CH340).
2. Open a serial terminal (PuTTY, CoolTerm, or the Arduino Serial Monitor) at 115200 baud, 8N1.
3. You should see a continuous stream of framed binary data packets. The packet format is described in detail in [Section 16 — UART Communication Protocol](#16-uart-communication-protocol).

### 10.3 Using the PC Monitoring Utility

The `LidarScanningTest` PC utility (source and binary located in `/PC_Utility/`) provides a real-time visual display of:

- The raw 128-pixel signal from the TSL1401CL for each measurement (useful for diagnosing optical alignment and laser power)
- A circular "radar-style" plot of the full 360° scan distance data
- UART packet statistics for verifying data integrity

> 📷 *Photo suggestion: Screenshot of the LidarScanningTest utility showing both the pixel signal display and the radar plot, with the LiDAR scanning a room.*

---

## 11. Day 2 — Motor Pulley Mechanism & Rotation Speed

> **Objective:** Install the motor drive system, route the rubber belt, and verify the scanning head reaches and maintains the target rotation speed of 5 RPS (300 RPM).**

### 11.1 Motor Installation

1. Mount the DC motor onto the base plate using M2 or M3 screws. The motor should be positioned so its pulley shaft is at the correct distance from the PCB holder's belt groove.
2. Install the motor pulley onto the motor shaft. If a press-fit pulley is supplied, use a small flat punch and hammer to seat it fully; it should not wobble.
3. Route the rubber belt over both the motor pulley and the groove around the PCB holder's lower rim.
4. Check belt tension — it should have very slight slack (approximately 1–2 mm of deflection when pressed midway between the two pulleys). Too tight and it will overload the motor; too loose and it will slip.

### 11.2 Motor Power Supply (Buck Converter)

The motor is powered by a dedicated DC-DC buck converter circuit. In PCB revision v1.1, this motor PCB is integrated as a separate section of the main PCB panel that is cut off before assembly and wired in as a separate board.

- Input: 5 V from the power supply
- Output: Adjustable, set to achieve 5 RPS. Start at approximately 3.0–3.5 V and increase gradually.

### 11.3 Measuring Rotation Speed

Using the encoder signal and a simple firmware diagnostic, measure the actual rotation speed:

1. The firmware counts the number of complete revolutions per second using the encoder's index pulse.
2. This data is included in the UART output packets (see protocol documentation).
3. Adjust the buck converter output voltage until the firmware reports **4.8–5.2 RPS**.

> 📷 *Photo suggestion: Photo showing the motor, rubber belt, and PCB holder pulley groove. Ideally a time-lapse or long-exposure photo showing the rotating head.*

---

## 12. Day 3 — Laser Unit Validation

> **Objective:** Confirm the fully assembled LiDAR (head + base + motor + encoder) functions correctly as an integrated unit before beginning calibration.**

### 12.1 Full Assembly Integration Test

With all subsystems assembled and individually verified, conduct a complete integration test:

1. Power up the system (5 V supply, minimum 1 A current rating).
2. Confirm the motor spins and the scanning head reaches approximately 5 RPS.
3. Confirm the encoder signal is clean (no missed pulses visible in the firmware's RPM counter).
4. Confirm the PC utility receives a full 360° scan frame with plausible distance values.

### 12.2 Diagnostic Checklist

| Test | Expected Result | Pass/Fail |
|---|---|---|
| 3.3 V rail present | 3.28–3.32 V at VCC pin | |
| Motor spinning | Smooth, consistent rotation | |
| Encoder pulses | 15 pulses/rev, clean waveform | |
| UART data stream | Continuous, no dropped frames | |
| Laser dot visible on sensor | Sharp peak in PC utility | |
| Distance reading at 1 m | 90–110 cm reported | |
| Distance reading at 2 m | 180–220 cm reported | |

> 📷 *Photo suggestion: Full assembled LiDAR on a tabletop, powered on, with a computer running the PC utility alongside it.*

---

## 13. Day 3 — Calibration with SciDAVis

> **Objective:** Derive a precise mathematical calibration curve mapping raw pixel position to true physical distance, using controlled reference measurements.**

### 13.1 Why Calibration is Necessary

The geometric formula `d = f * B / (p - p0)` is an approximation. In practice, small manufacturing variations in the lens, laser holder, PCB layout, and soldering cause the actual pixel-to-distance relationship to deviate slightly from the ideal theoretical curve. Calibration corrects for these real-world imperfections by empirically measuring the sensor response at known distances and fitting a correction curve.

### 13.2 Calibration Procedure

1. **Set up a calibration target:** A flat white wall or a piece of matte white paper taped to a vertical surface works perfectly. The surface should be perpendicular to the LiDAR's measurement axis.

2. **Record pixel position at known distances:** Point the LiDAR at the calibration target and record the peak pixel position reported by the sensor at the following distances (minimum):

   | Distance (cm) | Measured Pixel Position |
   |---|---|
   | 30 | |
   | 50 | |
   | 75 | |
   | 100 | |
   | 150 | |
   | 200 | |
   | 250 | |
   | 300 | |

3. **Enter data into SciDAVis:** SciDAVis is a free, open-source scientific data analysis application (download at `https://scidavis.sourceforge.net`). Create a table with two columns: `distance_cm` and `pixel_position`. Enter your measured pairs.

4. **Plot the data:** Create an XY scatter plot with pixel position on the X axis and true distance on the Y axis.

5. **Fit a curve:** Apply a non-linear curve fit. The expected model is `d = A / (p - B) + C`, which is a hyperbolic function. SciDAVis can fit this automatically. Record the best-fit values of A, B, and C.

6. **Update the firmware:** Open `/Firmware/src/lidar_math.c` and update the calibration constants `CALIB_A`, `CALIB_B`, and `CALIB_C` with your fitted values. Recompile and reflash the firmware.

7. **Verify calibration:** Re-measure at several distances and confirm the reported values now match the true distances within the expected accuracy (±5 cm at 2 m).

> 📷 *Photo suggestion: Screenshot of SciDAVis showing the calibration data table, scatter plot, and the fitted curve overlay.*

---

## 14. Day 3 — ROS Integration & Driver Improvement

> **Objective:** Install and test the ROS LiDAR driver node, run a SLAM test, and improve the driver based on observed performance.**

### 14.1 ROS Driver Overview

The ROS driver node (located in `/ROS/opensimplelidar_ros/`) reads UART packets from the LiDAR, converts the raw measurements into a standard `sensor_msgs/LaserScan` ROS message, and publishes it on the `/scan` topic. This makes the LiDAR compatible with standard ROS navigation packages including:

- **Hector SLAM** — for 2D mapping without odometry
- **GMapping** — for 2D SLAM with odometry
- **AMCL** — for localisation on a known map
- **move_base** — for autonomous navigation

### 14.2 Installation

```bash
# Clone the repository into your catkin workspace
cd ~/catkin_ws/src
git clone https://github.com/YOUR_USERNAME/etech-lidar.git

# Install dependencies
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y

# Build the workspace
catkin_make

# Source the workspace
source devel/setup.bash
```

### 14.3 Launching the Driver

```bash
# Set the correct serial port (check dmesg after connecting USB-UART adapter)
roslaunch opensimplelidar_ros lidar.launch port:=/dev/ttyUSB0

# In a second terminal, verify the LaserScan topic
rostopic echo /scan
```

### 14.4 Running Hector SLAM

```bash
# Launch Hector SLAM with the LiDAR
roslaunch opensimplelidar_ros hector_slam.launch

# Open RViz for visualisation
rosrun rviz rviz -d $(rospack find opensimplelidar_ros)/rviz/lidar.rviz
```

### 14.5 Known Issues & Improvement Areas

| Issue | Root Cause | Proposed Fix |
|---|---|---|
| Occasional dropped scan frames | UART buffer overflow at high scan rate | Increase host serial buffer size; reduce scan rate to 3 RPS in dense environments |
| Noise in low-reflectivity returns | Weak signal from dark surfaces | Implement signal quality threshold — discard measurements with peak amplitude below configurable minimum |
| ~2° angular jitter | Encoder resolution (15 holes) too low | Increase encoder disk holes to 36 (10° resolution) or use a quadrature encoder |
| Distance reading stops at 4 m | Laser power and lens aperture limitation | Increase laser drive current (while staying within safe limits); upgrade to faster lens |

> 📷 *Photo suggestion: RViz screenshot showing a room map generated by Hector SLAM using the E-Tech LiDAR. Also a photo of the LiDAR mounted on a robot platform.*

---

## 15. Miniaturisation Roadmap

> The current version of E-Tech LiDAR is a development platform optimised for ease of assembly, debugging, and iteration. The following section outlines a systematic roadmap for reducing the physical size in future hardware revisions.**

### 15.1 Current Dimensions (Approximate)

| Dimension | Current Value |
|---|---|
| Scanning head diameter | ~80 mm |
| Total assembly height | ~120 mm |
| PCB area | ~60 × 50 mm |
| Motor + base plate area | ~120 × 120 mm |

### 15.2 PCB Miniaturisation

The biggest gains in size reduction come from shrinking the main PCB. Key strategies:

**Switch to a smaller MCU package:** The STM32F030F4P6 in TSSOP-20 can be replaced by the STM32F030F4U6 in a QFN-20 (3 × 3 mm) package — saving approximately 40% of MCU footprint area. However, QFN soldering requires a stencil and reflow oven.

**Integrate the motor driver:** In the current design, the motor driver is a separate PCB. Integrating a small H-bridge IC (such as the DRV8833 or TB6612FNG) directly onto the main PCB eliminates the separate motor board entirely.

**Use 0201 passives:** Upgrading from 0402 to 0201 passives halves the footprint of all resistors and capacitors. This requires a stencil-and-reflow assembly process.

**Multi-layer PCB:** Moving from the current 2-layer PCB to a 4-layer PCB allows power and ground planes to be internal layers, freeing up the top and bottom copper layers for signal routing and reducing the required PCB area by 25–35%.

### 15.3 Optics Miniaturisation

**Shorter focal length lens:** Using a lens with a shorter focal length allows the M12 lens-to-sensor distance to be reduced, compressing the vertical height of the scanning head.

**Custom laser driver:** Replacing the off-the-shelf laser torch module with a bare laser diode (TO-18 package) and an integrated constant-current driver IC (e.g., MAX3740) would reduce the optical module from ~15 mm diameter to ~5 mm diameter.

**Integrated lens + sensor module:** Several industrial machine vision manufacturers offer combined lens-sensor modules that integrate the image sensor and lens in a single 10 × 10 mm package, eliminating the separate M12 holder.

### 15.4 Mechanical Miniaturisation

**Replace ball bearing with oilite bronze bushing:** For lower-speed operation (≤5 RPS), a sintered bronze bushing can replace the ball bearing at a fraction of the size and weight.

**Direct-drive motor:** Eliminating the rubber belt and pulley by using a brushless DC motor with an integrated encoder (such as a BLDC hub motor) would remove three separate components and significantly reduce assembly complexity.

**3D-printed single-piece housing:** Redesigning the housing as a single injection-moulded or SLA-printed enclosure (rather than multiple printed parts assembled with screws) would reduce the part count and improve mechanical rigidity.

### 15.5 Target Specifications for Next Version

| Parameter | Current | Target (v2.0) |
|---|---|---|
| Scanning head diameter | 80 mm | 45 mm |
| Total height | 120 mm | 60 mm |
| PCB area | 60 × 50 mm | 35 × 30 mm |
| Component cost | ~$35 | ~$25 |
| Assembly time | ~8 hours | ~4 hours |

---

## 16. UART Communication Protocol

The LiDAR sends data to the host computer over UART at **115200 baud, 8 data bits, no parity, 1 stop bit (8N1)**.

Each data packet corresponds to one measurement point (one angular position). Packets are transmitted continuously at the rate determined by the rotation speed and angular resolution settings.

### Packet Structure

```
Byte 0:    0xFA         — Start byte (frame sync marker)
Byte 1:    0xXX         — Index (0x00–0xB3 for 180 measurements per revolution)
Byte 2–3:  Speed [LSB, MSB] — Rotation speed in RPM × 64
Byte 4–5:  Distance [LSB, MSB] — Distance in mm
Byte 6–7:  Intensity [LSB, MSB] — Signal quality (peak amplitude)
Byte 8–9:  Checksum [LSB, MSB] — CRC16 over bytes 0–7
```

### Parsing Example (Python)

```python
import serial
import struct

port = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)

while True:
    # Wait for start byte
    byte = port.read(1)
    if byte == b'\xfa':
        packet = byte + port.read(9)  # Read remaining 9 bytes
        if len(packet) == 10:
            start, index, speed, distance, intensity, checksum = struct.unpack('<BBHHHh', packet)
            angle_deg = index * 2.0  # 2 degrees per index step
            distance_m = distance / 1000.0  # Convert mm to metres
            print(f"Angle: {angle_deg:.1f}°  Distance: {distance_m:.3f} m  Quality: {intensity}")
```

---

## 17. Contributing & Documentation Standards

This project follows an open development model. Contributions in the form of hardware improvements, firmware patches, ROS driver updates, calibration improvements, and documentation additions are all welcome.

### How to Contribute

1. **Fork** this repository on GitHub.
2. Create a **feature branch**: `git checkout -b feature/improved-encoder`
3. Make your changes, ensuring all code is commented and all hardware changes are accompanied by updated schematics or 3D models.
4. **Document your change** in the appropriate section of this README or in a new file under `/docs/`.
5. Submit a **Pull Request** with a clear description of what changed and why.

### Documentation Standards

All build logs, test results, and improvement notes should follow this format when added to this repository:

```markdown
## [Log Entry Title]
**Date:** YYYY-MM-DD
**Author:** Your Name

### What Was Done
[Describe the activity in detail — at least 2–3 paragraphs.]

### Results
[Describe what you observed, measured, or produced.]

### Images
![Description of image](./images/YYYYMMDD_description.jpg)

### Next Steps
[Describe what comes next as a result of this activity.]
```

> All photos should be added to the `/images/` directory and named with the format `YYYYMMDD_description.jpg`.

---

## 18. License

This project is released under the **MIT License**. You are free to use, modify, and distribute all hardware designs, firmware, and software in this repository for any purpose, including commercial use, provided that the original copyright notice is retained.

See the `LICENSE` file in the root of this repository for the full license text.

---

<div align="center">

**E-Tech LiDAR — Built from scratch. Open by design.**

*If this project helped you, please consider starring the repository and sharing it with others in the robotics community.*

</div>
