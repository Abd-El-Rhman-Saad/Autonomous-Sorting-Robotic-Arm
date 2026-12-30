# Autonomous Sorting Robotic Arm — 5-DOF Arm with Gripper (6 Servos), Conveyor Integration, Arduino Control & ROS 2 URDF/XACRO Model

<p align="left">
  <img src="https://img.shields.io/badge/Platform-Arduino%20Uno%20R3-00979D?style=for-the-badge&logo=arduino&logoColor=white" alt="Arduino Uno R3" />
  <img src="https://img.shields.io/badge/Language-Embedded%20C%2B%2B-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white" alt="Embedded C++" />
  <img src="https://img.shields.io/badge/Robotics-ROS%202-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2" />
  <img src="https://img.shields.io/badge/Motion%20Planning-MoveIt%202-blueviolet?style=for-the-badge" alt="MoveIt 2" />
  <img src="https://img.shields.io/badge/Simulation-MATLAB%20Simscape%20Multibody-orange?style=for-the-badge&logo=mathworks&logoColor=white" alt="Simscape Multibody" />
  <img src="https://img.shields.io/badge/CAD-Autodesk%20Fusion%20360-red?style=for-the-badge" alt="Autodesk Fusion 360" />
  <img src="https://img.shields.io/badge/Institution-Alexandria%20University-003366?style=for-the-badge" alt="Alexandria University" />
  <img src="https://img.shields.io/badge/License-MIT-green?style=for-the-badge" alt="MIT License" />
</p>

**Evidence level:** bench operation observed qualitatively; simulation files not included; no accuracy metrics.

**Course Project — Electrical Engineering Department, Alexandria University**

A physically built 5-DOF arm with gripper (6 servos) performing IR-triggered pick-and-place (single bin), driven by an Arduino Uno R3 (ATmega328P) and interlocked with a custom MDF conveyor belt. *(Models and CAD files are not included in this repository; MoveIt 2 setup shown in screenshots only, config not included — Design Intent.)*

## Contents

- [1. Team & Authorship](#1-team--authorship)
- [2. Problem Statement & Engineering Constraints](#2-problem-statement--engineering-constraints)
- [3. System Architecture](#3-system-architecture)
- [4. Key Specifications & Parameters](#4-key-specifications--parameters)
- [5. Electrical Architecture & Pin Allocation](#5-electrical-architecture--pin-allocation)
- [6. Firmware Architecture & 6-State Machine](#6-firmware-architecture--6-state-machine)
- [7. Bench Troubleshooting Log](#7-bench-troubleshooting-log)
- [8. Multi-Domain Simulation & URDF/XACRO Model](#8-multi-domain-simulation--urdfxacro-model)
- [9. Demonstration Observations & Results Scope](#9-demonstration-observations--results-scope)
- [10. Limitations](#10-limitations)
- [11. Repository Structure & How to Run](#11-repository-structure--how-to-run)
- [12. Supplementary Media & Excluded Assets](#12-supplementary-media--excluded-assets)
- [13. License & Attribution](#13-license--attribution)

## Specs & Results Summary

| Claim / Subsystem | Classification | Source |
| :--- | :--- | :--- |
| 5-DOF arm + gripper (`6 servos`, pins `3, 5, 6, 9, 10, 11`), IR (`pin 2`), conveyor (`pin 7`), buzzer (`pin 8`), 6 poses, `1500 ms` transitions | `Code-derived` | `SortArm_Autonomous_Operation.ino` |
| `8 links / 7 joints` (`5` continuous + `2` revolute gripper), base mass `0.5758 kg`, STL scale `0.001` | `Code-derived` | `test_description/urdf/test.xacro` |
| Simscape motion-actuated multibody model (`R2024a`) | `Simulation Results` | `sixDOF_for_rotation.slx` *(not included in this repository; team contribution)* |
| RViz URDF visualisation & path-planning preview | `Simulation Results` | `images/ROS2_03_RViz_Motion_Planning.png` |
| IR-triggered pick-and-place (single bin), conveyor halt, qualitative bench operation | `Observed Test Results (qualitative)` | Course demonstration (no numerical accuracy logged) |
| Servo `0°–180°` target travel range & conveyor MDF frame (`54.24 × 9.11 cm`, `4.8 mm`) | `Design Intent` | `Docs/Robotic_Arm_Booklet.pdf` |

---

## 1. Team & Authorship

**Course:** Robotics (EEP 433) — **Course Project — Electrical Engineering Department, Alexandria University** (Faculty of Engineering, Alexandria University)  
**Team:** Team 5 — 8 members  
**Report Date:** 2026

| Team Member | Role |
| :--- | :--- |
| **Abd El-Rhman Muhammad Saad** | Hardware assembly and wiring; diagnosed and resolved arm power-insufficiency; replaced and repaired burned servos; servo calibration; conveyor belt fabrication; conveyor motor repair; debugging Arduino conveyor-control firmware; ROS 2 URDF/XACRO pipeline and RViz visualisation |
| Mariem Mamdouh Ibrahim | Team member — sub-role not itemized in booklet |
| Rowan Tamer Ismail | Team member — sub-role not itemized in booklet |
| Nada Mahmoud Youssef | Team member — sub-role not itemized in booklet |
| Marina Said Botros | Team member — sub-role not itemized in booklet |
| Asmaa Galal Ahmed | Team member — sub-role not itemized in booklet |
| Razan Ramzy Mohammed | Team member — sub-role not itemized in booklet |
| Tasneem Alaa El-Shandidi | Team member — sub-role not itemized in booklet |

> **Note:** Simscape Multibody model (`sixDOF_for_rotation.slx`): team contribution (see course report).  
> **Source:** Team composition verified from `Docs/Robotic_Arm_Booklet.pdf` (Team 5, 8 members). Individual sub-roles for the remaining 7 members are not itemized in the booklet text and are not inferred.

---

## 2. Problem Statement & Engineering Constraints

**Goal:** Design, fabricate, and demonstrate a conveyor-integrated pick-and-place sorting cell using a 5-DOF arm with gripper controlled by an embedded microcontroller, without industrial motion controllers or PLCs.

**Key engineering constraints (source: `Docs/Robotic_Arm_Booklet.pdf`):**
- Microcontroller limited to Arduino Uno R3 (ATmega328P, 16 MHz, no RTOS)
- All 6 servo joints powered from a single regulated 5 V / 20 A external PSU
- Conveyor driven on/off via single digital pin 7 (NPN base switching in firmware; booklet notes an L293D driver variant) — no PWM speed control
- Object discrimination via a single reflective IR optical sensor (binary dark/light threshold, no colour camera)
- Sorting logic limited to two destinations (conveyor pick zone → one sorting bin)

---

## 3. System Architecture

![Bench Photo — Assembled Cell](images/System_01_Assembled_Cell.png)
*Bench photo — assembled sorting cell (phone photograph).*

The cell integrates four subsystems:

1. **Conveyor subsystem** — 4.8 mm MDF frame, 54.24 × 9.11 cm, dual-shaft DC gearmotors (3–6 V), NPN switching stage, reflective IR sensor at the pick checkpoint *(source: `Docs/Robotic_Arm_Booklet.pdf`; DXF cut files: local-only, not included)*
2. **Manipulator subsystem** — 5-DOF articulated serial arm with gripper (6 servos) built from anodized aluminium brackets with 6 servo actuators (metal-gear/digital servos — specific model numbers not itemized in the booklet) and a two-finger mechanical gripper *(source: `Docs/Robotic_Arm_Booklet.pdf`; `Docs/Testing_and_Calibration.xlsx`)*
3. **Embedded control subsystem** — Arduino Uno R3 running a 6-state sequential machine; `Servo.h` PWM generation on pins 3, 5, 6, 9, 10, 11; conveyor NPN driver on pin 7; buzzer on pin 8; IR input on pin 2 *(source: `Firmware/SortArm_Autonomous_Operation/SortArm_Autonomous_Operation.ino`)*
4. **URDF/XACRO model & simulation references** — MATLAB/Simulink Simscape motion-actuated multibody model (`sixDOF_for_rotation.slx`) and ROS 2 URDF/XACRO model exported from Fusion 360 *(models and CAD files are not included in this repository; MoveIt 2 setup shown in screenshots only, config not included — Design Intent)*

---

## 4. Key Specifications & Parameters

All values cited from firmware source, URDF, or booklet; unlogged items are noted explicitly.

| Parameter | Value | Source |
| :--- | :--- | :--- |
| Microcontroller | Arduino Uno R3 (ATmega328P, 16 MHz) | `SortArm_Autonomous_Operation.ino` header |
| Servo power supply | 5 V DC, 20 A switching PSU | `Docs/Robotic_Arm_Booklet.pdf` |
| Servo models (Joints S1, S3–S6) | Metal-gear digital servos (exact model numbers not itemized in booklet) | Unlogged hardware BOM |
| Servo model (Joint S2 — Shoulder) | High-torque servo (exact model number not itemized in booklet) | Unlogged hardware BOM |
| Number of servo channels | 6 (PWM pins 3, 5, 6, 9, 10, 11) | `SortArm_Autonomous_Operation.ino` lines 108–113 |
| IR sensor interface | Active-LOW digital input (pin 2) | `SortArm_Autonomous_Operation.ino` lines 22, 103 |
| Conveyor driver interface | NPN transistor / L293D, pin 7 HIGH = run | `SortArm_Autonomous_Operation.ino` lines 23, 104 |
| Conveyor frame material | 4.8 mm MDF, CNC laser cut | `Docs/Robotic_Arm_Booklet.pdf`; DXF: local-only, not included |
| Conveyor belt dimensions | 54.24 × 9.11 cm | `Docs/Robotic_Arm_Booklet.pdf` |
| Conveyor drive | Dual-shaft DC gearmotors, 3–6 V rated | `Docs/Robotic_Arm_Booklet.pdf` |
| UART baud rate (calibration) | 9600 baud | `SortArm_Joint_Calibration.ino` line 117 |
| `moveSmooth` step size | 1° per 10 ms (ramp rate = 100°/s) | `SortArm_Joint_Calibration.ino` lines 44–53 |
| Home pose debounce delay | 1000 ms (post-cycle restart) | `SortArm_Autonomous_Operation.ino` line 158 |
| Each pick/place pose delay | 1500 ms per state transition | `SortArm_Autonomous_Operation.ino` lines 139–155 |
| Simscape model | `sixDOF_for_rotation.slx` (MATLAB R2024a) | local-only, not included (`sixDOF_for_rotation.slx`) |
| ROS 2 package type | `ament_python`, URDF/XACRO description package | local-only, not included (`package.xml`) |
| URDF base link mass | 0.5758 kg | local-only, not included (`test.xacro` `<mass value="0.575845..."/>`) |
| URDF mesh scale | 0.001 (mm → m conversion) | local-only, not included (`test.xacro` `scale="0.001 0.001 0.001"`) |
| ROS 2 distro tag | Not pinned in `package.xml` (no distro tag specified in package files) | `package.xml` |
| Gripper stall angle (repaired) | 150° (safe clamp limit, down from 170°) | `SortArm_Autonomous_Operation.ino` line 74; booklet troubleshooting §  |
| Gripper open angle | 110° | `SortArm_Autonomous_Operation.ino` lines 52, 96 |

### Joint Pose Matrix

Values below are taken directly from firmware (`SortArm_Autonomous_Operation.ino`), where each `servo_N.write(angle)` call is the definitive source *(note: `Docs/Testing_and_Calibration.xlsx` stores the joint-limit table only; pose cells `B10:G14` are blank and the `S6` limit row is inverted relative to firmware — `OPEN 145` / `CLOSE 110`)*:

| Joint | Servo Model | Home | Pre-Pick | Descent | Grip | Release (Base yaw) | Ungrip |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **S1** (Base Yaw) | Servo (model unlogged) | 90° | 80° | 80° | 80° | 150° | 150° |
| **S2** (Shoulder Pitch) | High-torque servo (unlogged) | 105° | 140° | 110° | 110° | 110° | 110° |
| **S3** (Elbow Pitch) | Servo (model unlogged) | 120° | 110° | 110° | 110° | 110° | 110° |
| **S4** (Wrist Pitch) | Servo (model unlogged) | 30° | 80° | 80° | 80° | 80° | 80° |
| **S5** (Wrist Roll) | Servo (model unlogged) | 90° | 160° | 160° | 160° | 160° | 160° |
| **S6** (Gripper) | Gripper servo (model unlogged) | 120° | 110° (open) | 110° (open) | 150° (clamped) | 150° | 110° (open) |

*Source: `SortArm_Autonomous_Operation.ino` pose functions (lines 36–97).*

---

## 5. Electrical Architecture & Pin Allocation

### Power Architecture

The sorting cell uses a dual-supply common-ground architecture. All six servo motors draw power directly from the external 5 V / 20 A regulated rail. The Arduino Uno shares only logic ground to prevent ground loops and inductive transient coupling during simultaneous multi-servo actuation.

```
+-----------------------------------------------------------------------------------+
|                            POWER ARCHITECTURE                                     |
|                                                                                   |
|  +------------------------+                +--------------------------------+     |
|  | 5 V / 20 A DC Supply   |---[+5V Rail]-->| Servo VCC (S1 through S6)      |     |
|  | (External Regulated)   |---[GND Rail]-+ | Conveyor DC Motor (+)          |     |
|  +------------------------+              | +--------------------------------+     |
|                                          |                                        |
|                                          + [Common Ground Star Point]             |
|                                          |                                        |
|  +------------------------+              | +--------------------------------+     |
|  | Arduino Uno R3 (USB/Vin)|---[GND Pin]-+>| Sensor GND (IR, driver, buzzer)|     |
|  +------------------------+                +--------------------------------+     |
+-----------------------------------------------------------------------------------+
```

### Arduino Pin Allocation

| Arduino Pin | Interface | Connected Device | Function |
| :---: | :---: | :---: | :--- |
| Pin 2 | Digital Input | Reflective IR sensor output | Active-LOW trigger on object detection |
| Pin 3 | PWM | S1 — Base yaw servo | Azimuth rotation 0°–180° |
| Pin 5 | PWM | S2 — Shoulder pitch servo | Vertical elevation 65°–140° |
| Pin 6 | PWM | S3 — Elbow pitch servo | Forearm pitch 0°–180° |
| Pin 7 | Digital Output | NPN transistor / L293D base | HIGH = conveyor run; LOW = conveyor stop |
| Pin 8 | Digital Output | 5 V active buzzer | Audible alert on detection event |
| Pin 9 | PWM | S4 — Wrist pitch servo | Wrist vertical adjustment 0°–180° |
| Pin 10 | PWM | S5 — Wrist roll servo | Axial wrist rotation 0°–180° |
| Pin 11 | PWM | S6 — Gripper servo | Clamp: 110° open → 150° clamped |

*Source: `SortArm_Autonomous_Operation.ino` lines 22–24, 103–113.*

| Wiring Diagram | Bench Wiring Layout |
| :---: | :---: |
| ![Wiring Diagram](images/Hardware_01_Wiring_Schematic.png) | ![Breadboard Wiring](images/Hardware_02_Breadboard_Wiring.png) |

---

## 6. Firmware Architecture & 6-State Machine

The autonomous sorting firmware (`Firmware/SortArm_Autonomous_Operation/SortArm_Autonomous_Operation.ino`) implements a blocking sequential state machine. All servo pose transitions use direct `servo.write()` with fixed 1500 ms `delay()` per state.

```
            +-------------------------------------------+
            |          System Boot / setup()            |
            | - Attach 6 Servo PWM pins (3,5,6,9,10,11)|
            | - Configure IR (INPUT), Motor/Buzzer OUT  |
            | - homePosition(1500 ms)                   |
            | - conveyorPin HIGH (start conveyor)       |
            +------------------+------------------------+
                               |
                               v
+---------------------------------> <------------------------------------+
|                               |                                        |
|                               v                                        |
|           +-----------------------------------------+                |
|           |         STATE 0: Idle / Running          |                |
|           |  conveyorPin HIGH | homePosition(100) + IR|               |
|           +-----------------------------------------+                |
|                               |  [irVal == LOW]                       |
|                               v                                        |
|           +-----------------------------------------+                |
|           |      STATE 1: Braking & Alert            |                |
|           |  conveyorPin LOW | buzzerPin HIGH 200 ms  |                |
|           +-----------------------------------------+                |
|                               |                                        |
|                               v                                        |
|           +-----------------------------------------+                |
|           |      STATE 2: Pre-Pick Alignment         |                |
|           |  pickPosition_1(1500 ms)                 |                |
|           |  S1=80 S2=140 S3=110 S4=80 S5=160 S6=110|                |
|           +-----------------------------------------+                |
|                               |                                        |
|                               v                                        |
|           +-----------------------------------------+                |
|           |      STATE 3: Descent & Clamping         |                |
|           |  pickPosition_2(1500 ms) → S2 drops 110° |                |
|           |  gripPosition(1500 ms)   → S6 closes 150°|                |
|           +-----------------------------------------+                |
|                               |                                        |
|                               v                                        |
|           +-----------------------------------------+                |
|           |      STATE 4: Transfer to Bin            |                |
|           |  releasePosition(1500 ms) → S1 pivots 150°|               |
|           |  ungripPosition(1500 ms)  → S6 opens 110°|                |
|           +-----------------------------------------+                |
|                               |                                        |
|                               v                                        |
|           +-----------------------------------------+                |
|           |      STATE 5: Reset & Resume             |                |
|           |  homePosition(1500 ms) | delay(1000 ms)  |                |
|           |  conveyorPin HIGH (restart conveyor)     |                |
+---------------------------<---+-----------------------------------------+
```

*All angle values and timing confirmed directly from `SortArm_Autonomous_Operation.ino` pose functions (lines 36–97, 121–158).*

### `moveSmooth` Trajectory Interpolator

Defined in `Firmware/SortArm_Joint_Calibration/SortArm_Joint_Calibration.ino` (lines 41–54) and used during calibration to prevent mechanical shock and inrush current spikes:

```cpp
void moveSmooth(Servo &servo, int targetAngle) {
  int currentAngle = servo.read();
  if (currentAngle < targetAngle) {
    for (int i = currentAngle; i <= targetAngle; i++) {
      servo.write(i);
      delay(10);        // 10 ms per 1-degree step → 100°/s max ramp rate
    }
  } else {
    for (int i = currentAngle; i >= targetAngle; i--) {
      servo.write(i);
      delay(10);
    }
  }
}
```

*Source: `SortArm_Joint_Calibration.ino` lines 41–54.*

> **Note:** `moveSmooth` is implemented in the calibration sketch. The autonomous operation sketch (`SortArm_Autonomous_Operation.ino`) uses direct `servo.write()` with fixed delays rather than the ramp interpolator. The two sketches are independent.

---

## 7. Bench Troubleshooting Log

Three hardware bottlenecks observed during physical bench testing *(note: the course booklet p. 24–25 records gripper stall, servo overheating/replacements, and low-torque angle droop as ongoing qualitative issues; exact stall-current and manufacturer torque figures are not logged in the booklet)*:

```
[Issue 1 — Gripper Servo Overheating / Stall (Joint S6)]
Observation: Commanding S6 toward 170° caused the jaw to stall against a
             rigid payload, leading to thermal overheating and servo replacement.
Action:      Replaced damaged servo and lowered the firmware clamp limit to
             150° clamp command (Code-derived); stall current not measured.

[Issue 2 — Shoulder Torque Deficit & Angle Sag (Joint S2)]
Observation: At horizontal extension, gravitational cantilever torque
             exceeded the original actuator capability, causing angle sag
             and chatter.
Action:      Replaced Joint S2 with a higher-torque servo (model/datasheet
             rating not logged in booklet) and elevated S2 to 140° in
             pre-pick before descending to 110°.

[Issue 3 — Supply Voltage Dips on Multi-Servo Motion]
Observation: Simultaneous servo motion on a shared rail caused supply dips
             and controller resets during bench testing.
Action:      Isolated servo power onto a dedicated 5 V / 20 A external supply
             with shared logic ground, and added moveSmooth() ramping in the
             calibration sketch.
```

---

## 8. Multi-Domain Simulation & URDF/XACRO Model

### 8.1 MATLAB Simscape Multibody

**File:** `sixDOF_for_rotation.slx` (MATLAB R2024a, 0.30 MB — local-only / not included in this repository)  
**Demo video:** MATLAB R2024a screen capture (21.24 MB — local-only / not included in this repository)

The Simscape Multibody model is a motion-actuated multibody model of the 5-DOF arm with gripper (6 servos) under gravity ($g = [0, 0, -9.81]\ \text{m/s}^2$). It uses rigid-body transforms representing physical link lengths, revolute joint subsystems with Simulink-PS Converter input (angle commands) and PS-Simulink Converter output (torque/angle feedback), and a physical network solver with automatic stiff integration.

**Simscape Physical Network Overview** *(panoramic `1875×253` view — displayed full width; full-resolution diagram documented in `Docs/Robotic_Arm_Booklet.pdf`, §8.1)*:

<img src="images/Simscape_01_Multibody_Model.png" width="100%" alt="Simscape Multibody Model" />

**Joint Actuation Subsystem:**

<img src="images/Simscape_02_Joint_Subsystem.png" width="520" alt="Simscape Joint Subsystem" />

> **Simulation Results:** The Simscape model demonstrates forward kinematics and gravitational loading of each link (team contribution). Quantitative torque or angle output data are not tabulated in the booklet; the model is a design-reference tool with no claim of hardware-equivalent performance.

### 8.2 ROS 2 URDF/XACRO Model

**Package:** `test_description/` (local-only / not included in this repository)  
**Package type:** `ament_python` (source: `package.xml`)  
**Key dependencies:** `xacro`, `rviz2`, `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui`, `urdf`, `ros2launch` (source: `package.xml`)  
**URDF mesh format:** STL at 0.001 scale (millimetres → metres), **8 links / 7 joints** (`5` continuous + `2` revolute gripper) exported from Fusion 360 (source: `test.xacro`)

Pipeline:
1. SolidWorks/Onshape CAD assembly → Autodesk Fusion 360 (joint axis assignment, local Z-rotation vectors)
2. Fusion 360 URDF exporter → `test.xacro` + per-link STL meshes with inertial tensors computed from CAD geometry
3. MoveIt 2 Setup Assistant → planning groups (`arm` and `gripper`), virtual joint world frame, Self-Collision Matrix
4. RViz + `demo.launch.py` → KDL/OMPL inverse kinematics, collision-free path synthesis

| Fusion 360 → URDF Export | MoveIt 2 Setup Assistant | RViz Trajectory Planning |
| :---: | :---: | :---: |
| ![Fusion 360 URDF](images/ROS2_01_Fusion360_URDF_Export.png) | ![MoveIt Setup](images/ROS2_02_MoveIt_Setup_Assistant.png) | ![RViz Trajectory](images/ROS2_03_RViz_Motion_Planning.png) |

> **Simulation Results (ROS 2):** MoveIt 2 setup shown in screenshots; config not included (Design Intent). Models and CAD files are not included in this repository. Build status (`colcon build`) and runtime launch on a target ROS 2 distro are not run-checked in this repository. Package name is `test_description` (default Fusion 360 exporter name retained to preserve XACRO paths).

---

## 9. Demonstration Observations & Results Scope

The system was physically assembled and tested on hardware. Performance observations below are qualitative only — no numerical accuracy percentages were measured or recorded.

| Observation | Description | Source |
| :--- | :--- | :--- |
| Pick-and-place cycle | Arm successfully executes the 6-state sorting sequence on reflective objects detected by the IR sensor | Hardware test; `Docs/Robotic_Arm_Booklet.pdf` |
| Conveyor stop response | Conveyor halts upon IR LOW trigger before arm begins descent | Hardware test |
| Sorting reliability | Reliable at moderate conveyor speeds; decreases at higher conveyor speeds (insufficient dwell time at pick checkpoint) | Hardware test; `Docs/Robotic_Arm_Booklet.pdf` |
| Gripper performance | Repeatable grip with compliant foam pads at 150° command; grip consistency NOT quantified | Hardware test |
| Power isolation | Eliminating shared servo/Arduino supply resolved brownout resets | Hardware test; `Docs/Robotic_Arm_Booklet.pdf` |

**Hardware test videos:** Local-only / not included in this repository (see §12 for GitHub size limitations).

![Servo & Hardware Bench Setup](images/Lab_01_Hardware_Prototype.jpg)
*Servo & hardware bench setup during assembly and testing.*

![Mechanical Design](images/System_02_Mechanical_Design.png)
![Conveyor Design](images/System_03_Conveyor_Design.png)
![Kinematic Axes](images/Kinematics_01_Joint_Axes_Angles.png)

---

## 10. Limitations

1. **No quantitative accuracy metrics:** Object sorting accuracy was not measured with a numerical percentage. Performance is described qualitatively.
2. **Single sorting bin:** The current firmware sorts all detected objects to one fixed destination. Multi-class colour/shape discrimination is not implemented.
3. **Binary IR sensing only:** Object detection uses a single reflective IR threshold (dark vs. light); no vision, colour camera, or weight sensing is implemented.
4. **Blocking state machine:** `SortArm_Autonomous_Operation.ino` uses sequential `delay()` calls. No RTOS, interrupt-driven scheduling, or real-time control loop is used.
5. **`moveSmooth` not in autonomous firmware:** Smooth trajectory interpolation is only available in the calibration sketch; the autonomous sketch uses direct `servo.write()` with fixed delays.
6. **Fixed trajectory, no IK:** The embedded firmware uses experimentally calibrated fixed joint angles. No real-time inverse kinematics is computed on the Arduino.
7. **Conveyor speed not controlled:** No PWM speed control is implemented for the conveyor drive motor (on/off switching only).
8. **ROS 2 build not run-checked:** `colcon build` and RViz launch have not been run-checked in this repository, and the MoveIt config package (`SRDF` / `demo.launch.py`) is not included. Package name `test_description` is a Fusion exporter default.
9. **Simscape results not tabulated:** The Simscape Multibody motion-actuated multibody model demonstrates prescribed joint motion and gravitational loading; quantitative output data are not tabulated in the booklet.
10. **Individual sub-roles of 7 team members:** Specific contributions of each of the 7 non-lead team members are not itemized in the booklet text — noted explicitly in §1.
11. **Large media files excluded from GitHub:** Local-only videos (not included) range from 2.36 MB to 37.63 MB; the MATLAB demo video is 21.24 MB. Files over 50 MB cannot be pushed without Git LFS. See §12.

---

## 11. Repository Structure & How to Run

```
Autonomous-Sorting-Robotic-Arm/
├── Firmware/
│   ├── SortArm_Autonomous_Operation/
│   │   └── SortArm_Autonomous_Operation.ino   # Main autonomous sorting sketch (6-state machine)
│   └── SortArm_Joint_Calibration/
│       └── SortArm_Joint_Calibration.ino      # Interactive UART calibration & moveSmooth utility
├── Docs/
│   ├── Robotic_Arm_Booklet.pdf                # Official academic team report (PDF)
│   └── Testing_and_Calibration.xlsx           # Servo joint limit and pose matrix spreadsheet
├── images/                                    # README documentation figures
│   ├── System_01_Assembled_Cell.png
│   ├── System_02_Mechanical_Design.png
│   ├── System_03_Conveyor_Design.png
│   ├── Hardware_01_Wiring_Schematic.png
│   ├── Hardware_02_Breadboard_Wiring.png
│   ├── Kinematics_01_Joint_Axes_Angles.png
│   ├── Simscape_01_Multibody_Model.png
│   ├── Simscape_02_Joint_Subsystem.png
│   ├── ROS2_01_Fusion360_URDF_Export.png
│   ├── ROS2_02_MoveIt_Setup_Assistant.png
│   ├── ROS2_03_RViz_Motion_Planning.png
│   └── Lab_01_Hardware_Prototype.jpg
├── (local-only archive excluded via .gitignore) # Supplementary models, CAD & videos not included in repository
│   ├── conveyer/                              # DXF laser-cut files for conveyor frame (all_parts.dxf, all_parts_4.8mm-1.dxf)
│   ├── Matlab/                                # Simscape .slx model + MATLAB R2024a demo video
│   ├── Media/                                 # Real hardware test photos and videos (Snapchat, VID, MVIMG)
│   └── ROS Simulation/fusion to URDF output/ # Full ROS 2 URDF/XACRO description package + STL meshes
├── .gitignore
├── LICENSE
└── README.md
```

### Running the Autonomous Firmware

1. Open `Firmware/SortArm_Autonomous_Operation/SortArm_Autonomous_Operation.ino` in Arduino IDE.
2. Select **Board: Arduino Uno** and the correct COM port.
3. Upload the sketch. The arm moves to home pose and the conveyor starts automatically.
4. Place an object on the conveyor. When the IR sensor triggers (LOW), the system halts the belt, picks the object, transfers it, and resumes.

### Running the Calibration Firmware

1. Open `Firmware/SortArm_Joint_Calibration/SortArm_Joint_Calibration.ino` in Arduino IDE.
2. Upload the sketch. Open **Serial Monitor** at **9600 baud**.
3. Enter joint angle commands, e.g. `A 90 B 120 C 60 D 50 E 90 F 120` (letters A–F map to joints S1–S6).
4. Each joint moves smoothly via `moveSmooth()`. Use this to map mechanical limits before running autonomous mode.

### Simscape & ROS 2 URDF/XACRO Model Availability

Models and CAD files (`.slx`, `URDF/XACRO`, `DXF`) are not included in this repository (local-only, not included). Screenshots in `images/` document the Simscape model and MoveIt 2 setup (Design Intent); MoveIt 2 config files are not included.

---

## 12. Supplementary Media & Excluded Assets

Raw demonstration videos, high-resolution mobile photographs, laser-cut DXF backups, and supplementary archive files are stored outside active Git tracking via `.gitignore` (local-only, not included). Lightweight engineering sources are kept in-tree as documented above.

---

## 13. License & Attribution

**Course Project — Electrical Engineering Department, Alexandria University** (Faculty of Engineering, Alexandria University — Robotics `EEP 433`, 2026).

Code and hardware design documentation in this repository are shared for academic and educational reference under the [MIT License](LICENSE). Project code, hardware design, and course documentation are the work of **Team 5** and are shared with team attribution.

---

<p align="left">
  <a href="https://linkedin.com/in/Abd-El-Rhman-Saad">
    <img src="https://img.shields.io/badge/LinkedIn-Abd--El--Rhman%20Saad-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn" />
  </a>
  <a href="https://github.com/Abd-El-Rhman-Saad">
    <img src="https://img.shields.io/badge/GitHub-Abd--El--Rhman--Saad-181717?style=for-the-badge&logo=github&logoColor=white" alt="GitHub" />
  </a>
  <a href="mailto:abdelrhmanmsaad22@gmail.com">
    <img src="https://img.shields.io/badge/Email-abdelrhmanmsaad22%40gmail.com-D14836?style=for-the-badge&logo=gmail&logoColor=white" alt="Email" />
  </a>
</p>
