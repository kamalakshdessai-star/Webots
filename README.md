# RGB Object Sorting Using Cobot Integration — Webots

A Webots-based robotic sorting simulation that integrates a **UR5e collaborative robot (cobot)**, RGB camera recognition, a Robotiq 3-finger gripper, distance sensing, and joint position feedback to perform automated colour-based object sorting.

The system follows a deterministic **perception → decision → grasp → rotate → release → return** workflow. Objects travelling on a conveyor are detected using the UR5e-mounted camera, their RGB values are extracted, and the robot selects a predefined joint-space target corresponding to the detected colour.

---

## Project Overview

The objective of this project is to simulate an industrial-style robotic sorting cell in **Webots**, where a UR5e cobot identifies coloured objects and places them into designated sorting locations.

The simulated workcell contains:

* **UR5e robotic arm**
* **Robotiq 3-finger gripper**
* **RGB camera mounted on the robot**
* **Distance sensor**
* **Wrist joint position sensor**
* **Conveyor belt**
* **Multiple coloured objects**
* **Three sorting crates**
* **Webots physics-based simulation**

The controller is implemented in **C using the Webots API**.

The robot operates using a finite state machine consisting of five states:

```text
WAITING
   ↓
GRASPING
   ↓
ROTATING
   ↓
RELEASING
   ↓
ROTATING_BACK
   ↓
WAITING
```

---

## Key Features

### RGB-Based Object Recognition

The UR5e has a camera attached to its tool slot. Webots camera recognition is enabled so that the controller can retrieve the colour information of detected objects.

The controller extracts the RGB components:

```c
a = objects[i].colors[3*j];
b = objects[i].colors[3*j+1];
c = objects[i].colors[3*j+2];
```

These values are then used to determine which sorting trajectory should be executed.

The simulated camera is configured with recognition colours for:

* Red
* Green
* Blue

---

### UR5e Cobot Integration

The simulation uses the **Universal Robots UR5e** model available in Webots.

The controller directly controls four UR5e joints:

```text
shoulder_lift_joint
elbow_joint
wrist_1_joint
wrist_2_joint
```

The gripper is controlled through three internal finger motors:

```text
finger_1_joint_1
finger_2_joint_1
finger_middle_joint_1
```

This allows the system to perform the complete pick-and-place cycle within the simulation.

---

## Finite State Machine

The entire sorting process is controlled using a five-state finite state machine.

### 1. WAITING

The robot remains in the waiting state until an object reaches the pickup region.

A distance sensor is used to determine when an object is close enough:

```c
if (wb_distance_sensor_get_value(distance_sensor) < 500)
```

Once the threshold is reached:

```text
WAITING → GRASPING
```

The gripper is then commanded to close around the object.

---

### 2. GRASPING

During the grasping state, the controller evaluates the RGB values detected by the camera.

Three colour conditions determine the robot's target joint configuration.

#### Green

```c
if (a == 0.666667 &&
    b == 1.000000 &&
    c == 0.000000)
```

The robot uses:

```text
[-1.88,  2.14, -2.38, -1.51]
```

#### Red

```c
else if (a == 1.000000 &&
         b == 0.000000 &&
         c == 0.000000)
```

The robot uses:

```text
[-1.88, -1.14, -2.38, -1.51]
```

#### Other recognized colour

For the remaining case, the controller uses:

```text
[-1.88, -2.14, -2.38, -1.51]
```

The selected target is sent directly to the four UR5e joints.

---

### 3. ROTATING

After the appropriate target position is selected, the robot moves toward the corresponding sorting location.

The controller monitors the wrist joint using a position sensor.

The release condition is:

```c
if (wb_position_sensor_get_value(position_sensor) < -2.3)
```

Once the wrist reaches the required position:

```text
ROTATING → RELEASING
```

---

### 4. RELEASING

The gripper is opened by commanding each finger motor to its minimum position.

At the same time, the arm is commanded back toward its home configuration:

```c
wb_motor_set_position(ur_motors[i], 0.0);
```

The state then changes to:

```text
RELEASING → ROTATING_BACK
```

---

### 5. ROTATING_BACK

The robot returns to its initial position.

The wrist position sensor is again used to determine when the arm has returned sufficiently close to its starting position:

```c
if (wb_position_sensor_get_value(position_sensor) > -0.1)
```

Once the condition is satisfied:

```text
ROTATING_BACK → WAITING
```

The system is then ready for the next object.

---

## Control Architecture

The project follows a deterministic closed-loop control sequence:

```text
             ┌──────────────────┐
             │ Conveyor / Object │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ RGB Camera       │
             │ Recognition      │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ RGB Extraction   │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ Colour Decision  │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ Target Joint     │
             │ Selection        │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ UR5e + Gripper   │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ Position Sensor  │
             │ Feedback         │
             └────────┬─────────┘
                      ↓
             ┌──────────────────┐
             │ Release Object   │
             └────────┬─────────┘
                      ↓
                  Return Home
```

---

## Control Timing

The controller uses a Webots control timestep of:

```c
#define TIME_STEP 32
```

Therefore, the main robot control loop operates with a **32 ms simulation control step**.

The camera and recognition systems are enabled at:

```c
2 * TIME_STEP
```

which corresponds to a **64 ms camera/recognition update interval**.

The distance sensor and wrist position sensor operate at the main 32 ms timestep.

---

## Motion Control

The UR5e motor velocity is initialized through a configurable speed parameter:

```c
double speed = 1.0;
```

The controller also allows the speed to be supplied as a command-line argument:

```c
if (argc == 2)
    sscanf(argv[1], "%lf", &speed);
```

The resulting speed is applied to the four controlled UR5e joints.

This makes the motion speed adjustable without modifying the controller source code.

---

## Simulation Workcell

The Webots world contains a factory-style sorting environment.

### Conveyor

A conveyor belt is included in the workcell with:

```text
Size: 7 × 0.5 × 0.6
Speed: 0.16
```

The conveyor transports the coloured objects toward the robotic sorting area.

### Sorting Crates

Three plastic crates are positioned near the UR5e to act as sorting destinations.

The crates provide separate physical regions where the robot can release objects after identifying their colour.

### Coloured Objects

The workcell includes multiple physics-enabled coloured objects placed along the conveyor.

The objects include:

* Red objects
* Green objects
* Blue objects

The camera's recognition system is configured to recognize these colours.

---

## Hardware / Device Configuration

| Component       | Webots Device        | Purpose                    |
| --------------- | -------------------- | -------------------------- |
| UR5e            | UR5e PROTO           | Robotic manipulation       |
| Shoulder joint  | Motor                | Arm movement               |
| Elbow joint     | Motor                | Arm movement               |
| Wrist 1         | Motor                | Sorting motion / feedback  |
| Wrist 2         | Motor                | Wrist positioning          |
| Robotiq gripper | 3 finger motors      | Object grasping/releasing  |
| Camera          | Camera + Recognition | RGB object recognition     |
| Distance sensor | Distance Sensor      | Object detection at pickup |
| Wrist sensor    | Position Sensor      | Motion/release feedback    |
| Conveyor        | ConveyorBelt         | Object transportation      |
| Crates          | PlasticCrate         | Sorted object destinations |

---

## Software Stack

* **Webots R2023b**
* **C**
* **Webots C API**
* **UR5e robot model**
* **Robotiq 3F gripper**
* Camera recognition
* Distance sensing
* Position sensing
* Webots physics simulation

The world file explicitly references the Webots R2023b UR5e, Robotiq 3F gripper, conveyor belt, plastic crate, and factory/environment PROTOs.

---

## Project Structure

A minimal project structure is:

```text
RGB-Object-Sorting/
│
├── worlds/
│   └── rgb_sorting.wbt
│
├── controllers/
│   └── ure_can_grasper/
│       └── color_sorting.c
│
└── README.md
```

The controller source contains the complete robot control logic, while the `.wbt` file defines the simulated industrial workcell.

---

## Controller Logic

The high-level algorithm can be summarized as:

```text
Initialize Webots
        ↓
Initialize UR5e motors
        ↓
Initialize gripper
        ↓
Initialize camera + recognition
        ↓
Initialize distance sensor
        ↓
Initialize wrist position sensor
        ↓
      WAITING
        ↓
Object detected?
   ┌────┴────┐
   No       Yes
   │         ↓
   │      GRASPING
   │         ↓
   │    Read RGB values
   │         ↓
   │   Select target position
   │         ↓
   │      ROTATING
   │         ↓
   │ Wrist reaches threshold?
   │         ↓
   │      RELEASING
   │         ↓
   │      Open gripper
   │         ↓
   │   Move arm to home
   │         ↓
   │   ROTATING_BACK
   │         ↓
   │ Wrist reaches home?
   │         ↓
   └──── WAITING
```

---

## Why a State Machine?

A finite state machine makes the robot behaviour deterministic by separating each stage of the manipulation cycle.

Instead of continuously issuing conflicting commands, the controller performs one operation at a time:

```text
Detection
   ↓
Grasp
   ↓
Colour classification
   ↓
Target positioning
   ↓
Release
   ↓
Return
```

This approach also makes the controller easier to debug and extend because each robot behaviour is associated with a clearly defined state.

---

## Sensors and Feedback

The system does not rely entirely on predefined timing.

### Distance Feedback

The distance sensor detects when an object reaches the grasping region.

```text
Distance value < 500
        ↓
Start grasping
```

### Joint Position Feedback

The wrist position sensor determines when the robot has reached the required rotational positions.

During sorting:

```text
Wrist position < -2.3
        ↓
Release object
```

During return:

```text
Wrist position > -0.1
        ↓
Return to WAITING
```

This provides feedback-based transitions between the manipulation stages.

---

## Colour-to-Target Mapping

The RGB recognition output is mapped to predefined joint-space configurations.

| Recognized RGB condition       | Target joint configuration     |
| ------------------------------ | ------------------------------ |
| `0.666667, 1.000000, 0.000000` | `[-1.88, 2.14, -2.38, -1.51]`  |
| `1.000000, 0.000000, 0.000000` | `[-1.88, -1.14, -2.38, -1.51]` |
| Other recognized colour        | `[-1.88, -2.14, -2.38, -1.51]` |

These targets determine the robot's sorting trajectory.

---

## Running the Simulation

### 1. Install Webots

Install **Webots R2023b**.

### 2. Open the World

Open the `.wbt` world file in Webots.

### 3. Verify the Controller

The UR5e is configured to use:

```text
ure_can_grasper
```

as its controller.

### 4. Build the Controller

Compile the C controller using the Webots controller build system.

### 5. Run

Start the simulation.

The expected sequence is:

```text
Objects move on conveyor
        ↓
Camera recognizes object
        ↓
Distance sensor detects object
        ↓
Gripper closes
        ↓
RGB value determines target
        ↓
UR5e moves to sorting position
        ↓
Gripper opens
        ↓
UR5e returns
        ↓
Next object
```

---

## Technical Highlights

* **UR5e cobot integration** in a simulated industrial workcell
* **RGB camera recognition** for colour-based object identification
* **Finite state machine** with five robot operating states
* **32 ms main control timestep**
* **64 ms camera recognition interval**
* **Distance-based object detection**
* **Joint position feedback for release and return**
* **Robotiq 3-finger gripper control**
* **Dynamic joint-target selection based on recognized colour**
* **Physics-enabled objects and conveyor simulation**
* **Configurable UR5e motor speed**

---

## Future Improvements

Potential extensions to the current implementation include:

* Replace exact RGB comparisons with colour classification using tolerance ranges.
* Add more colour classes and corresponding sorting locations.
* Use object position information in addition to colour.
* Add conveyor synchronization to improve pickup timing.
* Implement inverse kinematics instead of relying exclusively on predefined joint targets.
* Add collision detection and safety constraints.
* Add object counting and sorting statistics.
* Introduce camera-based object tracking.
* Add a PLC/industrial controller interface for a more realistic automation architecture.
* Extend the controller to support multiple object types and sorting criteria.

---

## Learning Outcomes

This project demonstrates practical concepts in:

* Collaborative robotics
* Robot manipulation
* Robotic vision
* RGB-based object recognition
* Finite state machines
* Sensor-based feedback control
* Joint-space robot control
* Gripper actuation
* Industrial automation
* Webots robotic simulation
* C-based robot programming
* Conveyor-based sorting systems

---

## Author

**Kamalaksh Dessai**

Automation & Robotics Engineering

This project was developed as a Webots-based simulation of an automated robotic sorting cell integrating perception, sensing, decision-making, and robotic actuation.
