# Boston Dynamics Spot — Kinematic Simulation in Blender

A Python-based kinematic simulation of the Boston Dynamics Spot quadruped robot, implemented inside Blender's scripting environment. The `robot2.py` module provides a clean OOP interface to programmatically control Spot's body pose, leg positions, and footprint frame — enabling simulation of real robot behaviors without physical hardware.

## Tech Stack

- **Language:** Python 3 (Blender scripting API — `bpy`)
- **Math:** `mathutils` (quaternion/matrix operations for 3D transforms)
- **Simulation:** Blender 2.8+ (3D viewport + Python console)
- **Concepts:** Forward kinematics, homogeneous transformation matrices, Euler angles (ZXY)

## Features

- Full body pose control (yaw, roll, pitch, X/Y/Z translation)
- Per-leg foot positioning relative to body footprint frame
- Predefined poses: `crouch`, `stand_tall`, `power_on/off`, `pose1/2`
- Configurable leg geometry (hip length, thigh/shin length, foot radius)

## Robot API

```python
import robot2

spot = robot2.robot("Spot")
spot.create_robot()

spot.power_on()                                     # Stand up
spot.stand_tall()                                   # Full standing height
spot.transform_body(yaw=15.0, pitch=10.0, Z=2.5)  # Custom body pose
spot.move_foot(legNum=0, X=1.0, Z=-0.5)            # Shift a specific leg
spot.power_off()                                    # Return to rest
```

## Project Structure

```
.
├── robot2.py                  # Core kinematics class
├── spotPython4.blend          # Blender scene with Spot mesh + rig
├── spot_twist2_edited.jpg     # Twist pose visualization
├── spot-blender_example.JPG   # Blender workspace screenshot
└── README.md
```

## Setup

1. Install [Blender 2.8+](https://www.blender.org)
2. Clone this repo
3. Copy `robot2.py` to your Blender modules folder:
   - macOS: `~/Library/Application Support/Blender/<version>/scripts/modules/`
   - Windows: `%APPDATA%\Blender Foundation\Blender\<version>\scripts\modules\`
4. Open `spotPython4.blend` in Blender
5. In the Blender Python Console:

```python
import robot2
spot = robot2.robot("Spot")
spot.create_robot()
spot.power_on()
```

## In Blender

Set up two editor areas (Text Editor + Python Console) as shown in the screenshot. The Python Console lets you send commands to Spot in real time and observe the 3D response in the viewport.

## How It Works

The script builds 3D transformation matrices for each body segment using Blender's `mathutils.Matrix`. Each method computes a chain of homogeneous transforms:

- **Body frame** – set by yaw/roll/pitch + XYZ translation
- **Footprint frame** – base reference for all foot placements
- **Per-leg frames** – derived from hip/thigh/shin lengths and foot offsets

This mirrors the forward kinematics stack used in real robot control software (e.g., Boston Dynamics Spot SDK).

## Screenshots

![Spot twist pose](spot_twist2_edited.jpg)
![Blender workspace](spot-blender_example.JPG)

## Relevance to AI / Robotics Roles

- Demonstrates spatial reasoning and 3D geometric programming
- Forward kinematics implementation applicable to robotics simulation and digital twin systems
- Python OOP design for hardware abstraction

---

*Extended as part of IST 402 – Robots & Society, Penn State University (Spring 2025)*
*Based on the open-source [spot-blender](https://github.com/nickmmark/spot-blender) project*
