# 6-DOF robot arm digital twin (Python)

Simulates **your own arm** from `Assem1.STEP`: real CAD meshes, joint axes read from the CAD,
a gear-driven four-bar gripper, inverse kinematics and an automatic pick-and-place cycle.

![preview](preview.gif)

## Run it
```bash
pip install -r requirements.txt
python arm_sim.py              # interactive window
python arm_sim.py --demo       # start pick-and-place straight away
python arm_sim.py --record demo.gif --seconds 20     # headless recording (.mp4 works too)
python arm_sim.py --check      # kinematics self-test, no window
```
Needs Python 3.9+ and OpenGL. `--shadows` turns on soft shadows if your GPU is fast enough.

## Controls
| | |
|---|---|
| Left-drag / scroll | orbit / zoom |
| Sliders | base yaw, shoulder, elbow, wrist roll, wrist pitch, gripper opening |
| **Right-click on the floor** | the arm solves IK and carries the cube there |
| `space` | start / stop pick and place |
| `r` | reset |
| `t` / `a` | toggle tool trail / joint-axis arrows |
| `1` `2` `3` `4` | camera: iso / front / side / top |

## How it works
1. `tools/step_to_model.py` (OpenCascade) tessellates every solid in the STEP file to an STL and
   reads the cylinder faces: servo shafts give the **joint axes and pivots**, the gripper pins
   give the **four-bar linkage** (two meshing gears, cranks, couplers, jaws). Output: `model/`.
2. `arm_sim.py` builds forward kinematics as a product of rotations about those axes, solves the
   gripper linkage analytically, and does inverse kinematics with damped least squares
   (Levenberg-Marquardt) keeping the gripper pointing straight down.
3. PyVista (VTK) draws the meshes; each part just gets a 4x4 matrix per frame.

## Files
```
arm_sim.py             simulator + viewer (single file)
model/                 part_XX.stl meshes + model.json (axes, pivots, linkage, limits)
tools/step_to_model.py STEP -> model/ (specific to Assem1.STEP part indices)
```

## Assumptions
* Joint limits (+-135 to +-180 deg) are guesses: edit `limits_deg` in `model/model.json`.
* The gripper's closed gap is ~20 mm (the cube size); the demo cube is 20 mm.
* Kinematic simulation only (no dynamics / collision physics).
