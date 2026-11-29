# Webots Control Experiments: Obstacle Avoidance, PID and Line Following

Three control experiments with the **e-puck** robot in **Webots R2025a**, written in Python. Each one follows the same loop: read the sensors, decide, then command the motors.

## Experiments

### 1. Obstacle avoidance (`controllers/obstacle_avoider.py`)
An on-off controller. The 8 distance sensors (`ps0` to `ps7`) are grouped: `ps0`, `ps1`, `ps2` for the right-front side and `ps5`, `ps6`, `ps7` for the left-front side. The robot turns away from the side where a sensor reading exceeds a threshold, and stops if both front sensors see something very close.

### 2. PID control of a wheel angle (`controllers/pid_wheel.py`)
The motor accepts a velocity command, so the wheel angle is the integral of the velocity. The controller drives the wheel to a target angle.
- P alone approaches the target smoothly on this plant.
- With a constant load, P leaves a steady error of load divided by Kp. The integral term removes it.
- The integral needs **anti-windup**: while the command is saturated, integration stops. Without it, the overshoot reached about 70 % at Ki = 20.
- The derivative term adds little here, because the plant has no inertia.

### 3. Line follower (`controllers/line_follower_pid.py`)
The error is the difference of the two outer ground sensors, normalised between -1 and +1. The steering correction is `Kp.e + Ki.integral(e) + Kd.de/dt`. Two measures were recorded over 48 s of simulation: the mean absolute error (accuracy) and `flips`, the number of sign changes of the error (oscillation).

| Controller | Kp | Ki | Kd | mean abs error | flips |
|---|---|---|---|---|---|
| P | 4 | 0 | 0 | 0.135 | 0 |
| P | 15 | 0 | 0 | 0.045 | 8 |
| **PD** | 15 | 0 | 0.05 | 0.044 | **4** |
| PD | 15 | 0 | 0.1 | 0.047 | 14 |
| PD | 15 | 0 | 0.2 | 0.052 | 12 |
| PID | 15 | increasing | 0.05 | not recorded | rises with Ki |

**What the results show**
- Raising Kp improves accuracy but reduces stability.
- A small D term damps the oscillation. A large one amplifies the sensor noise.
- The integral term hurt on this track, because the error changes sign along the curves, so there is no constant error for it to remove.
- Best setting found: PD with Kp = 15 and Kd = 0.05. These are single runs, so small differences should be repeated before drawing firm conclusions.

## How to run
1. In Webots, create a project and a world with an `E-puck` (and an arena, or a track with a line for the line follower).
2. Create a Python controller (File, New, New Robot Controller) and paste one of the files from `controllers/`.
3. Set the robot's `controller` field to that controller, save the world, then Reset and Play.

Remember: save the world and the code before pressing Reset.

## Tools
Webots R2025a, Python 3, e-puck robot.

## See also
Conveyor control in Ladder and GRAFCET on an S7-1500: `conveyor-automation` https://github.com/Abdelillah-BELHAOUARI/conveyor_automation

## Author
Abdelillah BELHAOUARI, automation engineering student.
