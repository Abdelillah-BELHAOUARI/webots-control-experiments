"""Line follower for the e-puck with ground sensors (Webots R2025a).

Error = difference of the two outer ground sensors, normalised to -1..+1.
Steering correction = KP*e + KI*integral(e) + KD*de/dt.

Measured results (BASE = 6.28, 48 s of simulation):
  controller  Kp   Ki    Kd    mean|e|  flips
  P           4    0     0     0.135    0
  P           15   0     0     0.045    8
  PD          15   0     0.05  0.044    4     <- best setting
  PD          15   0     0.1   0.047    14
  PD          15   0     0.2   0.052    12
  PID         15   >0    0.05  -        rises (more Ki, more oscillation)
"flips" counts sign changes of the error (a measure of oscillation).

gs0 / gs2 are read "swapped" on purpose: the correction had to be reversed
to make the robot return to the line (found experimentally).
"""
from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left = robot.getDevice("left wheel motor")
right = robot.getDevice("right wheel motor")
left.setPosition(float("inf"))
right.setPosition(float("inf"))

gs = []
for i in range(3):
    s = robot.getDevice(f"gs{i}")
    s.enable(timestep)
    gs.append(s)

BLACK, WHITE = 300.0, 765.0     # readings over the line / over the floor
BASE = 6.28
MAX_SPEED = 6.28
KP, KI, KD = 15.0, 0.0, 0.05
I_MAX = 1.0

dt = timestep / 1000.0
integral = 0.0
prev_error = 0.0
sum_abs, n, flips, prev_sign = 0.0, 0, 0, 0

while robot.step(timestep) != -1:
    right_v = gs[2].getValue()
    left_v = gs[0].getValue()
    error = (right_v - left_v) / (WHITE - BLACK)

    derivative = (error - prev_error) / dt
    integral += error * dt
    integral = max(-I_MAX, min(I_MAX, integral))
    correction = KP * error + KI * integral + KD * derivative
    prev_error = error

    l_speed = BASE - correction
    r_speed = BASE + correction
    l_speed = max(-MAX_SPEED, min(MAX_SPEED, l_speed))
    r_speed = max(-MAX_SPEED, min(MAX_SPEED, r_speed))
    left.setVelocity(l_speed)
    right.setVelocity(r_speed)

    # measurements only: they do not influence the control
    sum_abs += abs(error)
    n += 1
    sign = 1 if error > 0.02 else (-1 if error < -0.02 else 0)
    if sign != 0 and prev_sign != 0 and sign != prev_sign:
        flips += 1
    if sign != 0:
        prev_sign = sign
    if n % 500 == 0:
        print("t=%.0fs mean|e|=%.3f flips=%d" % (robot.getTime(), sum_abs / n, flips))
