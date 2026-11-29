"""PID control of the e-puck left wheel ANGLE (Webots R2025a).

The motor accepts a velocity command, so the angle is the integral of the
velocity: the plant is 1/s. We drive the wheel to TARGET radians.

Notes from the experiments:
  * P alone approaches the target smoothly (no overshoot) on this plant.
  * With a constant load, P leaves a steady-state error of LOAD / KP.
  * The integral removes it, but needs anti-windup: while the command is
    saturated we stop integrating (otherwise ~70 % overshoot at Ki = 20).
  * D adds little here (the plant has no inertia); keep KD small or zero.
"""
from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

motor = robot.getDevice("left wheel motor")
motor.setPosition(float("inf"))
motor.setVelocity(0.0)
sensor = robot.getDevice("left wheel sensor")
sensor.enable(timestep)

TARGET = 10.0       # target angle (rad)
KP = 10.0
KI = 5.0
KD = 0.0
LOAD = 2.0          # artificial load, to show the effect of the integral
MAX_SPEED = 6.28

dt = timestep / 1000.0
integral = 0.0
prev_error = TARGET  # the angle starts at 0

while robot.step(timestep) != -1:
    angle = sensor.getValue()
    error = TARGET - angle
    derivative = (error - prev_error) / dt
    prev_error = error

    command = KP * error + KI * integral + KD * derivative - LOAD
    saturated = command > MAX_SPEED or command < -MAX_SPEED
    if not saturated:               # anti-windup
        integral += error * dt
    command = max(-MAX_SPEED, min(MAX_SPEED, command))
    motor.setVelocity(command)

    print(round(angle, 3), round(error, 4))
