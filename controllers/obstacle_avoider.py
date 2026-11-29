"""Obstacle avoidance for the e-puck (Webots R2025a, Python controller).

Sense -> think -> act, once per time step:
  * read the 8 distance sensors ps0..ps7 (bigger value = closer object)
  * ps0, ps1, ps2 = right-front group; ps5, ps6, ps7 = left-front group
  * turn away from the side that sees an obstacle (on-off control)
  * stop if both front sensors see something very close
"""
from controller import Robot

MAX_SPEED = 6.28    # e-puck wheel limit (rad/s)
THRESHOLD = 80      # reading above which a side counts as blocked
FRONT_STOP = 500    # both front sensors above this value: stop

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left = robot.getDevice("left wheel motor")
right = robot.getDevice("right wheel motor")
left.setPosition(float("inf"))      # velocity mode
right.setPosition(float("inf"))

ps = []
for i in range(8):
    s = robot.getDevice(f"ps{i}")
    s.enable(timestep)
    ps.append(s)

turning_steps = 0

while robot.step(timestep) != -1:
    v = [s.getValue() for s in ps]
    right_obstacle = v[0] > THRESHOLD or v[1] > THRESHOLD or v[2] > THRESHOLD
    left_obstacle = v[5] > THRESHOLD or v[6] > THRESHOLD or v[7] > THRESHOLD

    l_speed = 0.5 * MAX_SPEED
    r_speed = 0.5 * MAX_SPEED
    if left_obstacle:
        l_speed = 0.5 * MAX_SPEED
        r_speed = -0.5 * MAX_SPEED      # turn right
    elif right_obstacle:
        l_speed = -0.5 * MAX_SPEED      # turn left
        r_speed = 0.5 * MAX_SPEED

    if left_obstacle or right_obstacle:
        turning_steps += 1              # time steps spent turning

    # the stop rule comes last, so nothing can overwrite it
    if v[0] > FRONT_STOP and v[7] > FRONT_STOP:
        l_speed = 0.0
        r_speed = 0.0

    left.setVelocity(l_speed)
    right.setVelocity(r_speed)
