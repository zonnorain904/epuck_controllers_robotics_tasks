from controller import Robot
import math

# -------------------------------------------------
# ROBOT
# -------------------------------------------------
robot = Robot()

timestep = 4

# -------------------------------------------------
# MOTORS
# -------------------------------------------------
leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# -------------------------------------------------
# ENCODERS
# -------------------------------------------------
encoder = []
encoderNames = ['left wheel sensor', 'right wheel sensor']

for i in range(2):
    encoder.append(robot.getDevice(encoderNames[i]))
    encoder[i].enable(timestep)

# -------------------------------------------------
# ROBOT PARAMETERS
# -------------------------------------------------
R = 0.0205
D = 0.052
MAX_SPEED = 6.28

# -------------------------------------------------
# INITIAL POSE
# -------------------------------------------------
x = 0.0
y = 0.0
phi = -1.57

oldEncoderValues = [0.0, 0.0]

# -------------------------------------------------
# GOALS
# -------------------------------------------------
goals = [
    [0.3, 0.3],
    [-0.3, 0.3],
    [-0.3, -0.3],
    [0.3, -0.3],
    [0.0, 0.0]
]

goal_index = 0

# -------------------------------------------------
# PID
# -------------------------------------------------
kp = 3.0
ki = 0.0
kd = 0.1

e_prev = 0.0
e_acc = 0.0

# -------------------------------------------------
# WHEEL SPEED FROM ENCODERS
# -------------------------------------------------
def get_wheels_speed(enc, oldEnc, dt):
    wl = (enc[0] - oldEnc[0]) / dt
    wr = (enc[1] - oldEnc[1]) / dt
    return wl, wr

# -------------------------------------------------
# ROBOT SPEEDS
# -------------------------------------------------
def get_robot_speeds(wl, wr):
    u = R * (wr + wl) / 2.0
    w = R * (wr - wl) / D
    return u, w

# -------------------------------------------------
# POSE UPDATE
# -------------------------------------------------
def get_robot_pose(u, w, x, y, phi, dt):
    x = x + u * math.cos(phi) * dt
    y = y + u * math.sin(phi) * dt
    phi = phi + w * dt
    return x, y, phi

# -------------------------------------------------
# WHEEL COMMANDS (NO NUMPY)
# -------------------------------------------------
def wheel_speed_commands(u_d, w_d):

    wr_d = (2*u_d + D*w_d) / (2*R)
    wl_d = (2*u_d - D*w_d) / (2*R)

    # saturation handling
    if abs(wl_d) > MAX_SPEED or abs(wr_d) > MAX_SPEED:

        if wl_d != 0:
            speed_ratio = abs(wr_d) / abs(wl_d)
        else:
            speed_ratio = 1.0

        if speed_ratio > 1:
            wr_sign = 1 if wr_d > 0 else -1
            wl_sign = 1 if wl_d > 0 else -1

            wr_d = wr_sign * MAX_SPEED
            wl_d = wl_sign * MAX_SPEED / speed_ratio
        else:
            wr_sign = 1 if wr_d > 0 else -1
            wl_sign = 1 if wl_d > 0 else -1

            wl_d = wl_sign * MAX_SPEED
            wr_d = wr_sign * MAX_SPEED * speed_ratio

    return wl_d, wr_d

# -------------------------------------------------
# MAIN LOOP
# -------------------------------------------------
while robot.step(timestep) != -1:

    dt = timestep / 1000.0

    # -------------------------------
    # ENCODERS
    # -------------------------------
    encoderValues = []

    for i in range(2):
        encoderValues.append(encoder[i].getValue())

    # -------------------------------
    # ODOMETRY
    # -------------------------------
    wl, wr = get_wheels_speed(encoderValues, oldEncoderValues, dt)
    u, w = get_robot_speeds(wl, wr)
    x, y, phi = get_robot_pose(u, w, x, y, phi, dt)

    oldEncoderValues = encoderValues.copy()

    # -------------------------------
    # CURRENT GOAL
    # -------------------------------
    xd = goals[goal_index][0]
    yd = goals[goal_index][1]

    # -------------------------------
    # ERROR
    # -------------------------------
    x_err = xd - x
    y_err = yd - y

    dist_err = math.sqrt(x_err**2 + y_err**2)

    phi_d = math.atan2(y_err, x_err)

    phi_err = phi_d - phi
    phi_err = math.atan2(math.sin(phi_err), math.cos(phi_err))

    # -------------------------------
    # PID
    # -------------------------------
    P = kp * phi_err
    I = e_acc + ki * phi_err * dt
    D = kd * (phi_err - e_prev) / dt

    w_d = P + I + D

    e_prev = phi_err
    e_acc = I

    # forward speed
    u_d = 0.2

    # -------------------------------
    # GOAL CHECK
    # -------------------------------
    if dist_err < 0.03:

        print("-----------------------------")
        print("GOAL REACHED")
        print("x =", round(x, 3))
        print("y =", round(y, 3))
        print("error =", round(dist_err, 3))

        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)

        for i in range(250):
            robot.step(timestep)

        goal_index += 1

        if goal_index >= len(goals):
            print("FINAL GOAL REACHED")
            leftMotor.setVelocity(0)
            rightMotor.setVelocity(0)
            break

        continue

    # -------------------------------
    # APPLY SPEED
    # -------------------------------
    wl_d, wr_d = wheel_speed_commands(u_d, w_d)

    leftMotor.setVelocity(wl_d)
    rightMotor.setVelocity(wr_d)

    # -------------------------------
    # DEBUG
    # -------------------------------
    print("x:", round(x,3), " y:", round(y,3), " phi:", round(phi,3))