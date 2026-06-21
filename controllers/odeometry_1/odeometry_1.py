from controller import Robot, DistanceSensor, Motor, PositionSensor
import math

# -------------------------------------------------------
# CREATE ROBOT
# -------------------------------------------------------
robot = Robot()

timestep = 4

# -------------------------------------------------------
# MOTORS
# -------------------------------------------------------
leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# -------------------------------------------------------
# GROUND SENSORS
# -------------------------------------------------------
gs = []
gsNames = ['gs0', 'gs1', 'gs2']

for i in range(3):
    gs.append(robot.getDevice(gsNames[i]))
    gs[i].enable(timestep)

# -------------------------------------------------------
# ENCODERS
# -------------------------------------------------------
encoder = []
encoderNames = ['left wheel sensor', 'right wheel sensor']

for i in range(2):
    encoder.append(robot.getDevice(encoderNames[i]))
    encoder[i].enable(timestep)

# -------------------------------------------------------
# ROBOT PARAMETERS
# -------------------------------------------------------
R = 0.0205      # wheel radius [m]
D = 0.052       # distance between wheels [m]

# -------------------------------------------------------
# INITIAL POSE
# -------------------------------------------------------
x = 0.0
y = 0.0

# IMPORTANT FIX
# Webots robot starts rotated
phi = -1.57

# old encoder values
oldEncoderValues = [0.0, 0.0]

# -------------------------------------------------------
# FUNCTION: WHEEL SPEEDS
# -------------------------------------------------------
def get_wheels_speed(encoderValues, oldEncoderValues, delta_t):

    wl = (encoderValues[0] - oldEncoderValues[0]) / delta_t
    wr = (encoderValues[1] - oldEncoderValues[1]) / delta_t

    return [wl, wr]

# -------------------------------------------------------
# FUNCTION: ROBOT SPEEDS
# -------------------------------------------------------
def get_robot_speeds(wl, wr, R, D):

    # Linear speed
    u = R * (wr + wl) / 2.0

    # Angular speed
    w = R * (wr - wl) / D

    return [u, w]

# -------------------------------------------------------
# FUNCTION: ROBOT POSE
# -------------------------------------------------------
def get_robot_pose(u, w, x, y, phi, delta_t):

    x = x + u * math.cos(phi) * delta_t

    y = y + u * math.sin(phi) * delta_t

    phi = phi + w * delta_t

    return [x, y, phi]

# -------------------------------------------------------
# MAIN LOOP
# -------------------------------------------------------
while robot.step(timestep) != -1:

    # -----------------------------------------------
    # READ GROUND SENSORS
    # -----------------------------------------------
    gsValues = []

    for i in range(3):
        gsValues.append(gs[i].getValue())

    # -----------------------------------------------
    # SIMPLE LINE FOLLOWING
    # -----------------------------------------------
    leftSpeed = 3.0
    rightSpeed = 3.0

    # Center sensor on line
    if gsValues[1] < 500:
        leftSpeed = 3.0
        rightSpeed = 3.0

    # Left sensor detects line
    elif gsValues[0] < 500:
        leftSpeed = 1.0
        rightSpeed = 3.0

    # Right sensor detects line
    elif gsValues[2] < 500:
        leftSpeed = 3.0
        rightSpeed = 1.0

    # -----------------------------------------------
    # SET MOTOR SPEEDS
    # -----------------------------------------------
    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)

    # -----------------------------------------------
    # READ ENCODERS
    # -----------------------------------------------
    encoderValues = []

    for i in range(2):
        encoderValues.append(encoder[i].getValue())

    # -----------------------------------------------
    # DELTA TIME
    # -----------------------------------------------
    delta_t = timestep / 1000.0

    # -----------------------------------------------
    # WHEEL SPEEDS
    # -----------------------------------------------
    [wl, wr] = get_wheels_speed(
        encoderValues,
        oldEncoderValues,
        delta_t
    )

    # -----------------------------------------------
    # ROBOT SPEEDS
    # -----------------------------------------------
    [u, w] = get_robot_speeds(
        wl,
        wr,
        R,
        D
    )

    # -----------------------------------------------
    # ROBOT POSE
    # -----------------------------------------------
    [x, y, phi] = get_robot_pose(
        u,
        w,
        x,
        y,
        phi,
        delta_t
    )

    # -----------------------------------------------
    # SAVE OLD ENCODER VALUES
    # -----------------------------------------------
    oldEncoderValues = encoderValues.copy()

    # -----------------------------------------------
    # PRINT RESULTS
    # -----------------------------------------------
    print("-----------------------------------")
    print("Calculated Pose")
    print("x =", round(x, 3))
    print("y =", round(y, 3))
    print("phi =", round(phi, 3))