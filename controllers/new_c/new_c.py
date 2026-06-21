"""line_following_behavior controller."""

from controller import Robot, DistanceSensor, Motor
import numpy as np

# -------------------------------------------------------
# Initialize variables

TIME_STEP = 64
MAX_SPEED = 6.28

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# States
states = [
    'forward',
    'turn_right',
    'turn_left',
    'turn_90_deg_right',
    'turn_90_deg_left'
]

current_state = 'forward'

counter = 0
COUNTER_MAX = 5
TURN_90_COUNTER = 12

# -------------------------------------------------------
# Distance sensors

ps = []
psNames = ['ps0', 'ps1', 'ps2', 'ps3', 'ps4', 'ps5', 'ps6', 'ps7']

for i in range(8):
    sensor = robot.getDevice(psNames[i])
    ps.append(sensor)
    sensor.enable(timestep)

# -------------------------------------------------------
# Ground sensors

gs = []
gsNames = ['gs0', 'gs1', 'gs2']

for i in range(3):
    sensor = robot.getDevice(gsNames[i])

    print(gsNames[i], sensor)

    if sensor is None:
        print("ERROR:", gsNames[i], "not found!")
    else:
        sensor.enable(timestep)

    gs.append(sensor)

# -------------------------------------------------------
# Motors

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# -------------------------------------------------------
# Main Loop

while robot.step(timestep) != -1:

    ############################################
    # SEE
    ############################################

    psValues = []
    for i in range(8):
        psValues.append(ps[i].getValue())

    gsValues = []
    for i in range(3):
        gsValues.append(gs[i].getValue())

    # Line detection
    line_right = gsValues[0] > 600
    line_left = gsValues[2] > 600

    # Crossing detection
    crossing = (
        gsValues[0] > 600 and
        gsValues[1] > 600 and
        gsValues[2] > 600
    )

    ############################################
    # THINK
    ############################################

    if current_state == 'forward':

        leftSpeed = MAX_SPEED
        rightSpeed = MAX_SPEED

        if crossing:
            print("CROSSING DETECTED")

            current_state = 'turn_90_deg_right'
            counter = 0

        elif line_right and not line_left:
            current_state = 'turn_right'
            counter = 0

        elif line_left and not line_right:
            current_state = 'turn_left'
            counter = 0

    elif current_state == 'turn_right':

        leftSpeed = 0.8 * MAX_SPEED
        rightSpeed = 0.4 * MAX_SPEED

        if counter >= COUNTER_MAX:
            current_state = 'forward'

    elif current_state == 'turn_left':

        leftSpeed = 0.4 * MAX_SPEED
        rightSpeed = 0.8 * MAX_SPEED

        if counter >= COUNTER_MAX:
            current_state = 'forward'

    elif current_state == 'turn_90_deg_right':

        leftSpeed = 0.6 * MAX_SPEED
        rightSpeed = -0.6 * MAX_SPEED

        if counter >= TURN_90_COUNTER:
            current_state = 'forward'

    elif current_state == 'turn_90_deg_left':

        leftSpeed = -0.6 * MAX_SPEED
        rightSpeed = 0.6 * MAX_SPEED

        if counter >= TURN_90_COUNTER:
            current_state = 'forward'

    counter += 1

    print(
        "State:",
        current_state,
        "GS:",
        gsValues
    )

    ############################################
    # ACT
    ############################################

    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)