from controller import Robot

# =================================================
# ROBOT SETUP
# =================================================

TIME_STEP = 64
MAX_SPEED = 6.28

robot = Robot()

# =================================================
# STATES
# =================================================

FORWARD = 0
TURN_LEFT = 1
TURN_RIGHT = 2
AVOID_OBSTACLE = 3

current_state = FORWARD

# =================================================
# SENSORS
# =================================================

# Ground Sensors
gs = []
gsNames = ['gs0', 'gs1', 'gs2']

for i in range(3):
    sensor = robot.getDevice(gsNames[i])
    sensor.enable(TIME_STEP)
    gs.append(sensor)

# Proximity Sensors
ps = []
psNames = ['ps0','ps1','ps2','ps3',
           'ps4','ps5','ps6','ps7']

for i in range(8):
    sensor = robot.getDevice(psNames[i])
    sensor.enable(TIME_STEP)
    ps.append(sensor)

# =================================================
# MOTORS
# =================================================

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# =================================================
# PARAMETERS
# =================================================

LINE_THRESHOLD = 500
OBSTACLE_THRESHOLD = 100

avoid_counter = 0

print("LINE FOLLOWER + OBSTACLE AVOIDANCE STARTED")

# =================================================
# MAIN LOOP
# =================================================

while robot.step(TIME_STEP) != -1:

    # =============================================
    # READ GROUND SENSORS
    # =============================================

    left_g = gs[0].getValue()
    center_g = gs[1].getValue()
    right_g = gs[2].getValue()

    # =============================================
    # READ PROXIMITY SENSORS
    # =============================================

    psValues = []

    for i in range(8):
        psValues.append(ps[i].getValue())

    front_left = psValues[7]
    front_right = psValues[0]

    obstacle = (
        front_left > OBSTACLE_THRESHOLD or
        front_right > OBSTACLE_THRESHOLD
    )

    # =============================================
    # OBSTACLE DETECTION
    # =============================================

    if obstacle:
        current_state = AVOID_OBSTACLE
        avoid_counter = 15

    # =============================================
    # STATE MACHINE
    # =============================================

    if current_state == FORWARD:

        leftSpeed = 4.0
        rightSpeed = 4.0

        # CENTER on line
        if center_g < LINE_THRESHOLD:

            leftSpeed = 4.0
            rightSpeed = 4.0

        # LINE on left
        elif left_g < LINE_THRESHOLD:

            current_state = TURN_LEFT

        # LINE on right
        elif right_g < LINE_THRESHOLD:

            current_state = TURN_RIGHT

        # LOST line
        else:

            leftSpeed = 2.0
            rightSpeed = -2.0

    # =============================================

    elif current_state == TURN_LEFT:

        leftSpeed = 1.0
        rightSpeed = 4.5

        if center_g < LINE_THRESHOLD:
            current_state = FORWARD

    # =============================================

    elif current_state == TURN_RIGHT:

        leftSpeed = 4.5
        rightSpeed = 1.0

        if center_g < LINE_THRESHOLD:
            current_state = FORWARD

    # =============================================

    elif current_state == AVOID_OBSTACLE:

        avoid_counter -= 1

        # Turn away
        if front_left > front_right:

            leftSpeed = 3.0
            rightSpeed = -2.0

        else:

            leftSpeed = -2.0
            rightSpeed = 3.0

        # Return to line following
        if avoid_counter <= 0:
            current_state = FORWARD

    # =============================================
    # APPLY SPEEDS
    # =============================================

    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)

    # =============================================
    # DEBUG
    # =============================================

    print("STATE:", current_state)
    print("GS:", left_g, center_g, right_g)
    print("PS:", front_left, front_right)