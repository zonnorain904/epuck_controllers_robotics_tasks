from controller import Robot, Motor, PositionSensor
import math

# -------------------------------------------------------
# ROBOT INIT
# -------------------------------------------------------
robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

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
# ENCODERS
# -------------------------------------------------------
encoder = []
encoderNames = ['left wheel sensor', 'right wheel sensor']

for i in range(2):
    encoder.append(robot.getDevice(encoderNames[i]))
    encoder[i].enable(timestep)

oldEnc = [0.0, 0.0]

# -------------------------------------------------------
# POSE
# -------------------------------------------------------
x = -0.06
y = 0.436
phi = 0.0531

# -------------------------------------------------------
# PARAMETERS
# -------------------------------------------------------
R = 0.0205
D = 0.0565
A = 0.05

counter = 0
MAX_SPEED = 6.28

# =======================================================
# FUNCTIONS (NO NUMPY)
# =======================================================

def get_wheels_speed(enc, old, dt):
    wl = (enc[0] - old[0]) / dt
    wr = (enc[1] - old[1]) / dt
    return wl, wr


def get_robot_speeds(wl, wr, R, D):
    u = (R / 2.0) * (wr + wl)
    w = (R / D) * (wr - wl)
    return u, w


def get_cartesian_speeds(u, w, phi, a):
    dx = u * math.cos(phi) - a * w * math.sin(phi)
    dy = u * math.sin(phi) + a * w * math.cos(phi)
    dphi = w
    return dx, dy, dphi


def update_pose(x, y, phi, dx, dy, dphi, dt):
    phi = phi + dphi * dt

    if phi > math.pi:
        phi -= 2 * math.pi
    elif phi < -math.pi:
        phi += 2 * math.pi

    x = x + dx * dt
    y = y + dy * dt

    return x, y, phi


# =======================================================
# TRAJECTORY CONTROLLER
# =======================================================
def traj_tracking_controller(dxd, dyd, xd, yd, x, y, phi, a):

    KX = 1.0
    KY = 1.0

    ex = xd - x
    ey = yd - y

    if abs(ex) < 0.001 and abs(ey) < 0.001:
        ex = 0
        ey = 0

    u_ref = math.cos(phi) * (dxd + KX * ex) + math.sin(phi) * (dyd + KY * ey)

    w_ref = -(1 / a) * math.sin(phi) * (dxd + KX * ex) + \
             (1 / a) * math.cos(phi) * (dyd + KY * ey)

    return u_ref, w_ref


# =======================================================
# WHEEL COMMANDS + SATURATION
# =======================================================
def wheel_speed_commands(u_ref, w_ref, D, R):

    left = (2 * u_ref - D * w_ref) / (2 * R)
    right = (2 * u_ref + D * w_ref) / (2 * R)

    # saturation
    max_speed = 6.28

    if abs(left) > max_speed or abs(right) > max_speed:
        scale = max(abs(left), abs(right)) / max_speed
        left /= scale
        right /= scale

    return left, right


# =======================================================
# MAIN LOOP
# =======================================================
while robot.step(timestep) != -1:

    # ---------------------------------------------------
    # ENCODERS
    # ---------------------------------------------------
    enc = [encoder[0].getValue(), encoder[1].getValue()]

    wl, wr = get_wheels_speed(enc, oldEnc, dt)

    u, w = get_robot_speeds(wl, wr, R, D)

    dx, dy, dphi = get_cartesian_speeds(u, w, phi, A)

    x, y, phi = update_pose(x, y, phi, dx, dy, dphi, dt)

    oldEnc = enc.copy()

    # ---------------------------------------------------
    # TRAJECTORY (same as your lab)
    # ---------------------------------------------------
    xd = 0.0 + 0.3 * math.sin(0.005 * counter)
    yd = 0.436

    dxd = 0.3 * 0.005 * math.cos(0.005 * counter)
    dyd = 0.0

    # ---------------------------------------------------
    # CONTROLLER
    # ---------------------------------------------------
    u_ref, w_ref = traj_tracking_controller(
        dxd, dyd, xd, yd, x, y, phi, A
    )

    left, right = wheel_speed_commands(u_ref, w_ref, D, R)

    # ---------------------------------------------------
    # ACTUATE
    # ---------------------------------------------------
    leftMotor.setVelocity(left)
    rightMotor.setVelocity(right)

    counter += 1

    # ---------------------------------------------------
    # DEBUG
    # ---------------------------------------------------
    print("x=", round(x, 3),
          "y=", round(y, 3),
          "phi=", round(phi, 3),
          "u_ref=", round(u_ref, 3),
          "w_ref=", round(w_ref, 3))