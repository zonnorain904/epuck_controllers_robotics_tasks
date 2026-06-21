from controller import Robot, Camera, Motor
import numpy as np
import cv2

def detect_line_position_2(thresh):
    h, w = thresh.shape

    # bottom row use karo
    row = thresh[h//2]

    white_pixels = np.where(row == 255)[0]

    if len(white_pixels) > 0:
        cx = int(np.mean(white_pixels))
    else:
        cx = w // 2

    return cx - (w // 2)

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Camera
camera = robot.getDevice("camera")
camera.enable(timestep)

# Motors
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

MAX_SPEED = 4.5
Kp = 0.02
print("LINE FOLLOW START")

while robot.step(timestep) != -1:
    width = camera.getWidth()
    height = camera.getHeight()

    image = camera.getImage()

    if image is None:
        continue

    # convert image
    img = np.frombuffer(image, np.uint8).reshape((height, width, 4))
    img = img[:, :, :3]

    # resize for processing
    img = cv2.resize(img, (320, 240))

    # region of interest (bottom part)
    roi = img[140:240, :]

    # grayscale + blur
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5,5), 0)

    # THRESHOLD (final tuned)
    _, thresh = cv2.threshold(blur, 100, 255, cv2.THRESH_BINARY_INV)

    # find center of line
    moments = cv2.moments(thresh)

    if moments["m00"] != 0:
        cx = int(moments["m10"] / moments["m00"])
    else:
        cx = 160

    offset = cx - 160
    correction = Kp * offset

    # motor control
    left_speed = MAX_SPEED + correction
    right_speed = MAX_SPEED - correction

    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    # show windows
    cv2.imshow("Camera", img)
    cv2.imshow("Binary", thresh)
    cv2.waitKey(1)