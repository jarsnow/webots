from controller import Robot, Camera, Lidar
import math

TIME_STEP = 64
MAX_SPEED = 10

robot = Robot()

# ------------------ CAMERA ------------------
camera = robot.getDevice('camera')
camera.enable(TIME_STEP)
cam_width = camera.getWidth()
cam_height = camera.getHeight()

# ------------------ LIDAR ------------------
lidar = robot.getDevice('LDS-01')
lidar.enable(TIME_STEP)

lidar_resolution = lidar.getHorizontalResolution()
lidar_fov = lidar.getFov()

# ------------------ WHEELS ------------------
wheels = []
wheel_names = [
    'front_left_wheel',
    'front_right_wheel',
    'back_left_wheel',
    'back_right_wheel'
]
for name in wheel_names:
    w = robot.getDevice(name)
    w.setPosition(float('inf'))
    w.setVelocity(0.0)
    wheels.append(w)

def set_speed(left, right):
    wheels[0].setVelocity(left)   # front left
    wheels[2].setVelocity(left)   # back left
    wheels[1].setVelocity(right)  # front right
    wheels[3].setVelocity(right)  # back right

# ------------------ DISTANCE SENSORS ------------------
ds_names = ['ds_front_left', 'ds_front_right', 'ds_back', 'ds_right', 'ds_left']
distance_sensors = {}
for name in ds_names:
    ds = robot.getDevice(name)
    ds.enable(TIME_STEP)
    distance_sensors[name] = ds

def get_ds(name):
    return distance_sensors[name].getValue()

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def is_yellow(r, g, b):
    if r > 140 and g > 140 and b < 100:
        return True
    if r > 160 and g > 160 and b < 130 and r > b + 50 and g > b + 50:
        return True
    if r > 100 and g > 100 and b < 60 and r > b + 60 and g > b + 60:
        return True
    return False

def get_lidar_distances():
    return list(lidar.getRangeImage())

def get_lidar_sector(distances, sector='front'):
    n = len(distances)
    sectors = {
        'left':        distances[0           : n // 5],
        'front-left':  distances[n // 5      : 2 * n // 5],
        'front':       distances[2 * n // 5  : 3 * n // 5],
        'front-right': distances[3 * n // 5  : 4 * n // 5],
        'right':       distances[4 * n // 5  :],
    }
    readings = sectors.get(sector, [])
    return min((d for d in readings if not math.isinf(d)), default=float('inf'))

# ------------------ PHASE TRACKING ------------------
ANGLE_CHARGE_DURATION = 0.65
REVERSE_DURATION = 1.8
SEARCH_WAIT = 7.0 # seconds to wait before spinning to find ball

elapsed = 0.0
angle_phase_done = False
reverse_phase_done = False
search_start_time = None  # set when tracking phase begins but ball not in view

# ------------------ MAIN LOOP ------------------
while robot.step(TIME_STEP) != -1:
    leftSpeed = 0.0
    rightSpeed = 0.0

    elapsed += TIME_STEP / 1000.0

    if not angle_phase_done and elapsed >= ANGLE_CHARGE_DURATION:
        angle_phase_done = True
    if angle_phase_done and not reverse_phase_done and elapsed >= ANGLE_CHARGE_DURATION + REVERSE_DURATION:
        reverse_phase_done = True

    # ================= LIDAR READING =================
    distances = get_lidar_distances()
    front_dist = get_lidar_sector(distances, 'front')

    # ================= YELLOW DETECTION =================
    image = camera.getImage()
    yellow_x_sum = 0
    yellow_count = 0

    for y in range(cam_height):
        for x in range(cam_width):
            r = Camera.imageGetRed(image, cam_width, x, y)
            g = Camera.imageGetGreen(image, cam_width, x, y)
            b = Camera.imageGetBlue(image, cam_width, x, y)
            if is_yellow(r, g, b):
                yellow_x_sum += x
                yellow_count += 1

    if not angle_phase_done:
        # curve from the left: right wheel faster so we arc left-to-right into the ball
        leftSpeed  = 0.65 * MAX_SPEED
        rightSpeed = MAX_SPEED

    elif not reverse_phase_done:
        # brief reverse before tracking
        leftSpeed  = -0.4 * MAX_SPEED
        rightSpeed = -0.4 * MAX_SPEED

    elif yellow_count > 1:
        # ball found — reset search timer and track normally
        search_start_time = None
        avg_x = yellow_x_sum / yellow_count
        if avg_x < cam_width * 0.4:
            leftSpeed  = 0.5 * MAX_SPEED
            rightSpeed = MAX_SPEED
        elif avg_x > cam_width * 0.6:
            leftSpeed  = MAX_SPEED
            rightSpeed = 0.5 * MAX_SPEED
        else:
            leftSpeed  = MAX_SPEED
            rightSpeed = MAX_SPEED

    else:
        # ball not in view — start or check search timer
        if search_start_time is None:
            search_start_time = elapsed
        time_searching = elapsed - search_start_time

        if time_searching < SEARCH_WAIT:
            # wait for ball to come into fov
            leftSpeed  = 0.0
            rightSpeed = 0.0
        else:
            # spin in place to scan for the ball
            leftSpeed  = -0.4 * MAX_SPEED
            rightSpeed =  0.4 * MAX_SPEED

    set_speed(leftSpeed, rightSpeed)