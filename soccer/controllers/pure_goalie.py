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
    """
    Returns the distance reading (in meters) for a named sensor.
    
    Available sensors:
        'DS_FRONT_LEFT', 'DS_FRONT_RIGHT', 'DS_BACK', 'DS_RIGHT', 'DS_LEFT'
    
    Example usage:
        if get_ds('DS_FRONT_LEFT') < 0.2:
            print("Close to something on the front-left!")
    """
    return distance_sensors[name].getValue()
    
def wait(val):
    for _ in range(val):
        robot.step(TIME_STEP)

# drive back for x timesteps
for wheel in wheels:
    wheel.setVelocity(-1 * MAX_SPEED)
wait(14)
for wheel in wheels:
    wheel.setVelocity(0)

# pause, then turn 90 degrees right
wait(1)
wheels[0].setVelocity(MAX_SPEED / 2)
wheels[2].setVelocity(MAX_SPEED / 2)
wheels[1].setVelocity(-1 * MAX_SPEED / 2)
wheels[3].setVelocity(-1 * MAX_SPEED / 2)
wait(12)
for wheel in wheels:
    wheel.setVelocity(0)

# drive forward slightly
wheels[0].setVelocity(MAX_SPEED)
wheels[1].setVelocity(MAX_SPEED)
wheels[2].setVelocity(MAX_SPEED)
wheels[3].setVelocity(MAX_SPEED)
wait(1)
for wheel in wheels:
    wheel.setVelocity(0)


# ------------------ MAIN LOOP ------------------
while robot.step(TIME_STEP) != -1:
    # drive backwards, then forward
    wheels[0].setVelocity(MAX_SPEED)
    wheels[1].setVelocity(MAX_SPEED)
    wheels[2].setVelocity(MAX_SPEED)
    wheels[3].setVelocity(MAX_SPEED)
    wait(10)
    # stop all motion for 1 time step
    for wheel in wheels:
        wheel.setVelocity(0)
    wait(1)
    wheels[0].setVelocity(-1 * MAX_SPEED)
    wheels[1].setVelocity(-1 * MAX_SPEED)
    wheels[2].setVelocity(-1 * MAX_SPEED)
    wheels[3].setVelocity(-1 * MAX_SPEED)
    wait(10)
    # stop all motion for 1 time step
    for wheel in wheels:
        wheel.setVelocity(0)
    wait(1)

