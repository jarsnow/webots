from controller import Robot, Camera, Lidar
# ------------------ WHEELS ------------------
robot = Robot()

x_motor = robot.getDevice("LINEAR_MOTOR_X")
y_motor = robot.getDevice("LINEAR_MOTOR_Y")
z_motor = robot.getDevice("LINEAR_MOTOR_Z")

positions = [1, 2, 3, 4, 5, 1, 0, 10, 1, 10, 5]

for val in positions:

    # wait a few 
    robot.step(64 * 20)
    z_motor.setPosition(val)
    robot.step(64 * 5)
    x_motor.setPosition(val)
    robot.step(64 * 5)
    y_motor.setPosition(val)

