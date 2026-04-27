from controller import Robot, Camera, Lidar
# ------------------ WHEELS ------------------
robot = Robot()

x_motor = robot.getDevice("LINEAR_MOTOR_X")
y_motor = robot.getDevice("LINEAR_MOTOR_Y")
z_motor = robot.getDevice("LINEAR_MOTOR_Z")
holder_motor = robot.getDevice("LINEAR_MOTOR_HOLDER")


positions = [1, 2, -2, -4, 5, 1, 0, 10, 1, 10, 5]


# go to ball position
robot.step(64 * 5)
x_motor.setPosition(5.2)
y_motor.setPosition(5.2)

# go down
robot.step(64 * 25)
z_motor.setPosition(1)

# close
robot.step(64 * 25)
holder_motor.setPosition(0)

# lift up
robot.step(64 * 25)
z_motor.setPosition(4)

# go to starting corner
robot.step(64 * 5)
x_motor.setPosition(0)
y_motor.setPosition(0)

# go to other corner
robot.step(64 * 25)
robot.step(64 * 5)
x_motor.setPosition(8.5)
y_motor.setPosition(8.5)

# drop
robot.step(64 * 25)
holder_motor.setPosition(0.4)
