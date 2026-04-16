from controller import Robot, Camera, Lidar
# ------------------ WHEELS ------------------
robot = Robot()

motor = robot.getDevice("LINEAR_MOTOR_Z")

positions = [1, 2, 3, 4, 5, 1, 10, 1, 10]

for val in positions:

    # wait a few 
    robot.step(64 * 20)
    motor.setPosition(val)

