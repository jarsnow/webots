from controller import Robot, DistanceSensor, Motor, Camera # pyright: ignore
from enum import Enum

# robot constants
TIME_STEP = 64
MAX_SPEED = 6.28
THRESHOLD = 90.0
CAM_WIDTH = 52
CAM_HEIGHT = 39
MAZE_SIZE = 6

# ------------------ create robot (boilerplate) ------------------
robot = Robot()

psNames = ['ps0','ps1','ps2','ps3','ps4','ps5','ps6','ps7']
ps = []
for name in psNames:
    sensor = robot.getDevice(name)
    sensor.enable(TIME_STEP)
    ps.append(sensor)

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

print("cam enabled")
camera = robot.getDevice('camera')
camera.enable(TIME_STEP)

# ------------------ data structures ------------------

class MazeSolver():

    # ------------------ movement helper functions ------------------
    def stop(self):
        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)

    # will turn almost a perfect 90 degree
    # for solving, turn a little faster
    def turn_left_90_slow(self):
        self.stop()
        leftMotor.setVelocity(-0.2524 * MAX_SPEED)
        rightMotor.setVelocity(0.2524 * MAX_SPEED)
        self.wait(22)
        self.stop()
        
    def turn_right_90_slow(self):
        self.stop()
        leftMotor.setVelocity(0.2524 * MAX_SPEED)
        rightMotor.setVelocity(-0.2524 * MAX_SPEED)
        self.wait(22)
        self.stop()

    # goes ever so slightly less than a tile
    # deviation is only noticable at 20+ tiles traveled straight
    def straight(self):
        self.stop()
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        self.wait(31)
        self.stop()

    def wait(self, val):
        for _ in range(val):
            robot.step(TIME_STEP)


    # ------------------ camera operation ------------------
    # simple implementation here
    # works off the observation that when the puck is centered directly in the middle of a tile,
    # the top row of pixels will only be that of the wall color
    # simply take the midpoint of the top row of pixels and see what color it is
    def is_facing_wall(self):
        MID_X = CAM_WIDTH // 2
        TOP_Y = 0
        img = camera.getImage()
        pixel_rgb = [camera.imageGetRed(img, CAM_WIDTH, MID_X, TOP_Y),
                 camera.imageGetGreen(img, CAM_WIDTH, MID_X, TOP_Y),
                 camera.imageGetBlue(img, CAM_WIDTH, MID_X, TOP_Y)]

        return self.is_pixel_gray(pixel_rgb) or self.is_pixel_red(pixel_rgb)

    # maybe split into illuminated / non illuminated to keep track of direction?
    # turning is already pretty good at keeping direction, so this may be unneccessary
    def is_pixel_gray(self, pixel_rgb):
        TOLERANCE = 10
        # taken directly from imaging
        ILLUMINATED_GRAY = [207, 208, 212]
        SHADOWED_GRAY = [71, 76, 96]

        # calculate difference in each r,g,b pixel
        illuminated_difference = [abs(a - b) for a, b in zip(pixel_rgb, ILLUMINATED_GRAY)]
        shadowed_difference = [abs(a - b) for a, b in zip(pixel_rgb, SHADOWED_GRAY)]
        is_illuminated = (max(illuminated_difference) <= TOLERANCE)
        is_shadowed = (max(shadowed_difference) <= TOLERANCE)

        # if the max difference in either is under tolerance, then it is a red pixel
        return is_illuminated or is_shadowed

    def is_pixel_red(self, pixel_rgb):
        TOLERANCE = 10
        # taken directly from imaging
        ILLUMINATED_RED = [206, 26, 29]
        SHADOWED_RED = [71, 11, 13]

        # calculate difference in each r,g,b pixel
        illuminated_difference = [abs(a - b) for a, b in zip(pixel_rgb, ILLUMINATED_RED)]
        shadowed_difference = [abs(a - b) for a, b in zip(pixel_rgb, SHADOWED_RED)]
        is_illuminated = (max(illuminated_difference) <= TOLERANCE)
        is_shadowed = (max(shadowed_difference) <= TOLERANCE)

        # if the max difference in either is under tolerance, then it is a red pixel
        return is_illuminated or is_shadowed

    def start(self):
        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)
        self.wait(1)

        # turn until sees wall
        while (not self.is_facing_wall()):
            self.turn_right_90_slow()
            self.wait(10)

        # now facing a wall, turn left
        self.turn_left_90_slow()
        self.wait(10)

        # each start of this iteration assumes the robot is already hugging a right wall
        while(1):
            # if facing a wall, turn left
            if (self.is_facing_wall()):
                self.turn_left_90_slow()
                self.wait(10)
                continue

            # if there is no wall, go forward
            self.straight()
            self.wait(10)

            # now check if there is a wall to the right
            self.turn_right_90_slow()
            self.wait(10)
            # if there is, then turn back to original orientation, then continue
            if (self.is_facing_wall()):
                self.turn_left_90_slow()
                self.wait(10)
                continue

            # if there is no wall, then move forward
            self.straight()
            self.wait(10)
            # now check if there is a wall to your right
            self.turn_right_90_slow()
            self.wait(10)
            # if there is a wall there, then turn left, and continue
            if (self.is_facing_wall()):
                self.turn_left_90_slow()
                self.wait(10)
                continue
            # since there is no wall, go forward and repeat
            self.straight()
            self.wait(10)

# ------------------ main ------------------
def main():
    solver = MazeSolver()
    solver.start()
    pass
    

main()
