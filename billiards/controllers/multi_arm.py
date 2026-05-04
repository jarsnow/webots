from controller import Robot, Camera, Lidar
from enum import Enum, IntEnum
from PIL import Image
import numpy as np


# =============================== DEFINITIONS ===============================
CAM_WIDTH = 640
CAM_HEIGHT = 640
TIME_STEP = 64

class Color(Enum):
    PURPLE = 0
    YELLOW = 1
    CYAN = 2
    MAGENTA = 3
    RED = 4
    GREEN = 5
    BLUE = 6

class Solver:
    def __init__(self):
        self.robot = Robot()
        self.motors = []

        self.camera = self.robot.getDevice("CAMERA")
        self.camera.enable(TIME_STEP)

        for i in range(4):
        
            if i == 0:
                holder = None
            else:
                holder = self.robot.getDevice(f"LINEAR_MOTOR_HOLDER{i}")
                
            tuple = (self.robot.getDevice(f"LINEAR_MOTOR_X{i}"),
                     self.robot.getDevice(f"LINEAR_MOTOR_Y{i}"),
                     self.robot.getDevice(f"LINEAR_MOTOR_Z{i}"),
                     holder)
                     
            self.motors.append(tuple)

        self.all_arms = self.motors[1:]


        # default values for arm velocities
        self.adjust_arm_velocities(self.motors[0], [10, 10, 10, None])
        for arm in self.all_arms:
            self.adjust_arm_velocities(arm, [10, 10, 10, 10])


        # example for changing arm velocities, this one sets the max velocities for the camera really high
        # so it can move to the right spot super fast
        self.adjust_arm_velocities(self.motors[0], [100, 100, 100, None])
        # the other, non-camera arms will look like this
        # self.adjust_arm_velocities(self.all_arms[0, 1, 2], [x_vel, y_vel, z_vel, holder_vel])

    def get_image_array(self):
        unmodified = np.array(self.camera.getImageArray(), dtype=np.uint8)

        # white out the bottom left
        for r in range(CAM_HEIGHT):
            for c in range(CAM_WIDTH):
                if (r >= CAM_HEIGHT - 140 and c <= 140):
                    unmodified[r][c] = [255, 255, 255]

        return unmodified
    
    # find bounding boxes for a color
    def get_midpoint(self, image_matrix, color):

        top = CAM_HEIGHT
        bottom = -1
        left = CAM_WIDTH
        right = -1

        for r in range(CAM_HEIGHT):
            for c in range(CAM_WIDTH):
                # keep track of topmost, bottommost, leftmost, and rightmost points
                if(self.check_pixel_color(image_matrix[r][c], color)):
                    top = min(top, r)
                    bottom = max(bottom, r)
                    left = min(left, c)
                    right = max(right, c)

        # find calculate midpoint
        midpoint = (int(np.average((top, bottom))), int(np.average((left, right))))
        
        return midpoint


    def check_pixel_color(self, pixel_rgb, color):
        TOLERANCE = 30 # tune to whatever is necessary, 10 seems to work fine
        # taken directly from imaging
        PURPLE = [104, 57, 174]
        YELLOW = [173, 176, 58]
        CYAN = [67, 175, 172]
        MAGENTA = [166, 67, 164]

        illuminated_color = []

        match (color):
            case (Color.PURPLE):
                illuminated_color = PURPLE
            case (Color.YELLOW):
                illuminated_color = YELLOW
            case (Color.CYAN):
                illuminated_color = CYAN
            case (Color.MAGENTA):
                illuminated_color = MAGENTA

        # calculate difference in each r,g,b pixel
        illuminated_difference = [abs(int(a) - int(b)) for a, b in zip(pixel_rgb, illuminated_color)]
        is_illuminated = (max(illuminated_difference) <= TOLERANCE)

        # if the max difference in either is under tolerance, then it is a red pixel
        return is_illuminated


    def wait(self, val):
        self.robot.step(TIME_STEP * val)


    def get_meters_from_pixels(self, image_coords):
        pixelToMeter = 10 / CAM_WIDTH
        realX = image_coords[0] * pixelToMeter
        realY = (CAM_HEIGHT - image_coords[1]) * pixelToMeter
        return (realX, realY)


    def go_to_coords(self, armNum, real_world_coords, wait=10, xOffset=1, yOffset=1):
        x = real_world_coords[0]
        y = real_world_coords[1]
        
        if armNum == 1:
            xOffset = 1.3
            yOffset = 1.3
        if armNum == 2:
            xOffset = .5
            yOffset = 1.3
        if armNum == 3:
            xOffset = 1.3
            yOffset = .5
            

        x = 10 - x - xOffset
        y = 10 - y - yOffset

        # go to ball position
        self.motors[armNum][0].setPosition(x)
        self.motors[armNum][1].setPosition(y)
        self.wait(wait)


    def go_to_pocket(self, armNum, color, wait=10):
        match color:
            case Color.RED:
                self.go_to_coords(armNum, (0.5, 9.5), wait=0)
            case Color.GREEN:
                self.go_to_coords(armNum, (0.5, 0.5), wait=0)
            case Color.BLUE:
                self.go_to_coords(armNum, (9.5, 0.5), wait=0)
        self.wait(wait)


    def go_to_cam_position(self, armNum, wait=10):
        self.motors[armNum][2].setPosition(51.6)
        self.motors[armNum][0].setPosition(4.1)
        self.motors[armNum][1].setPosition(4)
        self.wait(wait)


    # pickup all balls simultaneously
    def pickup_balls(self, wait=10):
   
        # go down
        for arm in self.all_arms:
            arm[2].setPosition(1.1)
        self.wait(10)

        # close holder motor
        for arm in self.all_arms:
            arm[3].setPosition(0)
        self.wait(5)

        # go back to respective heights
        for i in range(len(self.all_arms)):
            z = -1
            match i:
                case 0:
                    z = 3
                case 1:
                    z = 5
                case 2:
                    z = 7

            self.all_arms[i][2].setPosition(z) # this should be set to differing heights, when we have multiple arms
        self.wait(wait)


    def dropoff_balls(self, wait=0):

        # set position to slightly above the ground
        for arm in self.all_arms:
            arm[2].setPosition(1.3)
        self.wait(5)

        # open holder motor
        for arm in self.all_arms:
            arm[3].setPosition(0.4)

        self.wait(wait)


    def adjust_arm_velocities(self, arm, new_velocities):
        for i, motor in enumerate(arm):
            if motor is not None: # camera's index 3 will be None, for it not having a holder motor
                motor.setVelocity(new_velocities[i])


    def test_midpoints(self):
        # go to camera position
        self.go_to_cam_position(0)

        img_vals = self.get_image_array()
        img_vals_dup = self.get_image_array()

        midpoints = [self.get_midpoint(img_vals, Color.CYAN),
        self.get_midpoint(img_vals, Color.PURPLE),
        self.get_midpoint(img_vals, Color.MAGENTA),
        self.get_midpoint(img_vals, Color.YELLOW)]

        for r in range(CAM_HEIGHT):
            for c in range(CAM_WIDTH):
                for point in midpoints:
                    new_vec = np.array([r, c])
                    if (np.linalg.norm(new_vec - point) < 3):
                        img_vals_dup[r][c] = [255, 0, 0]

        img = Image.fromarray(img_vals_dup)
        img.save('/home/jarsnow/ez/classified.png')


    def solve(self):
        self.go_to_cam_position(0)
        img_vals = self.get_image_array()
        #self.motors[0][2].setPosition(3)
        self.wait(0)

        cyanCoords = self.get_meters_from_pixels(self.get_midpoint(img_vals, Color.CYAN))
        magentaCoords = self.get_meters_from_pixels(self.get_midpoint(img_vals, Color.MAGENTA))
        yellowCoords = self.get_meters_from_pixels(self.get_midpoint(img_vals, Color.YELLOW))


        #self.motors[0][0].setPosition(-1)
        #self.motors[0][1].setPosition(1)
        
        self.motors[1][2].setPosition(5)
        self.motors[2][2].setPosition(3)
        self.motors[3][2].setPosition(7)
        self.wait(5)


        self.go_to_coords(1, cyanCoords, wait=0)
        self.go_to_coords(2, magentaCoords, wait=0)
        self.go_to_coords(3, yellowCoords, wait=15)

        self.pickup_balls()
        
        self.go_to_pocket(1,Color.BLUE, wait=0)
        self.go_to_pocket(2,Color.RED, wait=0)
        self.go_to_pocket(3,Color.GREEN)

        self.dropoff_balls()


    def test(self):
        self.motors[3][2].setPosition(5)
        self.wait(10)
        test_coords = self.get_meters_from_pixels((0, 0))
        self.go_to_coords(3, test_coords, wait=10)


def main():
    solver = Solver()
    solver.solve()

main()
