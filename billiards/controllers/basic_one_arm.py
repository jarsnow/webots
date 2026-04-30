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

        self.x_motor = self.robot.getDevice("LINEAR_MOTOR_X")
        self.y_motor = self.robot.getDevice("LINEAR_MOTOR_Y")
        self.z_motor = self.robot.getDevice("LINEAR_MOTOR_Z")
        self.holder_motor = self.robot.getDevice("LINEAR_MOTOR_HOLDER")

        self.camera = self.robot.getDevice("CAMERA")
        self.camera.enable(TIME_STEP)


    def get_image_array(self):
        return np.array(self.camera.getImageArray(), dtype=np.uint8)

    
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


    def go_to_coords(self, real_world_coords, wait=10):
        x = real_world_coords[0]
        y = real_world_coords[1]

        x = 10 - x - 1
        y = 10 - y - 1

        # go to ball position
        self.x_motor.setPosition(x)
        self.y_motor.setPosition(y)
        self.wait(wait)


    def go_to_pocket(self, color, wait=10):
        match(color):
            case Color.RED:
                self.go_to_coords((0.5, 9.5))
            case Color.GREEN:
                self.go_to_coords((0.5, 0.5))
            case Color.BLUE:
                self.go_to_coords((9.5, 0.5))
        self.wait(wait)


    def go_to_cam_position(self, wait=25):
        self.z_motor.setPosition(13)
        self.x_motor.setPosition(4)
        self.y_motor.setPosition(4)
        self.wait(wait)


    def pickup_ball(self, wait=5):
        self.z_motor.setPosition(1)
        self.wait(10)
        self.holder_motor.setPosition(0)
        self.wait(10)
        self.z_motor.setPosition(3) # this should be set to differing heights, when we have multiple arms
        self.wait(3)
        self.wait(wait)
        pass

    def dropoff_ball(self, wait=15):
        self.holder_motor.setPosition(0.4)
        self.wait(wait)

    def test_midpoints(self):
        # go to camera position
        self.go_to_cam_position()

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
                    if (np.linalg.norm(new_vec - point) < 5):
                        img_vals_dup[r][c] = [255, 0, 0]

        img = Image.fromarray(img_vals_dup)
        img.save('/home/jarsnow/ez/classified.png')


    def solve(self):
        self.go_to_cam_position()
        img_vals = self.get_image_array()
        self.z_motor.setPosition(3)
        self.wait(20)
        midpoints = [self.get_midpoint(img_vals, Color.CYAN),
        self.get_midpoint(img_vals, Color.MAGENTA),
        self.get_midpoint(img_vals, Color.YELLOW)]

        ball_colors = [Color.CYAN, Color.MAGENTA, Color.YELLOW]
        pocket_colors = [Color.BLUE, Color.RED, Color.GREEN]

        for ball_color, pocket_color in zip(ball_colors, pocket_colors):
            ball_coords = self.get_meters_from_pixels(self.get_midpoint(img_vals, ball_color))
            self.go_to_coords(ball_coords, wait=20)
            self.pickup_ball(wait=20)
            self.go_to_pocket(pocket_color)
            self.dropoff_ball()

    

    def test(self):
        self.z_motor.setPosition(1)
        self.wait(10)


def main():
    solver = Solver()
    solver.solve()

main()
