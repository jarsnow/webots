from controller import Robot, DistanceSensor, Motor, Camera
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

camera = robot.getDevice('camera')
camera.enable(TIME_STEP)






# ------------------ data structures ------------------
# data structures for mapping the maze
# represent tiles as (r, c) tuples
# stack for DFS of the tiles
to_visit_stack = []
tiles_visited = set()
maze = []

# ------------------ robot information ------------------
location = (0, 0) # uses simple maze coordinates

# represents facing north, east, south, west (0, 1, 2, 3 respectively)
# always update with direction = direction % 4
direction = 0


# ------------------ helper functions ------------------
def stop():
    leftMotor.setVelocity(0)
    rightMotor.setVelocity(0)

# will turn almost a perfect 90 degree
# for solving, turn a little faster
def turn_left_90_slow():
    stop()
    leftMotor.setVelocity(-0.2524 * MAX_SPEED)
    rightMotor.setVelocity(0.2524 * MAX_SPEED)
    wait(22)
    stop()
    
def turn_right_90_slow():
    stop()
    leftMotor.setVelocity(0.2524 * MAX_SPEED)
    rightMotor.setVelocity(-0.2524 * MAX_SPEED)
    wait(22)
    stop()

# goes ever so slightly less than a tile
# deviation is only noticable at 20+ tiles traveled straight
def straight():
    stop()
    leftMotor.setVelocity(MAX_SPEED)
    rightMotor.setVelocity(MAX_SPEED)
    wait(31)
    stop()

def wait(val):
    for _ in range(val):
        robot.step(TIME_STEP)


# ------------------ camera operation ------------------
# simple implementation here
# works off the observation that when the puck is centered directly in the middle of a tile,
# the top row of pixels will only be that of the wall color
# simply take the midpoint of the top row of pixels and see what color it is
def is_facing_wall():
    MID_X = CAM_WIDTH // 2
    TOP_Y = 0
    img = camera.getImage()
    pixel_rgb = [camera.imageGetRed(img, CAM_WIDTH, MID_X, TOP_Y),
             camera.imageGetGreen(img, CAM_WIDTH, MID_X, TOP_Y),
             camera.imageGetBlue(img, CAM_WIDTH, MID_X, TOP_Y)]

    return is_pixel_gray(pixel_rgb)

# maybe split into illuminated / non illuminated to keep track of direction?
# turning is already pretty good at keeping direction, so this may be unneccessary
def is_pixel_gray(pixel_rgb):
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

# ------------------ maze functions ------------------
class Tile(Enum):
    UNVISITED_TILE = 0
    VISITED_TILE = 1
    NO_WALL = 2
    WALL_PRESENT = 3
    UNSEEN_WALL = 4
    CORNER = 5

# intialize maze
def initialize_maze():
    # initialize an 11x11 matrix of -1's
    maze = [([-1] * (2 * MAZE_SIZE - 1)) for _ in range(2 * MAZE_SIZE - 1)]

    for r in range(2 * MAZE_SIZE - 1):
        for c in range(2 * MAZE_SIZE - 1):
            # set all tiles to unseen
            if ((r % 2 == 0) and (c % 2 == 0)): # look at how the tiles are arranged in the notebook
                maze[r][c] = Tile.UNVISITED_TILE # pyright: ignore
    
            # set up the corners next
            if ((r % 2 == 1) and (c % 2 == 1)): # look at how the tiles are arranged in the notebook
                maze[r][c] = Tile.CORNER # pyright: ignore

            # set all walls to unseen
            if ((r + c) % 2 == 1): # look at how the tiles are arranged in the notebook
                maze[r][c] = Tile.UNSEEN_WALL # pyright: ignore

    return maze

# uses simple maze coordinates (max(r) == 6, not 11)
def record_tile(maze, r, c):
    maze[2 * r][2 * c] = Tile.VISITED_TILE

# uses simple maze coordinates (max(r) == 6, not 11)
def record_wall(maze, direction, r, c):
    advanced_coordinates = (2 * r, 2 * c)
    
    direction_offset = (0, 0)
    match(direction):
        case 0:
            pass
            # issue arises here, hard to know which direction you start in


# ------------------ main ------------------
def main():
    print(initialize_maze())

main()
