from controller import Robot, DistanceSensor, Motor, Camera # pyright: ignore
from enum import IntEnum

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
class Direction(IntEnum):
    NORTH = 0
    EAST = 1
    SOUTH = 2
    WEST = 3

class Node():
    def __init__(self):
        self.location = None # tuple representing the offset from the starting tile
        # represents the four tiles that the tile is bordering
        # [0] represents north, [1] -> east, [2] -> south, [3] -> west
        self.neighbors = [None, None, None, None]

        # used for dijkstra's
        self.distance = 999999
        self.previous = None

class MazeSolver():
    def __init__(self):
        self.position = (0, 0)
        self.stack = []
        self.seen_tiles= []

        # represents facing up, right, down, left (0, 1, 2, 3 respectively)
        # always update with direction = direction % 4
        self.direction = 0

    # ------------------ maze functions ------------------
    def get_location_plus_direction(self, location, direction):
        if(direction == 0): # up
            return (location[0], location[1] + 1)
        if(direction == 1): # right
            return (location[0] + 1, location[1])
        if(direction == 2): # down
            return (location[0], location[1] - 1)
        if(direction == 3): # left
            return (location[0] - 1, location[1])

    def get_tile_at_location_if_seen(self, location):
        for tile in self.seen_tiles:
            if (tile.location == location):
                return tile

        return None

    # assumes you are adding a tile that the robot can travel to from its current position
    # makes a new tile, connects it to the tile that the robot is on, adds to seen and stack
    def process_tile_in_front(self):

        # first, check if the thing that it is looking at is not a wall, if so, do nothing
        if (self.is_facing_wall()):
            return

        tile_location = self.get_location_plus_direction(self.position, self.direction)

        # create a new tile
        new_tile = Node()
        new_tile.location = tile_location

        # check tile isn't in seen
        if (self.get_tile_at_location_if_seen(tile_location) is not None):
            # if tile is already in seen, then the new_tile is actually one already seen
            new_tile = self.get_tile_at_location_if_seen(self.get_location_plus_direction(self.position, self.direction))
            return
        
        # link it to the tile that the robot is currently on
        robot_current_tile = self.get_tile_at_location_if_seen(self.position)
        # link current with new tile
        robot_current_tile.neighbors[self.direction] = new_tile
        # link new tile with current tile
        # (dir + 2) % 4 is opposite direction
        new_tile.neighbors[(self.direction + 2) % 4] = robot_current_tile 

        # add tile to seen
        self.seen_tiles.append(new_tile)

    # recursive backtracking approach
    # only used to pathfind between already seen nodes
    def get_path_to_seen_tile(self, destination_tile):
        # get all possible paths
        paths = self.recursive_get_path_from_tile(self.position, set(), [], destination_tile)

        # when this is working, it will return the shortest path of these
        # for now, return all for testing
        return paths

        
    def recursive_get_path_from_tile(self, current_tile, traveled_tiles, path, goal):
        # base case, current tile is the goal
        if (current_tile is goal):
            return path

        # add current tile to traveled
        traveled_tiles.add(current_tile)

        output_paths = []
        # make sure to add a copy of traveled_tiles for each child
        for i, neighbor in enumerate(current_tile.neighbors):
            # skip unseen tiles
            if (neighbor is None):
                continue
            # skip already searched tiles
            if (neighbor in traveled_tiles):
                continue

            # use a shallow copy to make sure that each function call
            # has its own list of previously traveled tiles
            copied_traveled_tiles = traveled_tiles.copy()

            # also used a copied path list because each iteration follows its own path
            copied_path = path.copy()
            
            # add direction to path
            copied_path.append(i) # don't forget that north == 0, east == 1... 

            paths = self.recursive_get_path_from_tile(neighbor, copied_traveled_tiles, copied_path, goal)
            
            for returned_path in paths:
                output_paths.append(returned_path)

        return output_paths

        pass

    # method to print graph in some readable format
    # for every tile print location and neighbors location if they exist
    def print_graph(self):
        for tile in self.seen_tiles: # loop over every tile in seen tiles
            directions = ['N', 'E', 'S', 'W']
            neighbors_str = []
            for i, neighbor in enumerate(tile.neighbors): # for every tile loop over its neighbor list
                if neighbor is not None:
                    neighbors_str.append(f"{directions[i]}:{neighbor.location}") # if not none should be in format like N:(0,1)
                
            neighbors_display = ', '.join(neighbors_str) if neighbors_str else 'none' # joins all non neighbors into string or none if all 4 empty
            print(f"Tile {tile.location} -> [{neighbors_display}]") # print tile own location followed by neighbors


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
        self.direction = (self.direction - 1) % 4 # turn, update direction
        
    def turn_right_90_slow(self):
        self.stop()
        leftMotor.setVelocity(0.2524 * MAX_SPEED)
        rightMotor.setVelocity(-0.2524 * MAX_SPEED)
        self.wait(22)
        self.stop()
        self.direction = (self.direction + 1) % 4 # turn, update direction

    # goes ever so slightly less than a tile
    # deviation is only noticable at 20+ tiles traveled straight
    def straight(self):
        self.stop()
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        self.wait(31)
        self.stop()

        # update location based on direction and current location
        self.position = self.get_location_plus_direction(self.position, self.direction)
        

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

    # testing function for mapping out the maze manually
    def follow_path_testing(self, path):
        for dir in path:
            curr_dir = self.direction
            if (curr_dir != dir):
                if (curr_dir == 0 and dir == 3):
                    self.turn_left_90_slow()
                elif (curr_dir == 3 and dir == 0):
                    self.turn_right_90_slow()
                elif (curr_dir < dir):
                    while (curr_dir != dir):
                        self.turn_right_90_slow()
                        curr_dir = self.direction
                elif (curr_dir > dir):
                    while (curr_dir != dir):
                        self.turn_left_90_slow()
                        curr_dir = self.direction

            self.straight()

            # testing, do a spin
            for _ in range(4):
                self.process_tile_in_front()
                self.turn_right_90_slow()
                self.wait(10)

    # ------------------ start (main function) ------------------
    def start(self):
        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)
        self.wait(10)

        # add the first tile to seen
        starting_tile = Node()
        starting_tile.location = (0,0)
        self.seen_tiles.append(starting_tile)
        
        # do mapping first
        # this should actually just map until all seen tiles are traversed

        # testing, do a spin
        for _ in range(4):
            self.process_tile_in_front()
            self.turn_right_90_slow()
            self.wait(10)

        path = [Direction.EAST,
                Direction.EAST,
                Direction.NORTH,
                Direction.WEST,
                Direction.WEST,
                Direction.NORTH,
                Direction.SOUTH,
                Direction.EAST,
                Direction.NORTH,
                Direction.EAST]

        path2 = [Direction.WEST,
                Direction.SOUTH,
                Direction.SOUTH,
                Direction.WEST]

        self.follow_path_testing(path)
        self.follow_path_testing(path2)

        self.print_graph()
        print("before printing")
        print(self.get_path_to_seen_tile(self.get_tile_at_location_if_seen((0,0))))
        print("after printing")
            

# ------------------ main ------------------
def main():
    solver = MazeSolver()
    solver.start()
    pass
    

main()
