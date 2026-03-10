from controller import Robot, DistanceSensor, Motor, Camera # pyright: ignore
from enum import Enum, IntEnum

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


# ------------------ definitions ------------------
class Direction(IntEnum):
    NORTH = 0
    EAST = 1
    SOUTH = 2
    WEST = 3

class Color(Enum):
    GRAY = 0
    RED = 1
    GREEN = 2

# ------------------ data structures ------------------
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
        self.seen_tiles = []

        self.goal_location = None
        self.goal_direction = None

        # represents facing up, right, down, left (0, 1, 2, 3 respectively)
        # always update with direction = direction % 4
        self.direction = 0

    # ------------------ maze functions ------------------
    def map_maze(self):
        # add the first tile to seen
        starting_tile = Node()
        starting_tile.location = (0,0)
        self.seen_tiles.append(starting_tile)

        # maintain a stack of the tiles to visit (dfs)
        to_visit_stack = [starting_tile]

        while (to_visit_stack):
            # pop off the first location
            next_to_visit = to_visit_stack.pop(0)

            # find the path to the location
            path = self.get_path_to_seen_tile(next_to_visit)

            # travel to location
            self.follow_path(path)

            # scan tiles around current location
            for _ in range(4):
                # if tile was unseen, add it to stack
                if(not self.process_tile_in_front()):
                    # calculate location and add tile to stack
                    new_tile_location = self.get_location_plus_direction(self.position, self.direction)
                    to_visit_stack.insert(0, self.get_tile_at_location_if_seen(new_tile_location))

                self.turn_right_90_slow()
                self.wait(5)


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
    # returns true if tile was already in seen, or was a wall
    # returns false if tile was previously unseen
    def process_tile_in_front(self):

        # first, check if the thing that it is looking at is not a wall, if so, do nothing
        if (self.is_facing_wall()):

            # check if facing green wall, if so, update goal info
            if (self.is_facing_green_wall()):
                self.goal_location = self.position
                self.goal_direction = self.direction
            return True

        tile_location = self.get_location_plus_direction(self.position, self.direction)

        # create a new tile
        new_tile = Node()
        new_tile.location = tile_location

        # check tile isn't in seen
        if (self.get_tile_at_location_if_seen(tile_location) is not None):
            # if tile is already in seen, then the new_tile is actually one already seen
            new_tile = self.get_tile_at_location_if_seen(self.get_location_plus_direction(self.position, self.direction))
            return True
        
        # link it to the tile that the robot is currently on
        robot_current_tile = self.get_tile_at_location_if_seen(self.position)
        # link current with new tile
        robot_current_tile.neighbors[self.direction] = new_tile
        # link new tile with current tile
        # (dir + 2) % 4 is opposite direction
        new_tile.neighbors[(self.direction + 2) % 4] = robot_current_tile 

        # add tile to seen
        self.seen_tiles.append(new_tile)
        return False

    # recursive backtracking approach
    # only used to pathfind between already seen nodes
    def get_path_to_seen_tile(self, destination_tile):
        current_tile = self.get_tile_at_location_if_seen(self.position)
        if (current_tile.location == destination_tile.location):
            return []

        # get all possible paths
        paths = self.recursive_get_path_from_tile(current_tile, set(), [], destination_tile)

        # there is only one path, just return it
        if (type(paths[0] == int)):
            return paths

        # for now, just sort by the least number of tiles traveled
        # TODO: change this to least number of tiles, then turns
        fastest_path = min(paths, key=len)
        return fastest_path
        
    def recursive_get_path_from_tile(self, current_tile, traveled_tiles, path, goal):

        # base case, current tile is the goal
        if (current_tile is goal):
            return path.copy()

        # use a shallow copy to make sure that each function call
        # has its own list of previously traveled tiles
        copied_traveled_tiles = traveled_tiles.copy()

        # add current tile to traveled
        copied_traveled_tiles.add(current_tile)

        output_paths = []
        # make sure to add a copy of traveled_tiles for each child
        for i, neighbor in enumerate(current_tile.neighbors):
            # skip unseen tiles
            if (neighbor is None):
                continue
            # skip already searched tiles
            if (neighbor in copied_traveled_tiles):
                continue

            # also used a copied path list because each iteration follows its own path
            copied_path = path.copy()
            
            # add direction to path
            copied_path.append(i) # don't forget that north == 0, east == 1... 

            returned_path = self.recursive_get_path_from_tile(neighbor, copied_traveled_tiles, copied_path, goal)

            if (returned_path != []):
                output_paths.append(returned_path)

        if (len(output_paths) == 1):
            return output_paths[0]

        return output_paths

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

        is_gray = self.check_pixel_color(pixel_rgb, Color.GRAY)
        is_red = self.check_pixel_color(pixel_rgb, Color.RED)
        is_green = self.check_pixel_color(pixel_rgb, Color.GREEN)

        return is_gray or is_red or is_green

    # special for end
    def is_facing_green_wall(self):
        MID_X = CAM_WIDTH // 2
        TOP_Y = 0
        img = camera.getImage()
        pixel_rgb = [camera.imageGetRed(img, CAM_WIDTH, MID_X, TOP_Y),
                 camera.imageGetGreen(img, CAM_WIDTH, MID_X, TOP_Y),
                 camera.imageGetBlue(img, CAM_WIDTH, MID_X, TOP_Y)]
        is_green = self.check_pixel_color(pixel_rgb, Color.GREEN)

        return is_green

    # maybe split into illuminated / non illuminated to keep track of direction?
    # turning is already pretty good at keeping direction, so this may be unneccessary
    def check_pixel_color(self, pixel_rgb, color):
        TOLERANCE = 10 # tune to whatever is necessary, 10 seems to work fine
        # taken directly from imaging
        ILLUMINATED_GRAY = [207, 208, 212]
        SHADOWED_GRAY = [71, 76, 96]

        ILLUMINATED_RED = [206, 26, 29]
        SHADOWED_RED = [71, 11, 13]

        ILLUMINATED_GREEN = [26, 213, 28]
        SHADOWED_GREEN = [10, 76, 14]

        illuminated_color = []
        shadowed_color = []

        match (color):
            case (Color.GRAY):
                illuminated_color = ILLUMINATED_GRAY
                shadowed_color = SHADOWED_GRAY
            case (Color.RED):
                illuminated_color = ILLUMINATED_RED
                shadowed_color = SHADOWED_RED
            case (Color.GREEN):
                illuminated_color = ILLUMINATED_GREEN
                shadowed_color = SHADOWED_GREEN

        # calculate difference in each r,g,b pixel
        illuminated_difference = [abs(a - b) for a, b in zip(pixel_rgb, illuminated_color)]
        shadowed_difference = [abs(a - b) for a, b in zip(pixel_rgb, shadowed_color)]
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

    def is_pixel_green(self, pixel_rgb):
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
    def follow_path(self, path):
        for dir in path:
            curr_dir = self.direction
            if (curr_dir != dir):
                if (curr_dir == 0 and dir == 3):
                    self.turn_left_90_slow()
                    self.wait(5)
                elif (curr_dir == 3 and dir == 0):
                    self.turn_right_90_slow()
                    self.wait(5)
                elif (curr_dir < dir):
                    while (curr_dir != dir):
                        self.turn_right_90_slow()
                        self.wait(5)
                        curr_dir = self.direction
                elif (curr_dir > dir):
                    while (curr_dir != dir):
                        self.turn_left_90_slow()
                        self.wait(5)
                        curr_dir = self.direction

            self.straight()
            self.wait(5)

    def turn_towards_direction(self, dir):
        curr_dir = self.direction
        if (curr_dir != dir):
            if (curr_dir == 0 and dir == 3):
                self.turn_left_90_slow()
                self.wait(5)
            elif (curr_dir == 3 and dir == 0):
                self.turn_right_90_slow()
                self.wait(5)
            elif (curr_dir < dir):
                while (curr_dir != dir):
                    self.turn_right_90_slow()
                    self.wait(5)
                    curr_dir = self.direction
            elif (curr_dir > dir):
                while (curr_dir != dir):
                    self.turn_left_90_slow()
                    self.wait(5)
                    curr_dir = self.direction

    # ------------------ start (main function) ------------------
    def start(self):
        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)
        self.wait(10)

        # do mapping first
        self.map_maze()

        # go back to beginning
        self.follow_path(self.get_path_to_seen_tile(self.get_tile_at_location_if_seen((0,0))))
        self.follow_path(self.get_path_to_seen_tile(self.get_tile_at_location_if_seen(self.goal_location)))
        self.turn_towards_direction(self.goal_direction)
        self.straight()

    def half_straight(self):
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        robot.step(965) #992
        
    def right_45(self):
        leftMotor.setVelocity(0.2524 * 2 * MAX_SPEED)
        rightMotor.setVelocity(-0.2524 * 2 * MAX_SPEED)
        robot.step(324)
        self.stop()
        self.wait(1)
        
    def left_45(self):
        leftMotor.setVelocity(-0.2524 * 2 * MAX_SPEED)
        rightMotor.setVelocity(0.2524 * 2 * MAX_SPEED)
        robot.step(324)
        self.stop()
        self.wait(1)
        
    def solve_right_turn(self):
        self.half_straight()
        self.stop()
        self.right_45()
        self.stop()
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        robot.step(1390)
        self.stop()
        self.right_45()
      
    def solve_left_turn(self):
        self.half_straight()
        self.stop()
        self.left_45()
        self.stop()
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        robot.step(1390)
        self.stop()
        self.left_45()
        
# ------------------ main ------------------
def main():
    solver = MazeSolver()
    solver.start()
    pass
    

main()