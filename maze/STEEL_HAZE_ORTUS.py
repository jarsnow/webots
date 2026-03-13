



















"""                                                          *                                                                       
                                                      **#####*######                                                                 
                                            #*       **##############*                                                               
                                           #***     ####################*                                                            
                                           *       ##***######*#**##*# #######**         ***#*##*                                    
                                             *    ####*##########*#***###########**#######################*****            ****##* * 
                                             *    *#*###########      ##############**  **#*######################*#***#####*        
                                           #*##    *###*#*######*      ###*****##########################################            
                                     ***       *#**#**###**######*   *############*##*        *#*#######*##******###*#*#*            
            #*                 *##*     *****#***     *#*** *#####*  *###########**#############*##**#*####*#***#######*             
              *#*          ***  **#*                ****   *#* *####*#####* ############*  **#*##############*                       
                **       ##  **        **      *##**     *#*  *#########* *#*   *#######*####***                                     
                  *** ####**     *##*    **    #####*##*     #*  **###* **   *####*****##*##*                        #***##*#*****   
                    ### **    *#*      **##*  *#####***  *#*   **   *  *######**  #**###*                      *##**     *####*#**   
                     *#     #       ########  *#*#####      *#*  **#     *** *#####################*#### *##*          *   ****      
                 ** **            ***###** #     ******###*#**#   *#*  *##**    ***####**#*  *##*##**#*           #***#** *# **      
                #  *                       *                        **  *###*####**  *   ###**#### #*        *##*         ***        
               * *#    #**     *###*#######   ###**        **  *###*  *   *  *####   *##* *##** ***      *##                         
              * #*        **  *#*####**###**   *###*##    *   **   **  *          *###  ##*# *# *    ***                             
             #  *               *#* **      **      *#*##*          **  *  *         *##* *##                                        
            *  *       *#######*                                     **  *  *     ***  ***                                           
            * *#      ######*    ##                    #*  *          **     *   *                                                   
           *  *           *###*#   #** ***    **#         #**          #     *                                                       
             **      ###*              **#                 **          ** #* **                                                      
             *                             ###*#*           *                 #                                                      
             #  *#*                  *          ***                           *                                                      
 *#*  **    ###    ****##*              #         #*#                          **#** *#*                                             
             *                            #*     ***#                                     **                                         
                                            **##"""










































































from controller import Robot, DistanceSensor, Motor, Camera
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
class Distance(Enum):
    HALF = 0
    FULL = 1
    DIAGONAL = 2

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

        # used for solving
        self.eight_direction = 0

        # unturn these
        self.total_right_90_turns = 0

        # for printing start
        self.next_move_prints_start = False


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
            for i in range(4):
                # if tile was unseen, add it to stack
                if(not self.process_tile_in_front()):
                    # calculate location and add tile to stack
                    new_tile_location = self.get_location_plus_direction(self.position, self.direction)
                    to_visit_stack.insert(0, self.get_tile_at_location_if_seen(new_tile_location))

                # no need to turn right on the last search
                if (i != 3):
                    # do this to reduce some error from turning
                    if (sum(self.position) % 2):
                        self.turn_right_90_slow()
                    else:
                        self.turn_left_90_slow()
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

        tile_was_seen = False
        # check tile isn't in seen
        if (self.get_tile_at_location_if_seen(tile_location) is not None):
            # if tile is already in seen, then the new_tile is actually one already seen
            new_tile = self.get_tile_at_location_if_seen(self.get_location_plus_direction(self.position, self.direction))
            tile_was_seen = True
        
        # link it to the tile that the robot is currently on
        robot_current_tile = self.get_tile_at_location_if_seen(self.position)
        # link current with new tile
        robot_current_tile.neighbors[self.direction] = new_tile
        # link new tile with current tile
        # (dir + 2) % 4 is opposite direction
        new_tile.neighbors[(self.direction + 2) % 4] = robot_current_tile 

        # add tile to seen if tile isn't seen
        if (not tile_was_seen):
            self.seen_tiles.append(new_tile)
        return tile_was_seen


    # recursive backtracking approach
    # only used to pathfind between already seen nodes
    def get_path_to_seen_tile(self, destination_tile, test=False):
        current_tile = self.get_tile_at_location_if_seen(self.position)
        if (current_tile.location == destination_tile.location):
            return []

        # get all possible paths
        paths = self.recursive_get_path_from_tile(current_tile, set(), [], destination_tile)

        if (test):
            print(paths)

        # there is only one path, just return it
        if (type(paths[0]) == int):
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

            returned_paths = self.recursive_get_path_from_tile(neighbor, copied_traveled_tiles, copied_path, goal)

            if (returned_paths == []):
                continue

            if (type(returned_paths[0]) == int):
                output_paths.append(returned_paths)
                continue

            # add paths to output paths, if list is a list in a list
            # [[1,2,3], [1,2,2]] -> then append both twice
            if (type(returned_paths[0]) == list):
                for inner_list in returned_paths:
                    output_paths.append(inner_list)
                continue
            
        if (len(output_paths) == 1):
            return output_paths[0]

        return output_paths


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


    # turn towards a direction when solving
    def turn_towards_eight_directions(self, target_dir):
        working_dir = self.eight_direction
        # really dumb solution but just increment / decrement the value until it reaches dir

        right_turns_needed = 0
        # increment first, check for right turn
        for i in range(8):
            # let i represent the number of 45deg rotations currently turned
            if (working_dir == target_dir):
                right_turns_needed = i
            working_dir = (working_dir + 0.5) % 4

        # reset, then check for left turns
        working_dir = self.eight_direction
        left_turns_needed = 0
        # increment first, check for right turn
        for i in range(8):
            # let i represent the number of 45deg rotations currently turned
            if (working_dir == target_dir):
                left_turns_needed = i
            working_dir = (working_dir - 0.5) % 4

        # turn right if the number of right turns needed is equal or optimal
        if (right_turns_needed <= left_turns_needed):
            for _ in range(right_turns_needed):
                self.right_45()
            return

        # turn left
        for _ in range(left_turns_needed):
            self.left_45()


    def follow_path_eight_directions(self, fast_path):
        for distance, direction in fast_path:
            self.turn_towards_eight_directions(direction)
            
            match (distance):
                case Distance.HALF:
                    self.half_straight()
                case Distance.DIAGONAL:
                    self.diagonal_straight()
                case Distance.FULL:
                    self.straight()


    def turn_path_into_fast_directions(self, path):
        # send directions as distance and direction now, instead of just direction
        out = []

        # always add first direction as a half movement, same with last
        out.append((Distance.HALF, path[0]))
        
        for i in range(len(path) - 1):
            l_dir = path[i]
            r_dir = path[i + 1]

            # easy case, l and r are the same, so go straight one tile in that direction
            if (l_dir == r_dir):
                out.append((Distance.FULL, l_dir))
                continue
            
            # edge case, if the directions are 0,3 or 3,0, then just adjust direction to 3.5
            if (sorted([l_dir, r_dir]) == [0, 3]):
                out.append((Distance.DIAGONAL, 3.5))
                continue

            # usual case, l_dir != r_dir, move in the direction that they both point in, find by taking avg
            # ex: North = 0, East = 1, NE = 0.5
            avg = (l_dir + r_dir) / 2
            out.append((Distance.DIAGONAL, avg))
        
        # now add the last movement to get back onto the center of the tile
        out.append((Distance.HALF, path[len(path) - 1]))

        return out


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

    # undo turns done by mapping
    def undo_90_turns(self):
        print(self.total_right_90_turns)
        if (self.total_right_90_turns == 0):
            return

        if (self.total_right_90_turns < 0):
            for _ in range(self.total_right_90_turns):
                self.turn_right_90_slow()
            return

        for _ in range(self.total_right_90_turns):
            self.turn_left_90_slow()
        return


    # will turn almost a perfect 90 degree
    # for solving, turn a little faster
    def turn_left_90_slow(self):
        self.stop()
        leftMotor.setVelocity(-0.2524 * MAX_SPEED)
        rightMotor.setVelocity(0.2524 * MAX_SPEED)
        self.wait(22)
        self.stop()
        self.direction = (self.direction - 1) % 4 # turn, update direction
        self.total_right_90_turns -= 1
        

    def turn_right_90_slow(self):
        self.stop()
        leftMotor.setVelocity(0.2524 * MAX_SPEED)
        rightMotor.setVelocity(-0.2524 * MAX_SPEED)
        self.wait(22)
        self.stop()
        self.direction = (self.direction + 1) % 4 # turn, update direction
        self.total_right_90_turns += 1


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


    # ------------------ start (main function) ------------------
    def start(self):
        leftMotor.setVelocity(0)
        rightMotor.setVelocity(0)
        self.wait(10)

        # do mapping first
        self.map_maze()

        # go back to beginning
        self.follow_path(self.get_path_to_seen_tile(self.get_tile_at_location_if_seen((0,0))))

        # turn around 180 deg with slow turns
        self.turn_right_90_slow()
        self.wait(10)
        self.turn_right_90_slow()
        self.wait(10)

        self.next_move_prints_start = True

        # here is where we can indicate that we are starting to solve
        # update eight_direction before starting to solve
        self.eight_direction = self.direction

        # go to goal
        path = self.get_path_to_seen_tile(self.get_tile_at_location_if_seen(self.goal_location))
        
        # add direction to go into the goal
        path.append(self.goal_direction)

        fast_directions = self.turn_path_into_fast_directions(path)
        self.follow_path_eight_directions(fast_directions)


    def diagonal_straight(self):
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        robot.step(1390)


    def half_straight(self):
        if (self.next_move_prints_start):
            print("START")
            self.next_move_prints_start = False
        leftMotor.setVelocity(MAX_SPEED)
        rightMotor.setVelocity(MAX_SPEED)
        robot.step(965)
        

    def right_45(self):
        self.eight_direction = (self.eight_direction + 0.5) % 4
        leftMotor.setVelocity(0.2524 * 2 * MAX_SPEED)
        rightMotor.setVelocity(-0.2524 * 2 * MAX_SPEED)
        robot.step(324)
        self.stop()
        self.wait(1)
        

    def left_45(self):
        self.eight_direction = (self.eight_direction - 0.5) % 4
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
