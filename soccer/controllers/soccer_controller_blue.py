from controller import Robot, Camera, Lidar
import math

TIME_STEP = 64
MAX_SPEED = 10
robot = Robot()

# ------------------ CAMERA ------------------
camera = robot.getDevice('camera')
camera.enable(TIME_STEP)
cam_width = camera.getWidth()
cam_height = camera.getHeight()

# ------------------ LIDAR ------------------
lidar = robot.getDevice('LDS-01')
lidar.enable(TIME_STEP)

lidar_resolution = lidar.getHorizontalResolution()
lidar_fov = lidar.getFov()
# ------------------ WHEELS ------------------
wheels = []
wheel_names = [
    'front_left_wheel',
    'front_right_wheel',
    'back_left_wheel',
    'back_right_wheel'
]
for name in wheel_names:
    w = robot.getDevice(name)
    w.setPosition(float('inf'))
    w.setVelocity(0.0)
    wheels.append(w)

def set_speed(left, right):
    wheels[0].setVelocity(left)   # front left
    wheels[2].setVelocity(left)   # back left
    wheels[1].setVelocity(right)  # front right
    wheels[3].setVelocity(right)  # back right
    
# ------------------ DISTANCE SENSORS ------------------
ds_names = ['ds_front_left', 'ds_front_right', 'ds_back', 'ds_right', 'ds_left']
distance_sensors = {}
for name in ds_names:
    ds = robot.getDevice(name)
    ds.enable(TIME_STEP)
    distance_sensors[name] = ds

def get_ds(name):
    return distance_sensors[name].getValue()

def is_yellow(r, g, b):
    # Core yellow: high R, high G, low B
    if r > 140 and g > 140 and b < 100:
        return True
    # Bright/washed-out yellow at distance (lighting reduces saturation)
    if r > 160 and g > 160 and b < 130 and r > b + 50 and g > b + 50:
        return True
    # Darker yellow in shadows
    if r > 100 and g > 100 and b < 60 and r > b + 60 and g > b + 60:
        return True
    return False

def is_blue(r, g, b):
    # Core blue: High b, high g, low r
    if not is_white(r, g, b):
        if b > 150 and g > 150 and r < 150:
            return True
    return False

def is_magenta(r, g, b):
    if not is_white(r, g, b):
        #Core magenta: High b, high r, low g
        if b > 150 and r > 120 and g < 100:
            return True
    return False
    
def is_white(r, g, b):
    #If values are all values are 'near' eachother, it's white (or gray)
    if (abs(r - g) < 50) and (abs(g - b) < 50) and (abs(b - r) < 50):
        return True
    return False

def check_pixel_color(pixel_rgb, color):
    TOLERANCE = 25 # tune to whatever is necessary, 10 seems to work fine
    # taken directly from imaging
    ILLUMINATED_GRAY = [207, 208, 212]
    SHADOWED_GRAY = [71, 76, 96]

    ILLUMINATED_MAGENTA = [191, 68, 215]
    SHADOWED_MAGENTA = [136, 67, 163]

    ILLUMINATED_CYAN = [151, 223, 228]
    SHADOWED_CYAN = [105, 162, 172]

    ILLUMINATED_YELLOW = [236, 240, 89]
    SHADOWED_YELLOW = [105, 162, 172]

    illuminated_color = []
    shadowed_color = []

    match (color):
        case ("gray"):
            illuminated_color = ILLUMINATED_GRAY
            shadowed_color = SHADOWED_GRAY
        case ("magenta"):
            illuminated_color = ILLUMINATED_MAGENTA
            shadowed_color = SHADOWED_MAGENTA
        case ("cyan"):
            illuminated_color = ILLUMINATED_CYAN
            shadowed_color = SHADOWED_CYAN
        case ("yellow"):
            illuminated_color = ILLUMINATED_YELLOW
            shadowed_color = SHADOWED_YELLOW

    # calculate difference in each r,g,b pixel
    illuminated_difference = [abs(a - b) for a, b in zip(pixel_rgb, illuminated_color)]
    shadowed_difference = [abs(a - b) for a, b in zip(pixel_rgb, shadowed_color)]
    is_illuminated = (max(illuminated_difference) <= TOLERANCE)
    is_shadowed = (max(shadowed_difference) <= TOLERANCE)

    # if the max difference in either is under tolerance, then it is a red pixel
    return is_illuminated or is_shadowed


def get_lidar_distances():
    return list(lidar.getRangeImage())
    
def wait(val):
    for _ in range(val):
        robot.step(TIME_STEP)
        
def towards_blue_goal():
    #Setup
    leftSpeed = 0.0
    rightSpeed = 0.0
   
    distances = list(lidar.getRangeImage())
    front_dist = distances[0]
    right_dist = distances[90]
    back_dist = distances[180]
    left_dist = distances[270]
    
    image = camera.getImage()
    yellow_x_sum = 0
    yellow_count = 0
    blue_x_sum = 0
    blue_count = 0
    center_x = cam_width / 2
    for y in range(cam_height):
        for x in range(cam_width):
            r = Camera.imageGetRed(image, cam_width, x, y)
            g = Camera.imageGetGreen(image, cam_width, x, y)
            b = Camera.imageGetBlue(image, cam_width, x, y)
            
            """
            pixel_rgb = [r, g, b]
            if check_pixel_color(pixel_rgb, "yellow"):
                yellow_x_sum += x
                yellow_count += 1
            if check_pixel_color(pixel_rgb, "cyan"):
                blue_x_sum += x
                blue_count += 1
           """ 
            
            if is_yellow(r, g, b):
                yellow_x_sum += x
                yellow_count += 1
            if is_blue(r, g, b):
                blue_x_sum += x
                blue_count += 1
            
    
    if blue_count >= 1:
        #If ball in frame, go around ball
        if yellow_count >= 1:
            avg_x = yellow_x_sum / yellow_count
            if avg_x < cam_width * 0.4:
                leftSpeed  = MAX_SPEED
                rightSpeed = 0.5*MAX_SPEED
            else:
                leftSpeed  = 0.5*MAX_SPEED
                rightSpeed = MAX_SPEED
            set_speed(leftSpeed, rightSpeed)
            return
            
        # ---- Go to BLUE Wall ----
        avg_x = blue_x_sum / blue_count
        #If at blue wall, turn around
        if (front_dist <= 0.2):
            leftSpeed = 0.0
            rightSpeed = 0.0
            set_speed(-MAX_SPEED/2, -MAX_SPEED/2)
            wait(2)
            #turn 180 deg
            wheels[1].setVelocity(MAX_SPEED / 2)
            wheels[3].setVelocity(MAX_SPEED / 2)
            wheels[0].setVelocity(-1 * MAX_SPEED / 2)
            wheels[2].setVelocity(-1 * MAX_SPEED / 2)
            wait(24) 
            for wheel in wheels:
                wheel.setVelocity(0)
            return
        
        #If blue wall left, turn left
        if avg_x < cam_width * 0.4:
            leftSpeed  = 0.5 * MAX_SPEED
            rightSpeed = MAX_SPEED
        #If blue wall right, turn right
        elif avg_x > cam_width * 0.6:
            leftSpeed  = MAX_SPEED
            rightSpeed = 0.5 * MAX_SPEED
        #If blue wall straigt, go straight
        else:
            leftSpeed  = MAX_SPEED
            rightSpeed = MAX_SPEED
        set_speed(leftSpeed, rightSpeed)
                
    #Spin and look for blue wall
    else:
        if left_dist > right_dist:
            leftSpeed = (-1 * MAX_SPEED / 2)
            rightSpeed = MAX_SPEED
        else:
            leftSpeed = MAX_SPEED
            rightSpeed = (-1 * MAX_SPEED / 2)
        set_speed(leftSpeed, rightSpeed)
        
         
# ------------------MAIN----------------------------


#---GOALIE SECTION------------------------    
    #Goalie, ENDS AT 0:30 (30s)
# drive back for x timesteps
for wheel in wheels:
    wheel.setVelocity(-1 * MAX_SPEED)
wait(14)
for wheel in wheels:
    wheel.setVelocity(0)

# pause, then turn 90 degrees right
wait(1)
wheels[0].setVelocity(MAX_SPEED / 2)
wheels[2].setVelocity(MAX_SPEED / 2)
wheels[1].setVelocity(-1 * MAX_SPEED / 2)
wheels[3].setVelocity(-1 * MAX_SPEED / 2)
wait(12)
for wheel in wheels:
    wheel.setVelocity(0)

# drive forward slightly
wheels[0].setVelocity(MAX_SPEED)
wheels[1].setVelocity(MAX_SPEED)
wheels[2].setVelocity(MAX_SPEED)
wheels[3].setVelocity(MAX_SPEED)
wait(1)
for wheel in wheels:
    wheel.setVelocity(0)

#-------CHANGE FOR _ IN RANGE( --- ) FOR TIMING ---------
for _ in range(19): ##19 = 30s
    # drive backwards, then forward
    wheels[0].setVelocity(MAX_SPEED)
    wheels[1].setVelocity(MAX_SPEED)
    wheels[2].setVelocity(MAX_SPEED)
    wheels[3].setVelocity(MAX_SPEED)
    wait(10)
    # stop all motion for 1 time step
    for wheel in wheels:
        wheel.setVelocity(0)
    wait(1)
    wheels[0].setVelocity(-1 * MAX_SPEED)
    wheels[1].setVelocity(-1 * MAX_SPEED)
    wheels[2].setVelocity(-1 * MAX_SPEED)
    wheels[3].setVelocity(-1 * MAX_SPEED)
    wait(10)
    # stop all motion for 1 time step
    for wheel in wheels:
        wheel.setVelocity(0)
    wait(1)

#Go to wall
wheels[0].setVelocity(MAX_SPEED)
wheels[1].setVelocity(MAX_SPEED)
wheels[2].setVelocity(MAX_SPEED)
wheels[3].setVelocity(MAX_SPEED)
wait(10)

#Back up to middle
wheels[0].setVelocity(-1 * MAX_SPEED)
wheels[1].setVelocity(-1 * MAX_SPEED)
wheels[2].setVelocity(-1 * MAX_SPEED)
wheels[3].setVelocity(-1 * MAX_SPEED)
wait(5)

# pause, then turn 90 degrees right
wait(1)
wheels[1].setVelocity(MAX_SPEED / 2)
wheels[3].setVelocity(MAX_SPEED / 2)
wheels[0].setVelocity(-1 * MAX_SPEED / 2)
wheels[2].setVelocity(-1 * MAX_SPEED / 2)
wait(13) #13 reduces the offset caused by goalie
for wheel in wheels:
    wheel.setVelocity(0)

# drive forward slightly
wheels[0].setVelocity(MAX_SPEED)
wheels[1].setVelocity(MAX_SPEED)
wheels[2].setVelocity(MAX_SPEED)
wheels[3].setVelocity(MAX_SPEED)
wait(10)
for wheel in wheels:
    wheel.setVelocity(0)



#---ATTACK SECTION------------------------
while robot.step(TIME_STEP) != -1:
    #Variables
    leftSpeed = 0.0
    rightSpeed = 0.0
    distances = list(lidar.getRangeImage())
    front_dist = distances[0]
    right_dist = distances[90]
    back_dist = distances[180]
    left_dist = distances[270]
    # =================COLOR DETECTION =================
    image = camera.getImage()
    yellow_x_sum = 0
    yellow_count = 0
    blue_x_sum = 0
    blue_count = 0
    r_center = Camera.imageGetRed(image, cam_width, int(cam_width/2), int(cam_height/2))
    g_center = Camera.imageGetGreen(image, cam_width, int(cam_width/2), int(cam_height/2))
    b_center = Camera.imageGetBlue(image, cam_width, int(cam_width/2), int(cam_height/2))
    
    #Camera Setup
    for y in range(cam_height):
        for x in range(cam_width):
            r = Camera.imageGetRed(image, cam_width, x, y)
            g = Camera.imageGetGreen(image, cam_width, x, y)
            b = Camera.imageGetBlue(image, cam_width, x, y)
            
            """
            pixel_rgb = [r, g, b]
            if check_pixel_color(pixel_rgb, "yellow"):
                yellow_x_sum += x
                yellow_count += 1
            if check_pixel_color(pixel_rgb, "cyan"):
                blue_x_sum += x
                blue_count += 1
            """
            
            if is_yellow(r, g, b):
                yellow_x_sum += x
                yellow_count += 1
            if is_blue(r, g, b):
                blue_x_sum += x
                blue_count += 1
            
            
#--------------------------------------------------------------------
    #1: If you are at a wall, back up and turn
    #2: If ball and blue in same frame, go towards own goal
    #3. If ball in frame, go towards ball
    #4. If no ball found, go to own goal
#--------------------------------------------------------------------

    #If you are at a wall, check sides and go towards side with most space
    if is_white(r_center, g_center, b_center) and (front_dist <= 0.2):
        leftSpeed = -MAX_SPEED
        rightSpeed = -MAX_SPEED
        set_speed(leftSpeed, rightSpeed)
        wait(3) #Back up for 3 ticks
        distances = list(lidar.getRangeImage())
        front_dist = distances[0]
        right_dist = distances[90]
        back_dist = distances[180]
        left_dist = distances[270]
        if left_dist > right_dist:
            #Turn left
            leftSpeed  = 0.5 * MAX_SPEED
            rightSpeed = MAX_SPEED
        else:
            #Turn right
            leftSpeed  = MAX_SPEED
            rightSpeed = 0.5 * MAX_SPEED
        set_speed(leftSpeed, rightSpeed)
        wait(2) #Turn for 2 ticks
        

    elif (yellow_count >= 900) and (blue_count >= 100):
        towards_blue_goal()
    
    
    elif yellow_count > 1:
    # ---- CHARGE Ball ----
        avg_x = yellow_x_sum / yellow_count
        if avg_x < cam_width * 0.4:
            leftSpeed  = 0.5 * MAX_SPEED
            rightSpeed = MAX_SPEED
        elif avg_x > cam_width * 0.6:
            leftSpeed  = MAX_SPEED
            rightSpeed = 0.5 * MAX_SPEED
        else:
            leftSpeed  = MAX_SPEED
            rightSpeed = MAX_SPEED
        set_speed(leftSpeed, rightSpeed)
        wait(1)
        
    #If ball not found look for own goal 
    else:
        towards_blue_goal()
        
    