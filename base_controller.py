"""
Basic e-puck controller:
- Drives forward continuously
- Enables camera
- Enables distance sensors
"""

from controller import Robot
from controller import Camera

# -----------------------------
# Robot & Time Step
# -----------------------------
robot = Robot()

# Get the basic time step of the current world
timestep = int(robot.getBasicTimeStep())

# -----------------------------
# Motors (Differential Drive)
# -----------------------------
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')

# Set motors to velocity control mode
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

# Set a constant forward speed
maxSpeed = 6.28 # Max = 6.28
left_motor.setVelocity(maxSpeed)
right_motor.setVelocity(maxSpeed)

# -----------------------------
# Camera
# -----------------------------
camera = robot.getDevice('camera')
camera.enable(timestep)
camera.setFov(1.5)

lastWall = 0 #0 for left 1 for right
wait = 0
turn = 'r'

greenVals = [212, 213, 91]
leftWallVals = [207,208,209]
rightWallVals = [78]
redVals = [18,19,20]

middlePixels = []

# -----------------------------
# Distance Sensors
# -----------------------------
# e-puck has 8 distance sensors: ps0 → ps7
distance_sensors = []

for i in range(8):
    sensor = robot.getDevice(f'ps{i}')
    sensor.enable(timestep)
    distance_sensors.append(sensor)

# -----------------------------
# Main Control Loop
# -----------------------------
while robot.step(timestep) != -1:
    cameraData = camera.getImage()
    middlePixels = []
    
    for i in range(52):
        middlePixels.append(Camera.imageGetGreen(cameraData, camera.getWidth(), i, 19)) #set middle pixels
    
    lastPixelVal = 0
    pixelNum = 0
    for pixelVal in middlePixels:
        if (lastPixelVal != 0):
            if (lastPixelVal in redVals and pixelVal in greenVals): #determines the intersection
                print(f"saw an intersection at: [{pixelNum - 1},{pixelNum}]")
            elif (pixelVal in redVals and lastPixelVal in greenVals):
                print(f"saw an intersection at: [{pixelNum},{pixelNum + 1}]")
        lastPixelVal = pixelVal
        pixelNum = pixelNum + 1
    
    
    middleRow = set(middlePixels)  #create a middle row on the camera to reference
      
    green1 = Camera.imageGetGreen(cameraData, camera.getWidth(), 10, 19)
    green2 = Camera.imageGetGreen(cameraData, camera.getWidth(), 18, 19)
    green3 = Camera.imageGetGreen(cameraData, camera.getWidth(), 26, 19)
    green4 = Camera.imageGetGreen(cameraData, camera.getWidth(), 34, 19)
    green5 = Camera.imageGetGreen(cameraData, camera.getWidth(), 42, 19)
    greenTop = Camera.imageGetGreen(cameraData, camera.getWidth(), 26, 8)
    
    print(green3)
    
    if (wait != 0):
        wait = wait - 1
        print("WAITING")
    
    elif (greenTop in greenVals): #the special point where the whole camera is green (i.e. when the puck is inside of the wall)
        left_motor.setVelocity(maxSpeed) 
        right_motor.setVelocity(maxSpeed)
        wait = 20;
        
    elif (set(middlePixels[25:27]).intersection(greenVals)): #see the intersection of green vals and approach that point at full speed 
        left_motor.setVelocity(maxSpeed) #max speed approach wall
        right_motor.setVelocity(maxSpeed)
    
    elif (set(middlePixels[0:24]).intersection(greenVals + rightWallVals)): #reading for when we see that right wall to make the left turn adjustment if necessary
        left_motor.setVelocity(-maxSpeed/2) #divide by 2 because within a step the puck can misread the intersection
        right_motor.setVelocity(maxSpeed/2)
        turn = 'l'
    
    elif (set(middlePixels[28:52]).intersection(greenVals + leftWallVals)): #inversely reading for when we see that left wall to make a right turn if necessary
        left_motor.setVelocity(maxSpeed/2)
        right_motor.setVelocity(-maxSpeed/2)
        turn = 'r'
    
    else:
        if (turn == 'r'): #if the turn is right
            left_motor.setVelocity(maxSpeed/1.5)
            right_motor.setVelocity(-maxSpeed/1.5)
        elif (turn == 'l'): #if the turn is left
            left_motor.setVelocity(-maxSpeed/1.5) #right motor on going forward left motor going backwards creates left turn
            right_motor.setVelocity(maxSpeed/1.5)
        else:
            left_motor.setVelocity(1)
            right_motor.setVelocity(1)
        
              
       
        
    # Read distance sensor values
    ps_values = [sensor.getValue() for sensor in distance_sensors]

    # Example debug output (optional)
    # print(ps_values)

    # Motors already set → robot keeps moving forward
    pass