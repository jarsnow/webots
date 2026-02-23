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
        middlePixels.append(Camera.imageGetGreen(cameraData, camera.getWidth(), i, 19))
    
    lastPixelVal = 0
    pixelNum = 0
    for pixelVal in middlePixels:
        if (lastPixelVal != 0):
            if (lastPixelVal in redVals and pixelVal in greenVals):
                print(f"saw an intersection at: [{pixelNum - 1},{pixelNum}]")
            elif (pixelVal in redVals and lastPixelVal in greenVals):
                print(f"saw an intersection at: [{pixelNum},{pixelNum + 1}]")
        lastPixelVal = pixelVal
        pixelNum = pixelNum + 1
    
    
    middleRow = set(middlePixels)  
      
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
    
    elif (greenTop in greenVals):
        left_motor.setVelocity(maxSpeed)
        right_motor.setVelocity(maxSpeed)
        wait = 20;
        
    elif (set(middlePixels[25:27]).intersection(greenVals)):
        left_motor.setVelocity(maxSpeed)
        right_motor.setVelocity(maxSpeed)
    
    #elif (green1 in greenVals or green2 in greenVals or green3 in rightWallVals):
    elif (set(middlePixels[0:24]).intersection(greenVals + rightWallVals)):
        left_motor.setVelocity(-maxSpeed/2)
        right_motor.setVelocity(maxSpeed/2)
        turn = 'l'
    
    #elif (green4 in greenVals or green5 in greenVals or green3 in leftWallVals):
    elif (set(middlePixels[28:52]).intersection(greenVals + leftWallVals)):
        left_motor.setVelocity(maxSpeed/2)
        right_motor.setVelocity(-maxSpeed/2)
        turn = 'r'
       
    #elif (green3 in leftWallVals):
    #    lastWall = 0;
    #    left_motor.setVelocity(maxSpeed)
    #    right_motor.setVelocity(-maxSpeed)
    #elif (green3 >= 70 and green3 <= 90):
    #    lastWall = 1;
    #    left_motor.setVelocity(-maxSpeed)
    #    right_motor.setVelocity(maxSpeed)
    
    else:
        if (turn == 'r'):
            left_motor.setVelocity(maxSpeed/1.5)
            right_motor.setVelocity(-maxSpeed/1.5)
        elif (turn == 'l'):
            left_motor.setVelocity(-maxSpeed/1.5)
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