from calendar import c
from controller import Robot, Camera, Lidar, Supervisor
import numpy as np
import gymnasium as gym

from gymnasium.utils.env_checker import check_env

from enum import Enum

TIME_STEP = 64
MAX_SPEED = 10

CAMERA_WIDTH = 64
CAMERA_HEIGHT = 64
LIDAR_LENGTH = 360
WHEEL_SPEED_MAX = 10

SUPERVISOR_NAME = "SUPERVISOR"
BALL_NAME = "BALL"


class Location(Enum):
    OWN_GOAL = -1
    FIELD = 0
    ENEMY_GOAL = 1


class SoccerEnv(gym.Env):
    def __init__(self):
        # webots things
        self.supervisor = Supervisor()
        self.wheels = []
        self.change_wheel_speeds(None, initialize=True)

        self.initial_robot_translation = None
        self.initial_robot_rotation = None
        self.initial_ball_translation = None
        self.initial_ball_rotation = None

        self.ball = None
        self.node = None

        self.lidar = None
        self.camera = None

        self.setup_robot()
        
        # gym things
        self.observation_space = gym.spaces.Dict({
            "camera" : gym.spaces.Box(
                shape=(CAMERA_HEIGHT, CAMERA_WIDTH, 3),
                low=0,
                high=255,
                dtype=np.uint8
            ),
            "lidar" : gym.spaces.Box(
                shape=(LIDAR_LENGTH,),
                low=0,
                high=10,
                dtype=np.float16
            )
        })
        
        # only action space is the wheels
        # maybe try 1 action for forward/backwards speed, and 1 action for turning ratio?
        self.action_space = gym.spaces.Box(
            shape=(4,), # 4 because 4 wheels
            low=0,
            high=10,
            dtype=np.float64
        )

        self.current_step_count = 0


    def setup_robot(self):
        # ------------------ CAMERA ------------------
        self.camera = self.supervisor.getDevice('camera')
        self.camera.enable(TIME_STEP)

        # ------------------ LIDAR ------------------
        self.lidar = self.supervisor.getDevice('LDS-01')
        self.lidar.enable(TIME_STEP)

        #lidar_resolution = lidar.getHorizontalResolution()
        #lidar_fov = lidar.getFov()
        # ------------------ WHEELS ------------------
        self.wheels = []
        wheel_names = [
            'front_left_wheel',
            'front_right_wheel',
            'back_left_wheel',
            'back_right_wheel'
        ]
        for name in wheel_names:
            w = self.supervisor.getDevice(name)
            w.setPosition(float('inf'))
            w.setVelocity(0.0)
            self.wheels.append(w)

        # wait one timestep for things to be initialized
        self.supervisor.step(TIME_STEP)
        
        # getFromDef is only to be called once, so put in setup function
        self.ball = self.supervisor.getFromDef(BALL_NAME)
        self.node = self.supervisor.getSelf()

        if (self.ball is None):
            print("failed to find ball")

        # record initial translation and rotation of the robot and ball
        
        self.initial_robot_translation = self.node.getField("translation").getSFVec3f()
        self.initial_robot_rotation = self.node.getField("rotation").getSFRotation()

        self.initial_ball_translation = self.ball.getField("translation").getSFVec3f()
        self.initial_ball_rotation = self.ball.getField("rotation").getSFRotation()


    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self.reset_physics()

        observation = self.get_observation()
        info = self.get_info()

        return observation, info


    def get_ball_position(self):
        return self.ball.getPosition()
    
    
    def get_observation(self):

        # get camera values
        image = self.camera.getImage()
        # get all rgb values from each pixel of the camera
        image_shape = (CAMERA_HEIGHT, CAMERA_WIDTH, 3)
        image_values = np.zeros(image_shape)
        
        for r in range(CAMERA_HEIGHT):
            for c in range(CAMERA_WIDTH):
                # getting pixel values work with x,y so pass in c, r
                rgb_vals = [self.camera.imageGetRed(image, CAMERA_WIDTH, c, r),
                        self.camera.imageGetGreen(image, CAMERA_WIDTH, c, r),
                        self.camera.imageGetBlue(image, CAMERA_WIDTH, c, r)]
                
                image_values[r][c] = rgb_vals
        
        # get lidar values
        lidar_values = np.array(self.lidar.getRangeImage(), dtype=np.float16)

        image_values = np.array(image_values, dtype=np.uint8)
        
        return {"camera" : image_values, "lidar" : lidar_values}

    
    def get_info(self):
        # fill in later if needed
        return {}

    
    def get_reward(self):
        # basic reward function, -1 for each step, unless the ball is in the goal, then +1000
        ball_location = self.where_is_ball()

        if (ball_location == Location.ENEMY_GOAL):
            return 1000

        if (ball_location == Location.OWN_GOAL):
            return -1000

        return -1


    def where_is_ball(self):
        ENEMY_GOAL_LINE = 1
        OWN_GOAL_LINE = -1

        # basic reward function, -1 for each step, unless the ball is in the goal, then +1000
        ball_pos = self.get_ball_position()

        if (ball_pos[0] >= ENEMY_GOAL_LINE):
            return Location.ENEMY_GOAL

        if (ball_pos[0] <= OWN_GOAL_LINE):
            return Location.OWN_GOAL
        
        return Location.FIELD


    def change_wheel_speeds(self, speed_array, initialize=False):
        for i, wheel in enumerate(self.wheels):
            if (initialize):
                wheel.setPosition(float('inf'))
                wheel.setVelocity(0.0)
                continue
            wheel.setVelocity(speed_array[i])


    def reset_physics(self):
        self.change_wheel_speeds([0, 0, 0, 0])

        self.node = self.supervisor.getSelf()
        self.ball = self.supervisor.getFromDef(BALL_NAME)

        # resets inertia and movement of the robot and ball
        self.node.resetPhysics()
        self.ball.resetPhysics()

        # move to original position
        self.node.getField("translation").setSFVec3f(self.initial_robot_translation)
        self.node.getField("rotation").setSFRotation(self.initial_robot_rotation)

        self.ball.getField("translation").setSFVec3f(self.initial_ball_translation)
        self.ball.getField("rotation").setSFRotation(self.initial_ball_rotation)


    def step(self, action):
        # for now, take a random action sampled from action space
        sample = self.action_space.sample()

        self.current_step_count += 1

        # change wheel speeds based on sampled action
        self.change_wheel_speeds(sample)

        observation = self.get_observation()

        reward = self.get_reward()

        terminated = (self.where_is_ball() == Location.ENEMY_GOAL or self.where_is_ball() == Location.OWN_GOAL)

        # max episode length == 10000
        truncated = (self.current_step_count > 10000)

        info = self.get_info()

        return observation, reward, terminated, truncated, info


    def test(self):
        print(self.get_observation())


def main():
    new_env = SoccerEnv()
    check_env(new_env)
    #new_env.test()

main()
