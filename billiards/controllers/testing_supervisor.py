from controller import Supervisor
from enum import Enum, IntEnum
import numpy as np

TIME_STEP = 64

class Color(Enum):
    PURPLE = 0
    YELLOW = 1
    CYAN = 2
    MAGENTA = 3
    RED = 4
    GREEN = 5
    BLUE = 6

class Tester:
    def __init__(self):
        self.supervisor = Supervisor()
        self.yellow_ball = self.supervisor.getFromDef("YELLOW_BALL")
        self.cyan_ball = self.supervisor.getFromDef("CYAN_BALL")
        self.magenta_ball = self.supervisor.getFromDef("MAGENTA_BALL")
        self.purple_ball = self.supervisor.getFromDef("PURPLE_BALL")

        self.agent = self.supervisor.getFromDef("AGENT")

        self.failing_info = []

        self.place_balls()
    

    # observations:
    # if the z value of the balls is lower than 0.3, then it's either outside or in the pocket
    # for purposes now, treat balls outside as also in pocket
    def is_ball_in_pocket(self, ball, pocket_color):
        translation = ball.getField("translation").getSFVec3f()
        x = translation[0]
        y = translation[1]
        z = translation[2]

        #print(translation)

        z_check = (z > 0.2 and z < 0.3)
        
        if (not z_check):
            return False

        # check x,y to see that ball is around where the pocket is
        if (pocket_color == Color.RED):
            return ((y < -2.3) and (x < -6))

        if (pocket_color == Color.GREEN):
            return ((y > 5.3) and (x < -6))

        if (pocket_color == Color.BLUE):
            return ((y > 5.3) and (x > 1.9))
        

    # make sure that all balls are in correct pockets, and purple ball is in none
    def is_finished(self):

        purple_good = not (self.is_ball_in_pocket(self.purple_ball, Color.RED) or
                           self.is_ball_in_pocket(self.purple_ball, Color.GREEN) or
                           self.is_ball_in_pocket(self.purple_ball, Color.BLUE))

        magenta_good = self.is_ball_in_pocket(self.magenta_ball, Color.RED)

        cyan_good = self.is_ball_in_pocket(self.cyan_ball, Color.BLUE)

        yellow_good = self.is_ball_in_pocket(self.yellow_ball, Color.GREEN)

        return purple_good and magenta_good and cyan_good and yellow_good
    

    # get new positions for each ball, reset physics
    def reset_env(self):
        # reset the simulation, then restart all controllers
        self.supervisor.simulationReset()
        self.agent.restartController()

        supervisor_robot = self.supervisor.getFromDef("SUPERVISOR")
        supervisor_robot.restartController()


    def place_balls(self):

        # avoid all other objects by this radius
        # also be this distance away from each wall
        large_avoid_radius = 1.75
        small_avoid_radius = 1.25

        # (x,y)
        points_to_avoid = [((2.0, -2.5), large_avoid_radius), # starting area
                           ((-7, -3.5), large_avoid_radius), # red corner
                           ((-7, 6.5), large_avoid_radius), # green corner
                           ((3, 6.5), large_avoid_radius)] # blue corner

        rng = np.random.default_rng()
        balls = [self.cyan_ball, self.magenta_ball, self.yellow_ball, self.purple_ball]

        # info for tracking balls when it fails
        ball_colors = [Color.CYAN, Color.MAGENTA, Color.YELLOW, Color.PURPLE]

        for ball, ball_color in zip(balls, ball_colors):

            cont = True
            while cont:
                # randomly generate a point within the walls + avoid_radius
                x_bound = (-7 + small_avoid_radius, 3 - small_avoid_radius)
                y_bound = (-3.5 + small_avoid_radius, 6.5 - small_avoid_radius)

                sample_x = rng.uniform(x_bound[0], x_bound[1])
                sample_y = rng.uniform(y_bound[0], y_bound[1])

                # check each point, that it is at least avoid_radius away from each
                for i in range(len(points_to_avoid)):
                    point = points_to_avoid[i][0]
                    avoid_radius = points_to_avoid[i][1]

                    to_avoid = np.array(list(point))
                    random_point = np.array([sample_x, sample_y])

                    # generate another point
                    if (np.linalg.norm(to_avoid - random_point) < avoid_radius):
                        break

                else:
                    # random point is good
                    cont = False
                    points_to_avoid.append(((sample_x, sample_y), small_avoid_radius))

                    # add point to info
                    self.failing_info.append((ball_color, (sample_x, sample_y)))

                    # move ball to point
                    ball.getField("rotation").setSFRotation([-1, 0, 0, 0]) # reset rotation, yes it is -1, 0, 0, 0
                    z_value = 0.4749 # taken from webots
                    ball.getField("translation").setSFVec3f([sample_x, sample_y, z_value])
                    ball.resetPhysics()


    # used to test one iteration of a full competition-like run through
    def test(self):
        # if it is not solved in 250 steps, then we have failed
        TIMEOUT_VAL = 250
        WAIT_VAL = 10

        completed_at = 0
        time_steps = 0
        # check that balls are in correct positions for at least WAIT_VAL timesteps
        done_steps = 0
        
        while (done_steps <= 10):
            if self.is_finished():
                done_steps += 1

                # first timestep of balls being in the right spot, send a message
                if (done_steps == 1):
                    
                    print(f"All balls are okay... waiting {WAIT_VAL} more timesteps...")
                    completed_at = time_steps

            time_steps += 1
            self.supervisor.step(TIME_STEP)

            # end if over 500 timesteps have passed
            if (time_steps > TIMEOUT_VAL):
                print(f"{TIMEOUT_VAL} timesteps passed, task not completed...")
                print("failing info here:")

                for color, pos in self.failing_info:
                    # print color
                    print(f"{color} is started at {pos}")

                self.reset_env()

        self.reset_env()
        print(f"All tests passed! Completed at time_step = {completed_at}")


def main():
    tester = Tester()
    tester.test()

main()
