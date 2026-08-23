import sim_function
from simulation import Simulation
from physics import RobotPhysics
import matplotlib as plt


sim = Simulation()
robot = RobotPhysics(sim)
robot.log()

sim.run()

robot_data = robot.get_log()
time = sim.get_time_vector()

