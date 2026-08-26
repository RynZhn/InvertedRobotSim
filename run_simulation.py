import sim_function
from simulation import Simulation
from physics import RobotPhysics
import matplotlib.pyplot as plt


sim = Simulation()
robot = RobotPhysics(sim)
robot.log()

sim.run()

robot_data = robot.get_log()
time = sim.get_time_vector()

plt.plot(time,robot_data[:,6])
plt.show()