## Overview
A sim I wrote modeling an inverted, 2-wheeled robot. The equations of motion were derived by hand and the sim was implemented in python. Currently has no controller so the robot immediately falls over. Equations of motion are solved using fourth order runge kutta. Run "run_simulation.py" to get a plot of the system. 
<img width="1920" height="1080" alt="image" src="https://github.com/user-attachments/assets/0c47e2f9-6940-49af-8db9-8b751e3393cc" />
(image courtesy of https://thedesertsafari.com/)

## Deriving the EOM
This was the most time consuming step. A significant challenge in was deciding how to define the reference frames.

I initially thought it would be easiest to have two body frames, one for the wheel and one for the main body, since the main body would have a changing "pitch". This proved to be a challenging setup as the shared forces between the wheel and mainbody were now in two different frames.

I ultimately decided to use the same shared body reference frame between the wheels and the main body as it made relating the two systems easier. The chosen reference frame was x forward, y to the left, and z fixed to inertial "up". The frame would rotate about z as the robot turns.

While this made solving the system-wide EOM easier, it now meant that the main body inertial tensor was now changing with state. This is something that must be accounted for when summing the moments.
## Architecture 
The simulation class is meant to handle the overall sim parameters and keep track of the sim_functions that need to be run. When sim.run() is called, it will check for sim_functions under its stack and run them at each timestep.

Sim_function class is a generic class that defines standard functions to be used with a sim object. All sim_function inheritors should be able to log values if needed and be called by the parent Sim object. The sim_function expects a parent sim object on initialization

The RobotPhysics class is a sim_function subclass that specifically runs the physics model. 

This setup allows future sim components such as a sensor model or controller to be easily added to the system and logged for analysis. 
## Things to Improve
- apply a controller
- add energy loss to system
- parallelize the runge kutta solver
- currently one of the state equations is dependent on another state derivative. This requires solving the states in a specific order and hinders parallelizing the runge kutta solver.
