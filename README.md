
# Inverted Two-Wheeled Robot Simulation

A Python simulation of a two-wheeled inverted pendulum robot. The equations of motion (EOM) were derived by hand and are integrated with 4th-order Runge-Kutta. There is no controller yet, so the robot falls over immediately.

Run `run_simulation.py` to plot the pitch angle over time.

<img width="1920" height="1080" alt="image" src="https://github.com/user-attachments/assets/0c47e2f9-6940-49af-8db9-8b751e3393cc" />
(image courtesy of https://thedesertsafari.com/)

## Deriving the EOM

Choosing reference frames was the hardest part. I first tried separate body frames for the wheels and the main body, but forces shared between the two had to be expressed in different frames, which made the derivation unwieldy.

I switched to a single frame shared by the wheels and body: x forward, y left, z fixed to inertial "up". The frame rotates about z as the robot turns. This simplifies the system-level EOM, but the body's inertia tensor now varies with state, which must be accounted for when summing moments.

## Architecture

- `Simulation`: tracks time and runs every registered sim function at each timestep.
- `SimFunction`: base class for anything the simulation runs. It handles logging and requires a parent `Simulation`.
- `RobotPhysics`: a `SimFunction` subclass that implements the physics model.

New components, such as sensors or a controller, can be added as `SimFunction` subclasses and logged for analysis.

## Planned Improvements

- Add a controller
- Add energy loss (e.g., friction)
- Parallelize the Runge-Kutta solver
- Remove the state-ordering dependency: one state equation depends on another state derivative, so the equations must be solved in a fixed order, which blocks parallelization

