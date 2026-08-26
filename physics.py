from sim_function import SimFunction
import numpy as np


class RobotPhysics(SimFunction):
    def __init__(self,simulation):
        super().__init__(simulation)

        # Sim specific parameters
        self.sim = simulation
        self.timestep = simulation.get_timestep()

        # list of state derivatives
        # [theta_dd xc_dd phi_dd]
        self.x_dot = [] 
        # [theta_d xc_d phi_d theta xc phi]
        self.x = np.empty([]) # states
        self.mass_b = 1 #kg
        self.w_body = 0.25 # meters
        self.h_body = 0.5 #meters
        
        # inertia tensor of a thin body with height and width
        self.body_inertia = np.zeros([3,3])
        self.body_inertia[0,0] = self.mass_b*(4*self.h_body**2 + self.w_body**2)/12
        self.body_inertia[1,1] = self.mass_b*(self.h_body**2)/3
        self.body_inertia[2,2] = self.mass_b*(self.w_body**2)/12

        self.mass_w = 0.1 #kg
        self.rw = 0.05 #meters
        self.iw = (self.mass_w*self.rw**2)/2
        self.iwz = (self.mass_w*self.rw**2)/4

        # initial condition of the robot
        self.ic = np.array([0,0,0,0.01,0,0])

        # parameter to track previous states
        self.prev_x = np.empty([1,6])
        self.prev_xd = np.empty([1,3])

    def init_logging(self):
        # set signal logging to be the right size. I dont feel like naming the signals right now
        super().set_signals(["theta_dd","xc_dd","phi_dd","theta_d","xc_d","phi_d","theta","xc","phi"])
        super().init_logging()


    def eom(self,states,inputs):
        """ Run the equations of motion for the robot"""
        # Parse state variables
        theta_d = states[0]
        xc_d = states[1]
        phi_d = states[2]
        theta = states[3]
        xc = states[4]
        phi = states[5]
        t_r = 0 #torque of the motor, positive is positive wheel spin
        t_l = 0 #torque of the motor, positive is positive wheel spin

        # Physical Properties of Bot
        hb = self.h_body #height of body
        wb = self.w_body #width of body
        mass_b = self.mass_b
        mass_w = self.mass_w
        ix = self.body_inertia[0,0]
        iy = self.body_inertia[1,1]
        iz = self.body_inertia[2,2]
        iwz = self.iwz
        iw = self.iw
        rw = self.rw
        g = 9.8 #m/s^2

        # Equations of motion
        phidterm = 2*np.sin(theta)*np.cos(theta)*ix*theta_d + iz*2*np.cos(theta)*(-np.sin(theta))*theta_d
        theta_dd = (-t_r -t_l + mass_b*g*hb*np.sin(theta)/2 - (phi_d**2)*phidterm)/iy

        acxterm = (2*(mass_w+iw/rw**2)/mass_b) + 1
        xc_dd = (t_r/(mass_b*rw)+t_l/(mass_b*rw) + (hb/2)*np.cos(theta)*theta_dd - (hb/2)*(theta_d**2)*np.sin(theta) - (hb/2)*(phi_d**2)*np.sin(theta))/acxterm
        
        phi_term = ix*np.sin(theta)**2 + iz*np.cos(theta)**2 + 2*iwz + (wb**2)*(1+(iw/rw))/2 # intermediate step for calculating phi
        phi_dd = ((2*np.sin(theta)*np.cos(theta)*ix*theta_d + iz*2*np.cos(theta)*(-np.sin(theta))*theta_d)*phi_d + (-wb/2)*t_l + (wb/2)*t_r)/(phi_term)

        x_dot = [theta_dd, xc_dd, phi_dd]
        x_dot = np.array(x_dot) # convert to numpy array
        return x_dot

    def runge_kutta(self,states,inputs):
        """ apply 4th order runge kutta on a second order system"""
        halftime = self.timestep/2

        k1d = self.eom(states,inputs) # accelerations at time 0
        k1 = np.array(states[0:3]) #velocities at time 0

        
        # get intermediate state values
        k2input = states[3:]+k1*(halftime) # positions at half step
        k2dinput = states[0:3]+k1d*(halftime) # velocities at half step
        
        #second iteration
        k2d = self.eom(np.concatenate([k2dinput,k2input]),inputs) # accelerations at half step
        k2 = k2dinput # velocities at half step

        k3input = states[3:]+k2*halftime # intermediate step for calculating x
        k3dinput = states[0:3]+k2d*(halftime) #intermediate step for calculating x_dot

        # 3rd iteration
        k3d = self.eom(np.concatenate([k3dinput,k3input]),inputs)
        k3 = k3dinput

        k4input = states[3:]+k3*self.timestep # intermediate step for calculating x
        k4dinput = states[0:3]+k3d*self.timestep #intermediate step for calculating x_dot

        k4d = self.eom(np.concatenate([k4dinput,k4input]),inputs)
        k4 = k4dinput

        x_dots = states[0:3] + self.timestep*(k1d + 2*k2d + 2*k3d + k4d)/6 # velocities at next time step
        x = states[3:] + self.timestep*(k1+ 2*k2 + 2*k3 + k4)/6 #position at next time step

        # return the state variables for the next time step
        return np.concatenate([x_dots,x])
        

    def get_ic(self):
        return self.ic
    
    def set_prev_state(self,x,x_dot):
        self.prev_x = x
        self.prev_xd = x_dot
        
    def get_prev_state(self):
        return self.prev_x

    def get_input(self):
        inputs = np.zeros([1,2])
        return inputs

    def run(self):
        # utilize initial conditions if at the first time step
        if self.sim.get_time()==0:
            x = self.ic            

        else:
            x = self.runge_kutta(self.get_prev_state(),self.get_input())

        xdot = self.eom(x,np.array([0,0]))

        self.set_prev_state(x,xdot)
        data = np.concatenate((xdot,x))
        super().log_store(data)
