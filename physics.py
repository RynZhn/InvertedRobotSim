import sim_function
import numpy as np


class RobotPhysics(SimFunction):
    def __init__(self,simulation):
        SimFunction.__init__(self,simulation)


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
        self.body_inertia[1,1] = self.mass*(4*self.h_body**2 + self.w_body**2)/12
        self.body_inertia[2,2] = self.mass*(self.h_body**2)/3
        self.body_inertia[3,3] = self.mass*(self.w_body**2)/12

        self.mass_w = 0.1 #kg
        self.rw = 0.05 #meters
        self.iw = (self.mass_w*self.rw**2)/2
        self.iwz = (self.mass_w*self.rw**2)/4

        self.timestep = simulation.get_timestep()


    def eom(self,states,inputs):
        """ Run the equations of motion for the robot"""
        # Parse state variables
        theta_d = states[0]
        xc_d = states[1]
        phi_d = states[2]
        theta = states[3]
        xc = states[4]
        phi = states[5]
        t_r = 1 #torque of the motor, positive is positive wheel spin
        t_l = 1 #torque of the motor, positive is positive wheel spin

        # Physical Properties of Bot
        hb = self.hb #height of body
        wb = self.wb #width of body
        mass_b = self.mass_b
        mass_w = self.mass_w
        ix = self.body_inertia([1,1])
        iy = self.body_inertia([2,2])
        iz = self.body_inertia([3,3])
        iwz = self.iwz
        iw = self.iw
        rw = self.rw
        g = 9.8 #m/s^2

        # Equations of motion
        theta_dd = (-t_r -t_l + mass_b*g*np.sin(theta) - (phi_d**2)*iz*np.sin(theta))/iy
        xc_dd = t_r+t_l + (hb/2)*np.cos(theta)*theta_dd - (hb/2)*(theta_d**2)*np.sin(theta) - (hb/2)*(phi_d**2)*np.sin(theta)
        phi_dd = (np.sin(theta)*iz*phi_d + (-wb/2)*t_l + (wb/2)*t_r)/((iz+2*iwz + ((wb**2)/2)*(mass_w+(iw/rw))))

        x_dot = [theta_dd, xc_dd, phi_dd]
        x_dot = np.array(x_dot) # convert to numpy array
        return x_dot

    def runge_kutta(states,inputs):
        """ apply 4th order runge kutta on a second order system"""
        halftime = self.timestep/2

        k1d = self.eom(states,inputs)
        k1 = np.array(states[0:3])

        
        # get intermediate state values
        k2input = states[3:5]+k1*(halftime) # x at half step
        k2dinput = states[0:3]+k1d*(halftime) # xdot at half step
        
        #second iteration
        k2d = self.eom(np.concatenate([k2dinput,k2input]),inputs)
        k2 = k2dinput

        k3input = states[3:5]+k2*halftime # intermediate step for calculating x
        k3dinput = states[0:3]+k2d*(halftime) #intermediate step for calculating x_dot

        # 3rd iteration
        k3d = self.eom(np.concatenate([k3dinput,k3input]),inputs)
        k3 = k3dinput

        k4input = states[3:5]+k3*self.timestep # intermediate step for calculating x
        k4dinput = states[0:3]+k3d*self.timestep #intermediate step for calculating x_dot

        k4d = self.eom(np.concatenate([k4dinput,k4input]),inputs)
        k4 = k4dinput

        x_dots = self.timestep*(k1d + 2*k2d + 2*k3d + k4d)/6
        x = self.timestep*(k1+ 2*k2 + 2*k3 + k4)/6

        # return the state variables for the next time step
        return np.concatenate(x_dots,x)
        

    def run(self):
        xdot = self.eom(self.state)

        return