import sim_function
import numpy as np


class RobotPhysics(SimFunction):
    def __init__(self):
        SimFunction.__init__(self)

        # list of state derivatives
        # [theta_dd xc_dd phi_dd]
        self.x_dot = [] 
        # [theta theta_d xc xc_d phi phi_dd]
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


    def eom(self):
        """ Run the equations of motion for the robot"""
        # Parse state variables
        theta = self.states[0]
        theta_d = self.states[1]
        xc = self.states[2]
        xc_d = self.states[3]
        phi = self.states[4]
        phi_d = self.states[5]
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

        return x_dot

    def run(self):
        return