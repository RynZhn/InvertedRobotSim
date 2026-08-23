import numpy as np

class Simulation:
    """ Simulation class that handles tracking time and calling modules within the simuation."""
    def __init__(self):
        
        # Variable to track list of objects to run
        self.sim_stack = []
        # Default sim frequency is 200hz
        self.ts = 1/200 #seconds
        self.start_time = 0 #seconds
        self.end_time = 100 
        self.time_vec = np.arange(self.start_time,self.end_time,self.ts)
        self.curr_time = 0 #sec

        self.log_data = np.empty([1])
        self.log_names = ['Time'] #list to hold names of data sets

    def add_obj(self,sim_func):
        """ Add objects to the simulation stack"""
        self.sim_stack.append(sim_func)

    def get_time_vec_length(self):
        """ make time vector accessible so that logging sim functions can preallocate"""
        return len(self.time_vec)

    # def init_logging(self):
    #     for sim_func in self.sim_stack:
    #         if sim_func.do_log:
    #             self.log_names.append(sim_func.get_name())
        
    #     # resize the data array to account for the simfunctions and the time vector
    #     np.resize(self.log_data,[length(self._time_vec),length(self.log_names)+1])
    #     self.log_data[:,0] = self._time_vec #first column is time

    def get_timestep(self):
        return self.ts
    
    def get_time(self):
        return self.curr_time
    
    def set_time(self,time):
        self.curr_time = time
    
    def get_time_vector(self):
        return self.time_vec

    def run(self):
        """ Run the simulation """

        # Initiallize logging
        for sim_func in self.sim_stack:
            sim_func.init_logging()

        # run for each time step
        for time in self.time_vec:
            self.set_time(time)
            # go through each object in the stack and run its function
            for sim_func in self.sim_stack:
                sim_func.run()
            
        