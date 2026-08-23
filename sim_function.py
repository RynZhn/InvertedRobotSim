import numpy as np

class SimFunction:
    """ sim function template. Should reference a parent Simulation object"""
    
    def __init__(self,simulation):
        simulation.add_obj(self)
        self.logging_on = False

        # store time vector length for data allocation if logging
        self.data_length = simulation.get_time_vec_length()

        self.log_data = np.empty([1,1])
        self.log_signals = []
        self.data_idx = 0

        
    def run(self):
        """ run the simfunction. to be set by the inheriting class"""
        raise NotImplementedError


    def log(self,logging_on = True):
        """ Set this object to be logged"""
        self.logging_on = logging_on
    
    def is_logging(self):
        """ Check to see if this object is logging"""
        return self.logging_on
    
    def set_signals(self,signal_list):
        """ set the signals to be logged"""
        self.log_signals = signal_list
    
    def init_logging(self):
        if self.logging_on:
            # make the log data the correct size for the given signal list
            self.log_data = np.empty([self.data_length,len(self.log_signals)])
    
    def log_store(self,data):
        self.log_data[self.data_idx,:] = data
        self.data_idx += 1

    def get_log(self):
        return self.log_data