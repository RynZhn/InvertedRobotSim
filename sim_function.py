class SimFunction:
    """ sim function template. Should reference a parent Simulation object"""
    
    def __init__(self,simuation):
        simulation.add_obj(self)
        self.logging_on = false
        
    def run(self,function):
        """ run the simfunction. to be set by the inheriting class"""
        function()


    def log(self,logging_on = true):
        """ Set this object to be logged"""
        self.logging_on = logging_on
    
    def is_logging(self):
        """ Check to see if this object is logging"""
        return self.logging_on
