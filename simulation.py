class Simulation:
    """ Simulation class that handles tracking time and calling modules within the simuation."""
    def __init__(self):
        
        # Variable to track list of objects to run
        self.sim_stack = []
        # Default sim frequency is 200hz
        self.ts = 1/200 #seconds
        self.start_time = 0 #seconds
        self.end_time = 100 #seconds

    def add_obj(self,sim_obj):
        """ Add objects to the simulation stack"""
        self.sim_stack.append(sim_obj)


    def run(self):
        """ Run the simulation """
        # go through each object in the stack and run its function
        for sim_obj in self.sim_stack:
            sim_obj.run
            
        