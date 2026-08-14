class SimFunction:
    """ sim function template. Should reference a parent Simulation object"""
    
    def __init__(self,simuation):
        simulation.add_obj(self)
        

    def run(self,function):
        function()
