import time
from pymavlink.rotmat import Vector3

class droneState:
    def __init__(self):
        self.mode = None
        self.state = 0
        self.armed = False
        self.connection = None
        self.enabled = False
        self.takeoffcomplete=False
        self.vehicletype = "UNKNOWN"
        self.sysid = 0
        self.drone = None
        self.componentid = 0
        self.starttime = time.time()
        self.speedVector = None
        self.readytoland = False
        
        self.currentLocation = {
            'timestamp': 0,
            'latitude': 0,
            'longitude': 0,
            'altitude' : 0
        }
        self.homeLocation = {
            'latitude': 0,
            'longitude': 0
        }
        self.targetLocation = {
            'latitude': 0,
            'longitude': 0,
            'distance' : 0
        }
        self.altitude = 0
        self.climb = 0
        self.throttle = 0
        self.groundspeed = 0
        self.airspeed = 0
        self.gyrovector = Vector3(0,0,0)
        self.accelerovector = Vector3(0,0,0)
        self.magneticFieldvector = Vector3(0,0,0)
        self.vibrationvector = Vector3(0,0,0)
        self.acceleroClippingCount = Vector3(0,0,0)
        
        # Mission specific stores
        self.currentWaypoint = None
        self.totalMissionWaypoints = -1
        self.missioninProgress = False    
        self.currentWaypointname = None
        self.waypoints = {1: {"autocontinue": 1, "command": 16, "lat": -35.36273929, "lon": 149.1651582, "alt" : 10.0, "waypointname": "first"}, # autocontinue, command, lat, lon, altitude
                          2: {"autocontinue": 1, "command": 16, "lat": -35.36267574, "lon": 149.16605724, "alt" : 10.0, "waypointname": "second"},
                           3: {"autocontinue": 1, "command": 16, "lat": -35.36273929, "lon": 149.16605724, "alt" : 10.0, "waypointname": "third"}}

        self.homeposition = {0: {"autocontinue": 1, "command": 16, "lat": -35.3632621, "lon": 149.1652373, "alt" : 583.9, "waypointname": "homeposition"}}
