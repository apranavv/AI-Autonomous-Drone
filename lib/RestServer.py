from flask import Flask, jsonify, request
from pymavlink import mavutil
from lib.utilities.droneobject  import droneState
import threading, time

class droneRestService:
    def __init__(self,dronestate: droneState):
        # Initialize the Flask app
        self.app = Flask(__name__)
        self.current_altitude = 100.0  # Example altitude in meters
        self.droneconnection = dronestate.connection
        self.dronestate = dronestate
        self.server_thread = None
        self.drone = self.dronestate.drone

        # Register the routes
        self.register_routes()

    def execute(self):
        self.run()

    def register_routes(self):
        # Define the GET endpoint for altitude
        @self.app.route('/api/altitude', methods=['GET'])
        def get_altitude():
            return self.drone_core_getaltitude()
        
        # Define the POST endpoint for graceful shutdown
        @self.app.route('/api/shutdown', methods=['POST'])
        def shutdown():
            return self.shutdown_service()
    
    
    def drone_core_arm(self):
        if self.drone.arm():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
    
    def drone_core_isarmed(self):
        return self.drone.is_armed()     

    def drone_core_isdisarmed(self):
        return self.drone.is_disarmed()        
        
    
    def drone_core_disarm(self):
        if self.drone.disarm():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
    
    def check_core_preflightstatus(self):
        if self.drone.prearmcheck():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
    
    def drone_core_land(self):
        if self.drone.prearmcheck():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
        
    def drone_core_disconnect(self):
        if self.drone.disconnect():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
    
    def drone_core_start(self):
        if self.drone.startops():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
        
    def drone_core_startAutonomous(self):
        if self.drone.startAutonomous():
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)


    def drone_core_takeoff(self, alt):
        if self.drone.takeoff(alt):
            x = True
        else:
            x = False
        response = {
            'status': x
        }
        return jsonify(response)
    
    def drone_wp_common_circle(self):
        return
    
    def drone_core_setpositioninmeters(self):
        return
    
    def drone_core_setpositionincoords(self):
        return
    
    def drone_wp_create(self):
        return
    
    def drone_wp_setcurrentWP(self):
        return
    
    def drone_wp_change(self):
        return
    
    def drone_wp_clearall(self):
        return
    
    def drone_core_setaltitude(self, alt, direction):
        self.drone.setAltitude(alt, direction)
        response = {
            'status': True
        }
        return jsonify(response)
    
    def drone_core_getaltitude(self):

        response = {
            'altitude': self.dronestate.altitude
        }
        return jsonify(response)
    
    def drone_core_getposition(self):
        response = {
            'lat': self.dronestate.currentLocation["latitude"],
            'lon': self.dronestate.currentLocation["longitude"]
        }
        return jsonify(response)
    
    def drone_core_getspeed(self):
        response = {
            'altitude': self.dronestate.groundspeed
        }
        return jsonify(response)
        
    
    def drone_core_setspeed(self, speed): 
        self.drone.changespeed(speed)
        response = {
            'status': True
        }
        return jsonify(response)
    
    def drone_core_setyaw(self):
        return
    
    def drone_core_pause(self):
        self.drone.pause_drone()
        response = {
            'status': True
        }
        return jsonify(response)
    
    def drone_core_resume(self):
        self.drone.resume_drone()
        response = {
            'status': True
        }
        return jsonify(response)
    
    def drone_core_setnewhomelocation(self):
        return
    
    def drone_core_getcurrenthomelocation(self):
        response = {
            'lat': self.dronestate.homeLocation["latitude"],
            'lon': self.dronestate.homeLocation["longitude"]
        }
        return jsonify(response)
        
    
    def drone_core_changemode(self, mode):
        response = {
             self.drone.changemode(mode)
        }
        return jsonify(response)
            
        
    def drone_core_getcurrentmode(self):
        response = {
            self.drone.getCurrentMode()
        }
        return jsonify(response)
            
        
    def shutdown_service(self):
        # Shutdown the Flask app gracefully
        shutdown_thread = threading.Thread(target=self._shutdown)
        shutdown_thread.start()
        return jsonify({"message": "Shutting down..."}), 200

    def _shutdown(self):
        # Wait a moment to ensure the response is sent
        time.sleep(1)
        # Shutdown the Flask app
        func = request.environ.get('werkzeug.server.shutdown')
        if func is not None:
            func()
        else:
            raise RuntimeError('Not running with the Werkzeug Server')

    def run(self, host='0.0.0.0', port=5000):
        # Run the Flask app
        self.app.run(host=host, port=port)
