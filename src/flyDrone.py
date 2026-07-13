import argparse
from lib.dronecontroller import HiDrone
from lib.RestClient import wayPointManager
from lib.wpfencecontroller import wayPointFenceController
from lib.RestServer import droneRestService
from lib.utilities.droneobject import droneState
import signal
import sys, time
import threading
from lib.utilities.measureOps import FlightMeasurements
from queue import Queue 
from flask import Flask, jsonify

'''to run execute - python3 -m src.flyDrone'''

class flyDrone:
    def __init__(self, args):
      signal.signal(signal.SIGINT, self.handle_sigint)
      self.args = args
      self.dronestate = droneState()
      self.dictQueue = {}
      self.dictQueue["commandhandler"] = Queue()
      self.dictQueue["missionack"] = Queue()
      self.dictQueue["missionreq"] = Queue()
      self.dictQueue["heartbeat"] = Queue()
      self.dictQueue["general"] = Queue()
      self.dictQueue["sysstatus"] = Queue()
      self.dictQueue["homeposition"] = Queue()
      self.dictQueue["missionstate"] = Queue()
      self.dictQueue["paramvalue"] = Queue()
      self.dictQueue["fencepoint"] = Queue()

      self.drone = HiDrone(args, self.dronestate, self.dictQueue)      
      self.dronestate.connection = self.drone.droneconnection
      self.wayPointManager = wayPointManager(self.dronestate)
      self.wayPointfenceController = wayPointFenceController(self.dronestate, self.dictQueue)
      self.waypointexist = False
      self.interrupt = 0
      self.droneRestservice = droneRestService(self.dronestate)
      self.dronestate.drone = self.drone
      
      '''
      if (args.mission_file is not None):
          self.waypoints = wayPointManager(self.drone.droneconnection)
          self.waypointexist = True
      '''
           
      self.measurementmonitor = FlightMeasurements(self.dronestate, self.dictQueue)
      self.dronemeasurementthread = threading.Thread(target=self.measurementmonitor.startmonitor, daemon=True, name='measurements')
      self.dronerunner = threading.Thread(target=self.drone.startAutonomous, daemon=True, name='dronerunner') 
      self.waypointthread = threading.Thread(target=self.wayPointManager.execute, daemon=True, name='dronerunner')
      self.waypointfencethread = threading.Thread(target=self.wayPointfenceController.execute, daemon=True, name='dronefencecontroller')
      self.droneRestservicethread = threading.Thread(target=self.droneRestservice.execute, daemon=True, name='dronerestservices')
      

    def Execute(self):     
        self.dronemeasurementthread.start()
        time.sleep(1)
        self.dronerunner.start()
        time.sleep(1)
        self.waypointfencethread.start()
        time.sleep(2)
        self.waypointthread.start()
        time.sleep(2)
      
        self.droneRestservicethread.start()

        self.dronerunner.join()
        self.measurementmonitor.processing = False
        self.wayPointManager.processing = False
        self.wpcommonController.processing = False
        self.waypointthread.join()
        self.waypointfencethread.join()
        self.dronemeasurementthread.join()
        self.droneRestservice.shutdown_service()
        print("Measurement thread is closed")
                
    def handle_sigint(self, signal, frame):
        # CTRL_C handler 
        self.interrupt=self.interrupt+1
        
        if self.interrupt > 1:
            sys.exit(0)
        print("Drone operation is interrupted through Control Interrupt")
        print(self.drone.land(20))
        print(self.drone.disarm())
        print(self.drone.disconnect())
        sys.exit(0)        
        
def main():
        parser = argparse.ArgumentParser()
        parser.add_argument('--connection_string', default='udpin:localhost:14550', help='Connection string for MAVLink.')
        #parser.add_argument('--mission_file', type=str, default='waypoints/CMAC_square.plan', help='Path to the mission file.')
        #parser.add_argument('--mission_file', type=str, default=None, help='Path to the mission file.')
        
        args = parser.parse_args()
        dronec= flyDrone(args)
        dronec.Execute()

if __name__ == "__main__":
    main()
    
