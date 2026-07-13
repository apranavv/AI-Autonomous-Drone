from __future__ import print_function
from pymavlink import mavutil
from pymavlink.rotmat import Vector3
import time
from droneobject import droneState
from decimal import Decimal
from queue import Queue 
import pymavlink.dialects.v20.all as dialect


class FlightMeasurements():

    def __init__(self, dronestate: droneState, que: Queue):
        self.verbose = True
        self.droneconnection = dronestate.connection        
        self.processing=True
        self.dronestate = dronestate
        self.que = que
        self.Delegates = {}
        self.Delegates = {
            "HEARTBEAT": self.handle_heartbeat,
            "SYS_STATUS": self.handlesysstatus,
            "BATTERY_STATUS": self.checkBattery,
            "VFR_HUD": self.handle_hud,            
            "VIBRATION": self.checkVibration,
            "GLOBAL_POSITION_INT": self.getCurrentpos,
            "POSITION_TARGET_GLOBAL_INT" : self.gettargetpos,
            "ATTITUDE": self.getCurrentAttitude,
            "LOCAL_POSITION_NED" : self.get_speed_vector,
            "SYSTEM_TIME": self.handle_system_time,
            "MISSION_REQUEST": self.handle_mission_request,
            "MISSION_REQUEST_INT": self.handle_mission_request,
            "MISSION_ACK": self.handle_mission_ack,
            "MISSION_COUNT": self.handle_mission_count,
            "MISSION_ITEM": self.handle_mission_item,
            "MISSION_ITEM_REACHED": self.handle_waypoint_item_reached,
            "MISSION_CURRENT": self.handle_waypoint_current,
            "NAV_CONTROLLER_OUTPUT": self.handlenavcontrolleroutput,
            "IMU_RAW": self.handleIMURaw,
            "VIBRATION": self.handleVibration,
            "COMMAND_ACK": self.commandhandler,
            "HOME_POSITION": self.homeposition,
            "EXTENDED_SYS_STATE": self.handleextendedsysstate,
            "PARAM_VALUE": self.handleparamvalue,
            "FENCE_POINT": self.handlefencepoint
         }
        return None
    
    
    def startmonitor(self):
        print("Thread started to monitor the drone operational measurements")
        self.setMessageInterval()
        while self.processing:
            #if self.dronestate.takeoffcomplete:
                try:
                    msg = self.droneconnection.recv_match(blocking=True)
                    #self.handle_heartbeat(msg)
                    if not msg:
                        continue
                    msg_type = msg.get_type()
                    if msg_type == "BAD_DATA":
                        continue
                    #print("---------------------------***--------", msg_type)
                    try:
                        self.Delegates[msg_type](msg)
                    except KeyError:
                        pass
                except:
                    continue
    
    def handleparamvalue(self, msg):
        self.que["paramvalue"].put(msg)

    def homeposition(self, msg):
        #print("inside the home position handler ", msg)
        self.que["homeposition"].put(msg)

    def handlesysstatus(self,msg):
        #print("handle the system status message", msg)
        self.que["sysstatus"].put(msg)

    def handlefencepoint(self, msg):
        self.que["fencepoint"].put(msg)

    def handlenavcontrolleroutput(self, msg):
        #print("the waypoint distance to target is ", msg.wp_dist)
        self.dronestate.targetLocation["distance"] = msg.wp_dist

    def handleextendedsysstate(self, msg):
        #print("handle the received message for extended system state", msg)
        self.dronestate.state = msg.landed_state
        # check landed state of the vehicle
        '''
        if self.dronestate.state == dialect.MAV_LANDED_STATE_ON_GROUND:
            print("Vehicle is on the ground")
        elif self.dronestate.state == dialect.MAV_LANDED_STATE_TAKEOFF:
            print("Vehicle is taking off")
        elif self.dronestate.state == dialect.MAV_LANDED_STATE_IN_AIR:
            print("Vehicle is on air")
        elif self.dronestate.state == dialect.MAV_LANDED_STATE_LANDING:
            print("Vehicle is landing")
        '''

    def commandhandler(self, msg):
        #print ("inside the command handler", msg)
        self.que["commandhandler"].put(msg)

    def handleIMURaw(self, msg):
        self.dronestate.gyrovector = Vector3(msg.xgyro/100.0, msg.ygyro/100.0, msg.zgyro/100.0)
        self.dronestate.accelerovector = Vector3(msg.xacc/100.0, msg.yacc/100.0, msg.zacc/100.0)
        self.dronestate.magneticFieldvector = Vector3(msg.xmag/100.0, msg.ymag/100.0, msg.zmag/100.0)

    def handleVibration(self, msg):
        self.vibrationvector = Vector3(msg.vibration_x,msg.vibration_y, msg.vibration_z)
        self.acceleroClippingCount = Vector3(msg.clipping_0,msg.clipping_1, msg.clipping_2)
        
    def handle_heartbeat(self, msg):
        self.dronestate.mode = mavutil.mode_string_acm(msg.custom_mode)
        self.que["heartbeat"].put(msg)

    def checkBattery(self, msg):
       if msg.battery_remaining < 20:
            print("battery is very low", msg.battery_remaining)

    def checkVibration(self, msg):
        #print("Vibration is ", msg)
        return
    
    def handle_hud(self, msg):
        #print("--", msg)
        self.airspeed = msg.airspeed
        self.throttle = msg.throttle
        self.groundspeed = msg.groundspeed
        self.climb = msg.climb

    def get_speed_vector(self, msg):
        '''return speed vector, NED'''
        self.dronestate.speedVector =  Vector3(msg.vx, msg.vy, msg.vz)
    
    def get_descent_rate(self):
        '''get descent rate - a positive number if you are going down'''
        return abs(self.get_speed_vector().z)
    
    def getCurrentpos(self, msg):
        #print("-----%  ", msg)
        '''
        gps_data = (float(msg.lat)/10**7,
                    float(msg.lon)/(10**7), msg.alt,
                    msg.relative_alt, msg.vx, msg.vz, msg.hdg)
        '''
        self.dronestate.currentLocation['latitude'] = float(msg.lat) * 1e-7
        self.dronestate.currentLocation['longitude'] = float(msg.lon) * 1e-7
        self.dronestate.timestamp = time.time()
        self.dronestate.altitude = (msg.relative_alt) * 1e-3
        #print("The current position of Drone latitude is ", self.dronestate.LastLocation['latitude'])
        #print("The current position of Drone longitude is ", self.dronestate.LastLocation['longitude'])
        #print("altitude ", self.dronestate.altitude)
                        
    def gettargetpos(self, msg):
        self.dronestate.targetLocation["latitude"] = msg["lat_int"] * 1e-7
        self.dronestate.targetLocation["longitude"] = msg["lon_int"] * 1e-7
        
    def getCurrentAttitude(self, msg):
        #print("handle_attitude")
        self.dronestate.attitude_data = (msg.roll, msg.pitch,
                                        msg.yaw, msg.rollspeed,
                                        msg.pitchspeed, msg.yawspeed)

    def handle_system_time(self, msg):
        unixTimeMs = int(int(msg.time_unix_usec)/1000)
        self.dronestate.LastLocation["timestamp"] = unixTimeMs
        

    def handle_waypoint_current(self, msg):
        self.dronestate.currentWaypoint = msg.seq 
                
    def handle_mission_ack(self, msg):
        print("Inside mission ack handler")
        self.que["missionack"].put(msg)
        
    def handle_mission_count(self, msg):
        print("Inside Mission Count handler")

    def handle_mission_item(self, msg):
        print("inside mission_item handler")
        print("WP " + str(msg.seq) + " " + str(msg.x) + " " + str(msg.y))

    def handle_waypoint_item_reached(self, msg):
        print(msg.seq , " waypoint completed")
        if self.dronestate.totalMissionWaypoints == -1:
            return
        self.dronestate.totalMissionWaypoints -= 1
        print(self.dronestate.totalMissionWaypoints, " waypoints remaining")
        if self.dronestate.totalMissionWaypoints <= 0:
            print("All waypoints completed")
            self.dronestate.missioninProgress = False
            self.dronestate.totalMissionWaypoints = -1
            self.que["missionstate"].put("complete")
            
    def handle_mission_request(self, msg):
        #print("inside mission request handler ", msg)
        self.que["missionreq"].put(msg)

    def setMessageInterval (self):
        # Set individual request command for messages
        '''
        message = self.droneconnection.mav.command_long_encode(
            self.droneconnection.target_system,  # Target system ID
            self.droneconnection.target_component,  # Target component ID
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,  # ID of command to send
            0,  # Confirmation
            mavutil.mavlink.MAVLINK_MSG_ID_BATTERY_STATUS,  # param1: Message ID to be streamed
            1000000, # param2: Interval in microseconds
            0,       # param3 (unused)
            0,       # param4 (unused)
            0,       # param5 (unused)
            0,       # param5 (unused)
            0        # param6 (unused)
            )

        # Send the COMMAND_LONG
        self.droneconnection.mav.send(message)

        # Wait for a response (blocking) to the MAV_CMD_SET_MESSAGE_INTERVAL command and print result
        response = self.droneconnection.recv_match(type='COMMAND_ACK', blocking=True)
        if response and response.command == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            print("Command accepted")
        else:
            print("Command failed")
        '''
        return True
    
#-------------------------------------------------------------------------------------------------------------------------------
#-------------------------------------------------------------------------------------------------------------------------------
#-------------------------------------------------------------------------------------------------------------------------------


    
    

    
    
    