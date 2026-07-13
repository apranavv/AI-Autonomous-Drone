
import threading
import time
from utilities.wait_for_position_aiding import wait_until_position_aiding
from lib.utilities.droneobject import droneState
from lib.utilities.preFlightcheck import PreFlightCheck
from lib.pyconstants import AutoPilotModes
from lib.wpmissioncontroller import wayPointController
from pymavlink import mavutil
import math
import geopy.distance
import pymavlink.dialects.v20.all as dialect


class HiDrone():

    def __init__(self,args, dronestate: droneState, que):
        
        self.takeoffComplete = False
        self.dronestate = dronestate
        self.que = que        
        
        self.boot_time = time.time()
        while time.time() - self.boot_time < 10:
             # Start a connection listening to a UDP port
            self.droneconnection = mavutil.mavlink_connection(args.connection_string, baud=115200, autoreconnect=False, timeout=3, source_system=255,
                                                              source_component=0, retries=3, use_native=False)
            self.droneconnection.wait_heartbeat()
            self.dronestate.sysid = self.droneconnection.target_system
            self.dronestate.componentid = self.droneconnection.target_component
            print("Heartbeat from system with system id %u and the system component %u)" %(self.dronestate.sysid, self.dronestate.componentid))
                
            if (self.dronestate.sysid != None):
                print("Sending all stream request for rate = 4")
                #for i in range(1, 1):
                #print("Going to execute command ", mavutil.mavlink.enums["MAV_CMD"][mavutil.mavlink.MAV_DATA_STREAM_ALL].name)
                self.droneconnection.mav.request_data_stream_send(self.dronestate.sysid,
                                                                  self.dronestate.componentid,
                                                                  mavutil.mavlink.MAV_DATA_STREAM_ALL, 
                                                                  4, 
                                                                  1)
                
                
                # create set message interval command
                message = dialect.MAVLink_command_long_message(
                        self.dronestate.sysid,  # Target system ID
                        self.dronestate.componentid,  # Target component ID
                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,  # ID of command to send
                        0,  # Confirmation
                        dialect.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,  # param1: Message ID to be streamed
                        1000000, # param2: Interval in microseconds
                        0,       # param3 (unused)
                        0,       # param4 (unused)
                        0,       # param5 (unused)
                        0,       # param5 (unused)
                        0        # param6 (unused)
                        )
                self.droneconnection.mav.send(message)
                '''
                response = self.droneconnection.recv_match(type='COMMAND_ACK', blocking=True)
                print(response)
                if response and response.command == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                     print("Command accepted")
                else:
                    print("Command failed")
                print("the current mode is", self.dronestate.mode)
                '''
                return None
            else:
                self.droneconnection.close()

    def startAutonomous(self) -> bool:
        print("Inside the Drone start thread")
        print("Peforming Drone Preflight Check")
        timeout = 10

        if(self.preFlightCheck() is False):
            print("Drone Preflight check has failed and could not start.")
            return False
        print("Drone Preflight check passed")        
        
        start_time = time.time()
        while True: 
            if time.time() - start_time > timeout:
                print("Preflight Calibration Failed due to timeout and returning from start function")
                return False
            print("Waiting for Preflight Calibration check command handler queue message")
            response = self.que["commandhandler"].get()
            print("Checking for preflight calibration command ", mavutil.mavlink.enums["MAV_CMD"][response.command].name)
            print("Checking for preflight calibration result ", mavutil.mavlink.enums["MAV_RESULT"][response.result].name)
            if response and response.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION and response.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Preflight Calibration Failed")
                continue
            if response and response.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Preflight Calibration successful")
                break
            

        # Drone should be in Guided mode while arming the drone
        print("Drone mode is changed now to Guided")
        self.droneconnection.set_mode("GUIDED")
        start_time = time.time()
        while True:
            if time.time() - start_time > timeout:
                print("Change of mode due to timeout and returning from start function")
                return False
            response = self.que["commandhandler"].get()
            print("change of mode command executed ", mavutil.mavlink.enums["MAV_CMD"][response.command].name)
            print("Change of mode command response obtained from the queue ", mavutil.mavlink.enums["MAV_RESULT"][response.result].name)
            if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Mode changed successfully to ", "GUIDED")
                break
        self.arm()

        if self.startops() is True: 
            print("start check passed and Drone is ready to takeoff")

        if self.takeoff(10):
            print("Drone has takenoff")
        else:
            print("Took too long to reach its desired altitude. Breaking and landing the drone")
            if self.land():
                print("Landing Sequence complete")
            return True
        
        time.sleep (8)
        while True:
            if self.dronestate.missioninProgress:
                print("Drone distance from home location is ", round(self.getVehicledistancefromHome(),2), " meters")
                print("Drone distance from home location is from speed vector X ", self.dronestate.speedVector, " meters")
                print("Drone distance to current target waypoint location is ", self.dronestate.targetLocation["distance"], " meters")
                print("current waypoint is ", self.wayPointController.getMissionName(self.dronestate.currentWaypoint))
                time.sleep (1)
            else:
                print("Exiting the loop to track distance of drone from home location")
                break

        self.wayPointControllerthread.join()
        self.droneconnection.set_mode("RTL")
        response = self.que["commandhandler"].get()
        if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            print("Mode changed successfully to RTL")

        if self.land():
            print("Landing Sequence complete")
        return True

    def takeoff(self,takeoff_altitude) -> bool:

        takeoff_params = [0, 0, 0, 0, 0, 0, takeoff_altitude]
        alt_min=takeoff_altitude*0.90
        alt_max=takeoff_altitude*1.05
        timeout = 10
        
        # Command Takeoff
        print("Going to execute command ", mavutil.mavlink.enums["MAV_CMD"][mavutil.mavlink.MAV_CMD_NAV_TAKEOFF].name)
        self.droneconnection.mav.command_long_send(self.dronestate.sysid, 
                                                  self.dronestate.componentid,
                                                  mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                                  0,
                                                  takeoff_params[0],
                                                  takeoff_params[1],
                                                  takeoff_params[2],
                                                  takeoff_params[3],
                                                  takeoff_params[4],
                                                  takeoff_params[5],
                                                  takeoff_params[6])
        start_time = time.time()
        while True:
            if time.time() - start_time > timeout:
                print("Takeoff command Failed due to timeout and returning from takeoff function")
                return False
            response = self.que["commandhandler"].get()
            print("command ack received inside takeoff function us for command ", mavutil.mavlink.enums["MAV_CMD"][response.command].name)
            print("command ack response received inside takeoff function  ", mavutil.mavlink.enums["MAV_RESULT"][response.result].name)
            if response and response.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("takeoff command successfully acknowledged")
                break
            if response and response.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF and response.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("takeoff command unsuccessfully and returning")
                return False
            
        while self.dronestate.state == dialect.MAV_LANDED_STATE_TAKEOFF:
            print("waiting for drone to takeoff")
            time.sleep(1)

        self.wayPointController = wayPointController(self.droneconnection, self.dronestate, self.que)
        starttime = time.time()
        trycounter = 0
        while (self.dronestate.altitude < alt_min):
            time.sleep(1)
            print("Waiting to reach the takeoff expected altitude with current altitude is ", self.dronestate.altitude)
            if trycounter > 1:
                if time.time() - starttime > 20:
                    print("change the altitude now...")
                    self.setAltitude(10, "up")
                    starttime = time.time()
                    trycounter += 1
                else:
                    print("could not reach the desired altitude...moving anyway")
                    break
        
        print("Takeoff Complete and drone has reached the desired altitude")
        location_ = (self.droneconnection.location())
        print("Drone starting location in Lat and Long is ", location_)
        self.dronestate.homeLocation['latitude'] = location_.lat
        self.dronestate.homeLocation['longitude'] = location_.lng
        self.dronestate.takeoffcomplete = True
        print("starting waypoint navigation steps")
        self.wayPointControllerthread = threading.Thread(target=self.wayPointController.execute, daemon=True, name='WPrunner')
        self.wayPointControllerthread.start()        
        return True
    
    def startops(self) -> bool:
        wait_until_position_aiding(self.droneconnection, self.que)
        return True
   
    def land(self) -> True:
        print("landing request for Drone is being processed")
        # Send a command to land
        
        while True:            
            if self.dronestate.state == dialect.MAV_LANDED_STATE_ON_GROUND:
                print("Drone landed successfully")
                break
            if self.dronestate.state == dialect.MAV_LANDED_STATE_LANDING:
                continue
            while True:
                self.droneconnection.mav.command_long_send(
                    self.droneconnection.target_system, 
                    self.droneconnection.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_LAND, 
                    0, 0, 0, 0, 0, 0, 0, 0
                )
                response = self.que["commandhandler"].get()
                # Wait for the acknowledgment
                if response and response.command == mavutil.mavlink.MAV_CMD_NAV_LAND and response.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Landing command request failed")
                    continue
                if response and response.command == mavutil.mavlink.MAV_CMD_NAV_LAND and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("Landing command accepted successful")
                    break
                time.sleep(1)
        self.disarm()
        self.disconnect()
        return True
    
    def prearmcheck(self) -> bool:
        while True:
            msg = self.que["sysstatus"].get()
            # get pre-arm healthy bit
            prearm_status_bit = msg.onboard_control_sensors_health & dialect.MAV_SYS_STATUS_PREARM_CHECK
            prearm_status = prearm_status_bit == dialect.MAV_SYS_STATUS_PREARM_CHECK
        
            print("waiting for prearm to complete successfully")
            if prearm_status:
                # vehicle can be armable
                #print("Vehicle is armable")
                break
        return True
    
    def arm(self) -> bool:
        print("Going to Arm the drone")
        self.prearmcheck()
        self.droneconnection.arducopter_arm()
        self.is_armed()
        self.droneconnection.motors_armed_wait()
        print("Droned ARMed successfully")
        return True

    def disarm(self) -> bool:
        print("going to un-arm the drone")
        self.droneconnection.arducopter_disarm()
        self.is_disarmed()      
        self.droneconnection.motors_disarmed_wait()  
        print("Droned un-armed successfully")
        return True

    def changemode (self, mode) -> bool:
        
        # Get mode ID
        print("going to change the mode for Drone to", mode)
        self.droneconnection.set_mode(mode)
        while self.dronestate.mode == mode:
            print("waiting to complete the change of mode to ", mode)
        print("Droned mode changed successfully to ", mode)
        return True

    def getCurrentMode(self):
        mode = self.droneconnection.messages['HEARTBEAT'].custom_mode
        return (AutoPilotModes(mode).name)  

    def disconnect(self) -> bool:
        """
        Disconnect from the drone. Always a good idea when done
        """
        print("the current mode is", self.getCurrentMode())
        self.droneconnection.close()
        
    def preFlightCheck(self):
        droneFlightCheck = PreFlightCheck(self.droneconnection)
        if droneFlightCheck.preFlightCheck() is False:
            return False       
        return True

    def is_armed(self) -> bool:
        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_COMPONENT_ARM_DISARM:
                break

        while True:
            msg = self.que["heartbeat"].get()
            armed_bit = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            arm_status = armed_bit == dialect.MAV_MODE_FLAG_SAFETY_ARMED
            if arm_status:
                self.dronestate.armed = arm_status
                self.dronestate.enabled = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
                break
        return True

    def is_disarmed(self):
        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_COMPONENT_ARM_DISARM:
                break 

        while True:
            msg = self.que["heartbeat"].get()
            armed_bit = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            arm_status = armed_bit == dialect.MAV_MODE_FLAG_SAFETY_ARMED
            if not arm_status:
                self.dronestate.armed = arm_status
                self.dronestate.enabled = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
                break   
      

    def setAltitude(self, altitude: int, direction):
        # send direction value as {"UP", "DOWN"}

        # send target location command to the vehicle
        if direction != 'DOWN':
            altitude = -altitude

        self.droneconnection.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
                                    self.droneconnection.target_system, self.droneconnection.target_component, 
                                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, int(0b110111111000), 
                                    0, 0, altitude, 0, 0, 0, 0, 0, 0, 0, 0))

    def getVehicledistancefromHome(self):
        # Returns the ground distance in metres between two LocationGlobal objects.
        homelocation = (self.dronestate.homeLocation["latitude"], self.dronestate.homeLocation["longitude"])
        vehiclelocation = (self.dronestate.currentLocation["latitude"], self.dronestate.currentLocation["longitude"])

        return geopy.distance.GeodesicDistance(homelocation, vehiclelocation).meters
    
    def moveByMeters(self, forward: float, sideways: float, altitude: float):
        
        if forward != 0:
            typemask = int(0b110111111110)
        if sideways != 0:
            typemask = int(0b110111111101)
        if forward != 0 and altitude != 0:
            typemask = int(0b110111111010)
        if forward != 0 and sideways != 0:
            typemask = int(0b110111111100)
        if sideways != 0 and altitude != 0:
            typemask = int(0b110111111001)
        if forward != 0 and sideways != 0 and altitude != 0:
            typemask = int(0b110111111000)
        

        self.droneconnection.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
                                    self.droneconnection.target_system, self.droneconnection.target_component, 
                                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, typemask, 
                                    forward, sideways, altitude, 0, 0, 0, 0, 0, 0, 0, 0))

    def moveByCordinates(self, forward: float, sideways: float, altitude: float):
        
        if forward != 0:
            typemask = int(0b110111111110)
        if sideways != 0:
            typemask = int(0b110111111101)
        if forward != 0 and altitude != 0:
            typemask = int(0b110111111010)
        if forward != 0 and sideways != 0:
            typemask = int(0b110111111100)
        if sideways != 0 and altitude != 0:
            typemask = int(0b110111111001)
        if forward != 0 and sideways != 0 and altitude != 0:
            typemask = int(0b110111111000)
        

        self.droneconnection.mav.send(mavutil.mavlink.MAVLink_set_position_target_global_int_message(10, 
                                    self.droneconnection.target_system, self.droneconnection.target_component, 
                                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, typemask, 
                                    int(forward * 10**7), int(sideways * 10**7), int(altitude * 10**7), 0, 0, 0, 0, 0, 0, 0, 0))
        
    def pause_drone(self):
        # create the command
        command = dialect.MAVLink_command_long_message(target_system=self.droneconnection.target_system,
                                                    target_component=self.droneconnection.target_component,
                                                    command=dialect.MAV_CMD_DO_PAUSE_CONTINUE,
                                                    confirmation=0,
                                                    param1=self.pause,
                                                    param2=0,
                                                    param3=0,
                                                    param4=0,
                                                    param5=0,
                                                    param6=0,
                                                    param7=0)

        # send this command to the vehicle
        self.droneconnection.mav.send(command)
        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_DO_PAUSE_CONTINUE:
                break


    def resume_drone(self):
        # create the command
        command = dialect.MAVLink_command_long_message(target_system=self.droneconnection.target_system,
                                                    target_component=self.droneconnection.target_component,
                                                    command=dialect.MAV_CMD_DO_PAUSE_CONTINUE,
                                                    confirmation=0,
                                                    param1=self.resume,
                                                    param2=0,
                                                    param3=0,
                                                    param4=0,
                                                    param5=0,
                                                    param6=0,
                                                    param7=0)

        # send this command to the vehicle
        self.droneconnection.mav.send(command)
        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_DO_PAUSE_CONTINUE:
                break

    def changehomeposition (self, lat, lon):
        
        # create set home position command
        command = dialect.MAVLink_command_long_message(target_system=self.droneconnection.target_system,
                                                    target_component=self.droneconnection.target_component,
                                                    command=dialect.MAV_CMD_DO_SET_HOME,
                                                    confirmation=0,
                                                    param1=0,
                                                    param2=0,
                                                    param3=0,
                                                    param4=0,                                                    
                                                    param5=int(self.dronestate.homeposition[0]["lat"]),
                                                    param6=int(self.dronestate.homeposition[0]["lon"]),
                                                    param7=583.9)

        # send command to the vehicle
        self.droneconnection.mav.send(command)
        
        response = self.que["commandhandler"].get()
        print("The drone home position request response is ", response)
        if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_HOME and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            print("home position changed successfully")


    def currenthomeposition (self):
        # create request message command
        request_message_command = dialect.MAVLink_command_long_message(target_system=self.droneconnection.target_system,
                                                               target_component=self.droneconnection.target_component,
                                                               command=dialect.MAV_CMD_GET_HOME_POSITION,
                                                               confirmation=0,
                                                               param1=0,
                                                               param2=0,
                                                               param3=0,
                                                               param4=0,
                                                               param5=0,
                                                               param6=0,
                                                               param7=0)
        # send command to the vehicle
        self.droneconnection.mav.send(request_message_command)
        msg = self.que["homeposition"].get()
        self.dronestate.homeLocation["latitude"] = float(msg.latitude)/10**7
        self.dronestate.homeLocation["longitude"] = float(msg.longitude)/10**7

    def changespeed(self, speed: float):

        self.droneconnection.mav.command_long_send(
            self.droneconnection.target_system,
            self.droneconnection.target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,0,0,speed,0,0,0,0,0)

        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_DO_CHANGE_SPEED:
                break


    def handlerotatealongaxis(self, yaw_rate: float):
        typemask = int(0b010111111111)
        self.droneconnection.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
                                    self.droneconnection.target_system, self.droneconnection.target_component, 
                                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, typemask, 
                                    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                    yaw_rate)) # radians/second
    

    def handlechangeyaw(self, yaw: float): #yaw value in degree (rotates in counter clock wise)
        typemask = int(0b100111111111)
        self.droneconnection.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(10, 
                                    self.droneconnection.target_system, self.droneconnection.target_component, 
                                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, typemask, 
                                    0, 0, 0, 0, 0, 0, 0, 0, 0, 
                                    math.radians(yaw), # specify in radians for a given degree
                                    0)) 

    def handlechangeyawwithrateplusdirection(self, yaw: int, yaw_rate: int, direction: int = -1, absflag: int = 0):
        self.droneconnection.mav.command_long_send(
            self.droneconnection.target_system,
            self.droneconnection.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,0,
            yaw, #yaw in degress. The change will be dependent on absflag
            yaw_rate, #type=int, change in degrees per second. high value implies change changes very fast. typically value 10-20
            direction, #type=int, choices=[-1, 1], default=-1. -1 = CCW and +1 = CW. Used only if we specify absflag  = 1. Ignore if absflag = 0
            absflag, # The absolute/relative flag with type=int, choices=[0, 1], default=0,  0 for absolute, 1 for relative"
            0,0,0)        
       
        while True:
            message = self.que["commandhandler"].get()
            if message.result == dialect.MAV_RESULT_ACCEPTED and message.command == dialect.MAV_CMD_CONDITION_YAW:
                break
    

