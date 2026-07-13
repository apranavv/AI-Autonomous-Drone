import json
import pymavlink.dialects.v20.all as dialect
from typing import Dict, Optional
from pymavlink import mavutil
import time
from lib.utilities.droneobject import droneState

class wayPointController():

    def __init__(self, droneconnection: mavutil.mavlink_connection, dronestate: droneState, que):
        self.droneconnection = droneconnection
        self.dronestate=dronestate
        self.last_msg = None
        self.ack = False
        self.last_ack = None
        self.que = que
        self.pause = 0
        self.resume = 1
        self.wploader = []
        return 
    
    def execute (self):
        #mission_file = os.path.join(os.path.dirname(__file__), "waypoints", "CMAC_square.plan")
        self.upload_mission()        
        while True:
            if self.dronestate.state == dialect.MAV_LANDED_STATE_ON_GROUND:
                break
            if not self.dronestate.missioninProgress:
                break
            msg = self.que["missionstate"].get()
            if msg != "complete":
                continue

            time.sleep(5)     
        return True

    def upload_mission(self) -> Optional[bool]:
        '''
        mission = self.read_qgc_mission(mission_file)
        if not mission:
            return None
        '''
        # Create MAVLink waypoint loader        

        seq = 0  # Waypoint sequence begins at 0
        
        # Adding home position waypoint for Ardupilot
        self.addhomepositionTowaypoint()
        seq += 1  # Increase waypoint sequence
        
        # Add all waypoints from mission to MAVLink waypoint loader
        
        '''
        for wp in mission["mission"]["items"]:
            self.addwaypoint(wploader, connection, wp, seq)
            seq += 1  # Increase waypoint sequence for the next waypoint
        print("Total Mission Count for this execution is ", seq)
        '''
        for i in self.dronestate.waypoints.keys():
            self.addwaypoint( int(i), self.dronestate.waypoints[i])
            seq += 1 # Increase waypoint sequence for the next waypoint

        print("Total Mission Count for this execution is ", seq)
        return self.upload_mission()
        
        #return
    
    def addhomepositionTowaypoint(self) -> None:
        self.wploader.append(mavutil.mavlink.MAVLink_mission_item_int_message(
            0, 
            0, 
            0, #seq 
            dialect.MAV_FRAME_GLOBAL, #frame
            dialect.MAV_CMD_NAV_WAYPOINT,  #command
            0, 
            0, 
            0, 0, 0, 0,
            int(self.dronestate.homeposition[0]["lat"] * 10 ** 7), 
            int(self.dronestate.homeposition[0]["lon"] * 10 ** 7), 
            0,
            dialect.MAV_MISSION_TYPE_MISSION #mission type
        ))

    
    def addwaypoint(self, seq, wp) -> None:
        self.wploader.append(mavutil.mavlink.MAVLink_mission_item_int_message(
            self.droneconnection.target_system, self.droneconnection.target_component, 
            seq, 
            dialect.MAV_FRAME_GLOBAL_RELATIVE_ALT, #frame 
            dialect.MAV_CMD_NAV_WAYPOINT,  #command
            0,  #current
            int(wp["autocontinue"]), #autocontinue
            0, 
            0, 
            0, 
            0, 
            int(wp["lat"] * 10 ** 7), #lat
            int(wp["lon"] * 10 ** 7),  #lon
            int(wp["alt"]), #altitude
            dialect.MAV_MISSION_TYPE_MISSION
        ))    
    
    def upload_mission(self) -> bool:
        if not self.clear_missions():
            print(" Unable to clear an existing active mission and hence upload mission failed")
            return False
        self.dronestate.totalMissionWaypoints = len(self.wploader)-1
        print('Going to send the total waypoint count to Pilot for ', self.dronestate.totalMissionWaypoints)
        self.droneconnection.waypoint_count_send((self.dronestate.totalMissionWaypoints)+1) # add the home location waypoint as well in total count
        ack = None
        for i in range(len(self.wploader)):
            ack = self.que["missionreq"].get()
            print("printing the response ", ack)
            #print("waypoint  is", self.wploader[ack.seq])
            self.droneconnection.mav.send(self.wploader[ack.seq])
        print("uploaded the wavepoints to the pilot" )
        msg = self.que["missionack"].get()
        print("printing the response ", msg)
        if msg is None:
            self.droneconnection.set_mode("RTL")
            response = self.que["commandhandler"].get()
            if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Mode changed successfully to ", "RTL")
        if msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
            print('waypoint upodate successfully and changing the mode to Auto')
            self.droneconnection.set_mode("AUTO")
            response = self.que["commandhandler"].get()
            if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Mode changed successfully to AUTO")
                self.dronestate.missioninProgress = True                
        if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
            print("Response message type value as per https://mavlink.io/en/messages/common.html#MAV_MISSION_RESULT is ", msg.type)
            self.droneconnection.set_mode("RTL") 
            response = self.que["commandhandler"].get()
            if response and response.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Mode changed successfully to ", "RTL")
        return True
    
    def clear_missions(self) -> bool:
        # Clear any existing mission from vehicle
        print('Received request to Clear existing mission')
        retrycount = 0;
        if self.dronestate.state == dialect.MAV_LANDED_STATE_ON_GROUND:
            return False
        if self.dronestate.state == dialect.MAV_LANDED_STATE_LANDING:
            return False
        if self.dronestate.missioninProgress:
            print("Mission in progress and try later")
            return False
        try:
            while True:
                if (retrycount < 3):
                    print('Going to Clear existing mission')
                    self.dronestate.WPclearSession = False
                    self.droneconnection.mav.mission_clear_all_send(self.droneconnection.target_system, mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
                    msg = self.que["missionack"].get()
                    if msg is None:
                        continue
                    if msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                        return True
                    if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                        print("Response message type value as per https://mavlink.io/en/messages/common.html#MAV_MISSION_RESULT is ", msg.type)
                        continue
                    retrycount += 1
                    time.sleep(1)
                else:
                    print("Acknowlegement to clear the session is not received for more than three tries and hence returning")
                    return False
        except:
            print("mavutil send failure, re-attempting")
            return False
        
        
    def setmissioncurrent(self, seq_desired):

        # create MAV_CMD_DO_SET_MISSION_CURRENT command
        message = dialect.MAVLink_command_long_message(target_system=self.droneconnection.target_system,
                                               target_component=self.droneconnection.target_component,
                                               command=dialect.MAV_CMD_DO_SET_MISSION_CURRENT,
                                               confirmation=0,
                                               param1=seq_desired,
                                               param2=0,
                                               param3=0,
                                               param4=0,
                                               param5=0,
                                               param6=0,
                                               param7=0)

        # send this message to the vehicle
        self.droneconnection.mav.send(message)
        msg = self.que["general"].get()
        print("The drone current mission is now set to", msg.seq)
        if msg.seq == seq_desired:
            print("Set current mission item is successful")
        else:
            print("Failed to set current mission item")

    def changemissionCoordinatesduringFlight(self, wp, startindx, endindx):
        '''
        Send MISSION_WRITE_PARTIAL_LIST message to the vehicle first
        Vehicle will respond to this with MISSION_REQUEST message
        This message contains requested mission item sequence number
        Respond to this message with MISSION_ITEM_INT message as soon as possible
        Vehicle will wait and re-request the MISSION_ITEM_INT messages with limited time and timeout
        After sending the last mission item, vehicle will send MISSION_ACK message

            https://mavlink.io/en/messages/common.html#MISSION_WRITE_PARTIAL_LIST
            https://mavlink.io/en/messages/common.html#MISSION_REQUEST
            https://mavlink.io/en/messages/common.html#MISSION_ITEM_INT
            https://mavlink.io/en/messages/common.html#MISSION_ACK

        '''

        # Create MAVLink waypoint loader
        self.wploader = []
        for i in range(startindx, endindx):
            self.addwaypoint(i, wp)

        # create mission write partial list message
        message = dialect.MAVLink_mission_write_partial_list_message(target_system=self.droneconnection.target_system,
                                                             target_component=self.droneconnection.target_component,
                                                             start_index=startindx,
                                                             end_index=endindx,
                                                             mission_type=dialect.MAV_MISSION_TYPE_MISSION)
        
        # send mission write partial list message to the vehicle
        self.droneconnection.mav.send(message)

        for i in range(len(self.wploader)):
            ack = self.que["missionreq"].get()
            print("printing the response ", ack)
            print("waypoint  is", self.wploader[ack.seq])
            self.droneconnection.mav.send(self.wploader[ack.seq])
            print("uploaded the wavepoints to the pilot" )
        msg = self.que["missionack"].get()
        print("printing the response ", msg)
        if msg["mission_type"] == dialect.MAV_MISSION_TYPE_MISSION and \
                msg["type"] == dialect.MAV_MISSION_ACCEPTED:
            # break the loop since the upload is successful
            print("Mission upload is successful")

    def read_qgc_mission(self, mission_file: str) -> Dict:
        """
        Read a mission file from QGroundControl.
        Args:
            mission_file (str): The path to the mission file.
        Returns:
            dict: A dictionary containing the mission details, or empty dict if file not found.
        """
        try:
            with open(mission_file, 'r') as file:
                mission = json.load(file)
        except FileNotFoundError:
            print(f"Mission file {mission_file} not found.")
            return {}
        return mission
        
    def getMissionName(self, seq):
        return self.dronestate.waypoints[seq]["waypointname"]


   