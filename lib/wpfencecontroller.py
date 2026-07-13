import time
import pymavlink.mavutil as utility
import pymavlink.dialects.v20.all as dialect
from pymavlink import mavutil
import time
from lib.utilities.droneobject import droneState

class wayPointFenceController():

    def __init__(self, dronestate: droneState, que):
        self.droneconnection = dronestate.connection
        self.dronestate=dronestate
        self.que = que
        # introduce FENCE_TOTAL and FENCE_ACTION as byte array and do not use parameter index
        self.FENCE_TOTAL = "FENCE_TOTAL".encode(encoding="utf-8")
        self.FENCE_ACTION = "FENCE_ACTION".encode(encoding="utf8")
        self.PARAM_INDEX = -1
        self.fence_action_original = -1
        # create fence item list
        self.fence_list = [(-35.363152, 149.164795),  # 0th index: return point of this fence
                    (-35.361019, 149.161057),  # 1st index: same as the Nth index
                    (-35.360817, 149.168533),
                    (-35.365364, 149.168686),
                    (-35.365486, 149.160919),
                    (-35.363792, 149.160919),
                    (-35.363747, 149.163574),
                    (-35.362366, 149.163666),
                    (-35.362286, 149.161011),
                    (-35.361019, 149.161057)]  # Nth index: same as the 1st index
        return
    
    def execute(self):
        self.configureFence()

    def configureFence(self):
        # create PARAM_REQUEST_READ message
        message = dialect.MAVLink_param_request_read_message(target_system=self.droneconnection.target_system,
                                                     target_component=self.droneconnection.target_component,
                                                     param_id=self.FENCE_ACTION,
                                                     param_index=self.PARAM_INDEX)

        # send PARAM_REQUEST_READ message to the vehicle
        self.droneconnection.mav.send(message)

        # wait until get FENCE_ACTION
        while True:
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_ACTION":
                self.fence_action_original = int(msg.param_value)
                break

        # run until parameter set successfully
        while True:
            # create parameter set message
            message = dialect.MAVLink_param_set_message(target_system=self.droneconnection.target_system,
                                                target_component=self.droneconnection.target_component,
                                                param_id=self.FENCE_ACTION,
                                                param_value=dialect.FENCE_ACTION_NONE,
                                                param_type=dialect.MAV_PARAM_TYPE_REAL32)
            self.droneconnection.mav.send(message)
        
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_ACTION":
                # make sure that parameter value reset successfully
                if int(msg.param_value) == dialect.FENCE_ACTION_NONE:
                    print("FENCE_ACTION reset to 0 successfully")
                    break

        # run until parameter reset successfully
        while True:
            # create parameter reset message
            message = dialect.MAVLink_param_set_message(target_system=self.droneconnection.target_system,
                                                        target_component=self.droneconnection.target_component,
                                                        param_id=self.FENCE_TOTAL,
                                                        param_value=0,
                                                        param_type=dialect.MAV_PARAM_TYPE_REAL32)

            # send parameter reset message to the vehicle
            self.droneconnection.mav.send(message)
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_TOTAL":
                # make sure that parameter value set successfully
                if int(msg.param_value) == 0:
                    print("FENCE_TOTAL reset to 0 successfully")
                    break

        # run until parameter set successfully
        while True:

            # create parameter set message
            message = dialect.MAVLink_param_set_message(target_system=self.droneconnection.target_system,
                                                target_component=self.droneconnection.target_component,
                                                param_id=self.FENCE_TOTAL,
                                                param_value=len(self.fence_list),
                                                param_type=dialect.MAV_PARAM_TYPE_REAL32)

            # send parameter set message to the vehicle
            self.droneconnection.mav.send(message)
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_TOTAL":
                # make sure that parameter value set successfully
                if int(msg.param_value) == len(self.fence_list):
                    print("FENCE_TOTAL set to {0} successfully".format(len(self.fence_list)))
                    break

        # initialize fence item index counter
        idx = 0
        
        # run until all the fence items uploaded successfully
        while idx < len(self.fence_list):

            # create FENCE_POINT message
            message = dialect.MAVLink_fence_point_message(target_system=self.droneconnection.target_system,
                                                  target_component=self.droneconnection.target_component,
                                                  idx=idx,
                                                  count=len(self.fence_list),
                                                  lat=self.fence_list[idx][0],
                                                  lng=self.fence_list[idx][1])

            # send this message to vehicle
            self.droneconnection.mav.send(message)
            # create FENCE_FETCH_POINT message
            message = dialect.MAVLink_fence_fetch_point_message(target_system=self.droneconnection.target_system,
                                                        target_component=self.droneconnection.target_component,
                                                        idx=idx)

            # send this message to vehicle
            self.droneconnection.mav.send(message)
            msg = self.que["fencepoint"].get()
            # get the latitude and longitude from the fence item
            latitude = msg.lat
            longitude = msg.lng

            # check the fence point is uploaded successfully
            if latitude != 0.0 and longitude != 0:
                # increase the index of the fence item
                idx += 1
        print("All the fence items uploaded successfully")

        # run until parameter set successfully
        while True:

            # create parameter set message
            message = dialect.MAVLink_param_set_message(target_system=self.droneconnection.target_system,
                                                target_component=self.droneconnection.target_component,
                                                param_id=self.FENCE_ACTION,
                                                param_value=self.fence_action_original,
                                                param_type=dialect.MAV_PARAM_TYPE_REAL32)

            # send parameter set message to the vehicle
            self.droneconnection.mav.send(message)
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_ACTION":
                # make sure that parameter value set successfully
                if int(msg.param_value) == self.fence_action_original:
                    print("FENCE_ACTION set to original value {0} successfully".format(self.fence_action_original))
                    break
                else:
                    print("Failed to set FENCE_ACTION to original value {0} ".format(self.fence_action_original))
        self.get_fence()

    def get_fence(self):
        # create PARAM_REQUEST_READ message
        fence_count = 0
        param_request_read_message = dialect.MAVLink_param_request_read_message(target_system=self.droneconnection.target_system,
                                                                        target_component=self.droneconnection.target_component,
                                                                        param_id=self.FENCE_TOTAL,
                                                                        param_index=self.PARAM_INDEX)

        # send PARAM_REQUEST_READ message to vehicle
        self.droneconnection.mav.send(param_request_read_message)

        # receive PARAM_VALUE message until get FENCE_TOTAL value
        while True:
            msg = self.que["paramvalue"].get()
            if msg and msg.param_id == "FENCE_TOTAL":
                    fence_count = int(msg.param_value)
                    print("Total fence item count: ", fence_count)
                    break
        
        # create fence item list
        fence_list = []

        # create for loop to get the fence items
        for idx in range(fence_count):

            # create FENCE_FETCH_POINT message
            message = dialect.MAVLink_fence_fetch_point_message(target_system=self.droneconnection.target_system,
                                                                target_component=self.droneconnection.target_component,
                                                                idx=idx)

            # send this message to vehicle
            self.droneconnection.mav.send(message)

            msg = self.que["fencepoint"].get()
            # append the fence point to the list
            fence_list.append((msg.lat, msg.lng))

        for fence_item in fence_list:
            print("Latitude:", fence_item[0], "Longitude:", fence_item[1])
