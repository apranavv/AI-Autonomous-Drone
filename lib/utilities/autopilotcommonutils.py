from pymavlink import mavutil
import time
import os
import sys

utilities_path = os.path.dirname(os.path.abspath(__file__))
sys.path.append(utilities_path)

from pymavlink import mavutil


def get_autopilot_info(connection: mavutil.mavlink_connection, que, sysid: int = 1):
        """
        Get the autopilot information for the MAVLink connection.

        Args:
            connection (mavutil.mavlink_connection): The MAVLink connection.
            sysid (int, optional): System ID to search for. Defaults to 1.

        Returns:
            dict: A dictionary containing autopilot info. 
                Includes "autopilot", "type", and "version".
        """
        # Initialize dictionary to hold autopilot info
        autopilot_info = {"autopilot": "", "type": "", "version": ""}
        # Receive 'HEARTBEAT' message from MAVLink connection
        msg = wait_for_heartbeat(connection, que, sysid)
        # If no message received, return empty autopilot_info
        if not msg:
            return autopilot_info
        
        # Get autopilot type and MAV type from message and add to autopilot_info
        autopilot = mavutil.mavlink.enums['MAV_AUTOPILOT'][msg.autopilot].name.replace("MAV_AUTOPILOT_", "").lower()
        autopilot_info["autopilot"] = autopilot
        autopilot_info["type"] = mavutil.mavlink.enums['MAV_TYPE'][msg.type].name.replace("MAV_TYPE_", "").lower()

        # If autopilot type is ArduPilot Mega, request autopilot version and add to autopilot_info. I don't think this is implemented for PX4.
        if autopilot_info["autopilot"] == "ardupilotmega":
            msg = request_autopilot_version(connection)
            if msg:
                autopilot_info["version"] = get_fc_version_from_msg(msg)

        # Return the autopilot information
        return autopilot_info

def wait_for_heartbeat(connection: mavutil.mavlink_connection, que, sysid: int = 1, timeout=3):
    """
    Waits for a HEARTBEAT message from the given sysid
    
    Arguments:
    connection -- pymavlink connection object
    sysid      -- system id to search for
    timeout    -- time to wait for the message in seconds
    
    Returns:
    The HEARTBEAT message or None if timeout is reached
    """
    start_time = time.time()
    while time.time() - start_time < timeout:
        msg =  que["heartbeat"].get()
        if msg.get_srcSystem() == sysid:
            return msg
    return None

def request_autopilot_version(connection):
    """Request and return an AUTOPILOT_VERSION message from a mavlink connection"""
    connection.mav.send(mavutil.mavlink.MAVLink_autopilot_version_request_message(
        connection.target_system, connection.target_component))
    return connection.recv_match(type='AUTOPILOT_VERSION', blocking=True, timeout=3)


def get_fc_version_from_msg(msg):
    """Extract and return the flight controller version from an AUTOPILOT_VERSION message"""
    major = str(msg.flight_sw_version >> 24)
    sub = str(msg.flight_sw_version >> 16 & 0xFF)
    rev = str(msg.flight_sw_version >> 8 & 0xFF)
    return f"{major}.{sub}.{rev}"


def poll_message(droneconnection: mavutil.mavlink_connection, message_id, que, timeout=4, quiet=False, target_sysid=None, target_compid=None):
        mav = droneconnection
        if isinstance(message_id, str):
            message_id = eval("mavutil.mavlink.MAVLINK_MSG_ID_%s" % message_id)
        tstart_init = time.time() # required for timeout in run_cmd_get_ack to work
        send_poll_message(mav, message_id, quiet=quiet, mav=mav, target_sysid=target_sysid, target_compid=target_compid)
        run_cmd_get_ack(
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            mavutil.mavlink.MAV_RESULT_ACCEPTED,
            timeout,
            que,
            quiet=quiet,
            mav=mav,            
        )
        while True:
            if tstart_init - time.time() > timeout:
                print("Did not receive polled message")
            m = mav.recv_match(blocking=True,
                               timeout=0.1)
            if m is None:
                continue
            if m.id != message_id:
                continue
            if (m.get_srcSystem() != target_sysid or
                    m.get_srcComponent() != target_compid):
                continue
            return m

def send_poll_message(droneconnection: mavutil.mavlink_connection, message_id, target_sysid=None, target_compid=None, quiet=False, mav=None):
    if mav is None:
        mav = droneconnection
    if isinstance(message_id, str):
        message_id = eval("mavutil.mavlink.MAVLINK_MSG_ID_%s" % message_id)
    send_cmd(
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
        p1=message_id,
        target_sysid=target_sysid,
        target_compid=target_compid,
        quiet=quiet,
        mav=mav,
    )
    
def send_cmd(command,
                p1=0,
                p2=0,
                p3=0,
                p4=0,
                p5=0,
                p6=0,
                p7=0,
                target_sysid=None,
                target_compid=None,
                mav=None,
                quiet=False,
                ):
    """Send a MAVLink command long."""
    mav.mav.command_long_send(target_sysid,
                                target_compid,
                                command,
                                1,  # confirmation
                                p1,
                                p2,
                                p3,
                                p4,
                                p5,
                                p6,
                                p7)

def run_cmd_get_ack(command, want_result, timeout, que, quiet=False, mav=None, ignore_in_progress=None):
    while True:
            response = que["commandhandler"].get()
            print("Checking for polling command ", mavutil.mavlink.enums["MAV_CMD"][response.command].name)
            print("Checking for polling results ", mavutil.mavlink.enums["MAV_RESULT"][response.result].name)
            if response and response.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION and response.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Preflight Calibration Failed")
                continue
            if response and response.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION and response.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("Preflight Calibration Failed")
                break
    return True

def run_cmd(command,
            p1=0,
            p2=0,
            p3=0,
            p4=0,
            p5=0,
            p6=0,
            p7=0,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
            target_sysid=None,
            target_compid=None,
            timeout=10,
            quiet=False,
            mav=None):
    send_cmd(
        command,
        p1,
        p2,
        p3,
        p4,
        p5,
        p6,
        p7,
        target_sysid=target_sysid,
        target_compid=target_compid,
        mav=mav,
        quiet=quiet,
    )
    run_cmd_get_ack(command, want_result, timeout, quiet=quiet, mav=mav)