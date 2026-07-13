from pymavlink import mavutil
import time

class PreFlightCheck():
    def __init__(self, droneconnection: mavutil.mavlink_connection):
        self.verbose = True
        self.droneconnection = droneconnection
        return None
    
    def wait_gps_fix(self):
        self.droneconnection.wait_gps_fix()
        return True
    
    def calibrateLevel(self):
        self.droneconnection.calibrate_level()
        return True
    
    def calibratePressure(self):
        self.droneconnection.calibrate_pressure()
        return True

    def wait_ekf_happy(self, require_absolute=True):
        """Wait for EKF to be happy"""
        
        # all of these must be set for arming to happen:
        required_value = (mavutil.mavlink.EKF_ATTITUDE |
                          mavutil.mavlink.ESTIMATOR_VELOCITY_HORIZ |
                          mavutil.mavlink.ESTIMATOR_VELOCITY_VERT |
                          mavutil.mavlink.ESTIMATOR_POS_HORIZ_REL |
                          mavutil.mavlink.ESTIMATOR_PRED_POS_HORIZ_REL)
        # none of these bits must be set for arming to happen:
        error_bits = (mavutil.mavlink.ESTIMATOR_CONST_POS_MODE |
                      mavutil.mavlink.ESTIMATOR_ACCEL_ERROR)
        if require_absolute:
            required_value |= (mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS |
                               mavutil.mavlink.ESTIMATOR_POS_VERT_ABS |
                               mavutil.mavlink.ESTIMATOR_PRED_POS_HORIZ_ABS)
            error_bits |= mavutil.mavlink.ESTIMATOR_GPS_GLITCH
        
        msg = self.droneconnection.recv_match(type='EKF_STATUS_REPORT', blocking=True)
        ekf_flags = msg.flags

        if ekf_flags & error_bits:
            return False

        if (ekf_flags & required_value) != required_value:
            return False

        return True
    
    def checkBatteryLevel(self):
        msg = self.droneconnection.recv_match(type='BATTERY_STATUS', blocking=True)
        return msg.battery_remaining
            
    def preFlightCheck(self):
        if (self.checkBatteryLevel() < 50):
            print("Not sufficient battery to operate the drone")
            return False

        if self.wait_ekf_happy() is False:
            return False
        
        self.wait_gps_fix()
        self.calibrateLevel()
        self.calibratePressure()
        
        return True

    def wait_gps_sys_status_not_present_or_enabled_and_healthy(self, timeout=30):
        print("Waiting for GPS health")
        tstart = time.time()
        while True:
            now = time.time()
            if now - tstart > timeout:
                print("GPS status bits did not become good")
            m = self.droneconnection.recv_match(type='SYS_STATUS', blocking=True, timeout=1)
            if m is None:
                continue
            if (not (m.onboard_control_sensors_present & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS)):
                self.progress("GPS not present")
                if now > 20:
                    # it's had long enough to be detected....
                    return
                continue
            if (not (m.onboard_control_sensors_enabled & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS)):
                self.progress("GPS not enabled")
                continue
            if (not (m.onboard_control_sensors_health & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS)):
                self.progress("GPS not healthy")
                continue
            print("GPS healthy after %f/%f seconds" %((now - tstart), timeout))
            return
