import olympe
import argparse
import os
import csv
import math
import time
import logging
import queue
import shlex
import subprocess
import tempfile
import threading
import pprint

import olympe.log
from olympe.messages.ardrone3.PilotingSettingsState import MaxTiltChanged
from olympe.messages.ardrone3.Piloting import TakeOff, Landing, moveBy
from olympe.messages.ardrone3.PilotingSettings import MaxTilt

from olympe.controller import Disconnected
from olympe.messages.common.Common import Reboot
from olympe.messages import mission
from olympe.messages.camera import start_recording, stop_recording
from olympe.messages import gimbal
from olympe.enums.ardrone3.PilotingState import FlyingStateChanged_State
from olympe.messages.ardrone3.GPSSettingsState import GPSFixStateChanged
from olympe.messages.camera2.Command import GetState
from olympe.messages.ardrone3.PilotingState import (
    PositionChanged,
    AlertStateChanged,
    FlyingStateChanged,
    NavigateHomeStateChanged,
    SpeedChanged,
    AttitudeChanged,
    AltitudeAboveGroundChanged,
)

from olympe.video.renderer import PdrawRenderer
from olympe.video.pdraw import Pdraw, PdrawState
from olympe.messages.onboard_tracker import start_tracking_engine
from olympe.video import HudType
from olympe_deps import PDRAW_GLES2HUD_TYPE_PILOTING


#DRONE_RTSP_PORT = 554

DRONE_IP = os.environ.get("DRONE_IP","10.202.0.1")
DRONE_RTSP_PORT = os.environ.get("DRONE_RTSP_PORT")

HELLO_MISSION_URL = os.environ.get("HELLO_MISSION_URL", "com.parrot.missions.samples.hello.tar.gz")
olympe.log.update_config({"loggers": {"olympe": {"level": "INFO"}}})
#olympe.log.update_config({"loggers": {"olympe": {"level": "WARNING"}}})
logger = logging.getLogger("olympe")

def print_event(event):
        # Here we're just serializing an event object and truncate the result if necessary
        # before printing it.
        if isinstance(event, olympe.ArsdkMessageEvent):
            max_args_size = 60
            args = str(event.args)
            args = (args[: max_args_size - 3] + "...") if len(args) > max_args_size else args
            print(f"{event.message.fullName}({args})")
        else:
            print(str(event))


# This is the simplest event listener. It just exposes one
# method that matches every event message and prints it.
class EveryEventListener(olympe.EventListener):
    @olympe.listen_event()
    def onAnyEvent(self, event, scheduler):
        print_event(event)

# olympe.EventListener implements the visitor pattern.
# You should use the `olympe.listen_event` decorator to
# select the type(s) of events associated with each method
class FlightListener(olympe.EventListener):

    # This set a default queue size for every listener method
    default_queue_size = 100

    def __init__(self, *args, **kwds):
        super().__init__(*args, **kwds)
        self.takeoff_count = 0

    @olympe.listen_event(PositionChanged(_policy="wait"))
    def onPositionChanged(self, event, scheduler):
        print(
            "latitude = {latitude} longitude = {longitude} altitude = {altitude}".format(
                **event.args
            )
        )

    @olympe.listen_event(AttitudeChanged(_policy="wait"))
    def onAttitudeChanged(self, event, scheduler):
        print("roll = {roll} pitch = {pitch} yaw = {yaw}".format(**event.args))

    @olympe.listen_event(AltitudeAboveGroundChanged(_policy="wait"))
    def onAltitudeAboveGroundChanged(self, event, scheduler):
        print("height above ground = {altitude}".format(**event.args))

    @olympe.listen_event(SpeedChanged(_policy="wait"))
    def onSpeedChanged(self, event, scheduler):
        print("speedXYZ = ({speedX}, {speedY}, {speedZ})".format(**event.args))

    # You can also handle multiple message types with the same method
    @olympe.listen_event(
        FlyingStateChanged(_policy="wait")
        | AlertStateChanged(_policy="wait")
        | NavigateHomeStateChanged(_policy="wait")
    )
    def onStateChanged(self, event, scheduler):
        # Here, since every "*StateChanged" message has a `state` argument
        # we can handle them uniformly to print the current associated state
        print("{} = {}".format(event.message.name, event.args["state"]))

    # You can also monitor a sequence of event using the complete Olympe DSL syntax.
    # Command expectations here won't send any message
    @olympe.listen_event(
        FlyingStateChanged(state="landed")
        >> TakeOff()
    )
    def onTakeOff(self, event, scheduler):
        # This method will be called once for each completed sequence of event
        # FlyingStateChanged: takeoff command >> takingoff -> hovering
        print("The drone has taken off!")
        self.takeoff_count += 1

    # Command message don't take implicit `None` parameters so every argument
    # should be provided
    @olympe.listen_event(moveBy(dX=None, dY=None, dZ=None, dPsi=None))
    def onMoveBy(self, event, scheduler):
        # This is called when the `moveByEnd` event (the `moveBy` command
        # expectation) is received
        print("moveByEnd({dX}, {dY}, {dZ}, {dPsi})".format(**event.args))

    @olympe.listen_event(GetState.as_event(_policy="wait"))
    def onCamera2GetState(self, event, scheduler):
        print(f"onCamera2GetState {event}")

    # The `default` listener method is only called when no other method
    # matched the event message The `olympe.listen_event` decorator usage
    # is optional for the default method, but you can use it to further
    # restrict the event messages handled by this method or to limit the
    # maximum size of it associated event queue (remember that the oldest
    # events are dropped silently when the event queue is full).
    @olympe.listen_event(queue_size=100)
    def default(self, event, scheduler):
        print_event(event)




class dronecontoller():
    def __init__(self):
        # Create the olympe.Drone object from its IP address
        self.drone = olympe.Drone(DRONE_IP)
        self.tempd = tempfile.mkdtemp(prefix="olympe_streaming_test_")
        print(f"Olympe streaming example output dir: {self.tempd}")
        self.h264_frame_stats = []
        self.h264_stats_file = open(os.path.join(self.tempd, "h264_stats.csv"), "w+")
        self.h264_stats_writer = csv.DictWriter(
            self.h264_stats_file, ["fps", "bitrate"]
        )
        self.h264_stats_writer.writeheader()
        self.frame_queue = queue.Queue()
        self.processing_thread = threading.Thread(target=self.yuv_frame_processing)
        self.renderer = None

    def start(self):
        # Connect to drone
        every_event_listener = EveryEventListener(self.drone)
        every_event_listener.subscribe()
        self.drone.connect(retry=3)
        every_event_listener.unsubscribe()
        
        if DRONE_RTSP_PORT is not None:
            self.drone.streaming.server_addr = f"{DRONE_IP}:{DRONE_RTSP_PORT}"

    def startVideo(self):
        
        # You can record the video stream from the drone if you plan to do some
        # post processing.
        self.drone.streaming.set_output_files(
            video=os.path.join(self.tempd, "streaming.mp4"),
            metadata=os.path.join(self.tempd, "streaming_metadata.json"),
        )

        # Setup your callback functions to do some live video processing
        self.drone.streaming.set_callbacks(
            raw_cb=self.yuv_frame_cb,
            h264_cb=self.h264_frame_cb,
            start_cb=self.start_cb,
            end_cb=self.end_cb,
            flush_raw_cb=self.flush_cb,
        )
        # Start video streaming
        self.drone.streaming.start()
        self.renderer = PdrawRenderer(pdraw=self.drone.streaming, hud_type=HudType.PILOTING)
        self.running = True
        self.processing_thread.start()
    
    def stop(self):
        print("Landing...")
        self.drone(Landing()).wait()
        self.drone(FlyingStateChanged(state="landed")).wait()
        print("Landed\n")
        self.drone.disconnect()

    def stopVideo(self):
        self.running = False
        self.processing_thread.join()
        if self.renderer is not None:
            self.renderer.stop()
        # Properly stop the video stream and disconnect
        assert self.drone.streaming.stop()
        self.h264_stats_file.close()

    def fly(self):
        print("Takeoff if necessary...")
        with FlightListener(self.drone) as flight_listener:
            self.drone(
                FlyingStateChanged(state="hovering", _policy="check")
                | FlyingStateChanged(state="flying", _policy="check")
                | (
                    GPSFixStateChanged(fixed=1, _timeout=10, _policy="check_wait")
                    >> (
                        TakeOff(_no_expect=True)
                        & FlyingStateChanged(
                            state="hovering", _timeout=10, _policy="check_wait"
                        )
                    )
                )
            ).wait()
            maxtilt = self.drone.get_state(MaxTiltChanged)["max"]
            self.drone(MaxTilt(maxtilt)).wait()

            for i in range(4):
                print(f"Moving by ({i + 1}/4)...")
                self.drone(moveBy(10, 0, 0, math.pi, _timeout=20)).wait().success()

    
    def yuv_frame_cb(self, yuv_frame):
        """
        This function will be called by Olympe for each decoded YUV frame.

            :type yuv_frame: olympe.VideoFrame
        """
        yuv_frame.ref()
        self.frame_queue.put_nowait(yuv_frame)

    def yuv_frame_processing(self):
        while self.running:
            try:
                yuv_frame = self.frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            # You should process your frames here and release (unref) them when you're done.
            # Don't hold a reference on your frames for too long to avoid memory leaks and/or memory
            # pool exhaustion.
            yuv_frame.unref()

    def flush_cb(self, stream):
        if stream["vdef_format"] != olympe.VDEF_I420:
            return True
        while not self.frame_queue.empty():
            self.frame_queue.get_nowait().unref()
        return True

    def start_cb(self):
        pass

    def end_cb(self):
        pass

    def h264_frame_cb(self, h264_frame):
        """
        This function will be called by Olympe for each new h264 frame.

            :type yuv_frame: olympe.VideoFrame
        """

        # Get a ctypes pointer and size for this h264 frame
        frame_pointer, frame_size = h264_frame.as_ctypes_pointer()

        # For this example we will just compute some basic video stream stats
        # (bitrate and FPS) but we could choose to resend it over an another
        # interface or to decode it with our preferred hardware decoder..

        # Compute some stats and dump them in a csv file
        info = h264_frame.info()
        frame_ts = info["ntp_raw_timestamp"]
        if not bool(info["is_sync"]):
            while len(self.h264_frame_stats) > 0:
                start_ts, _ = self.h264_frame_stats[0]
                if (start_ts + 1e6) < frame_ts:
                    self.h264_frame_stats.pop(0)
                else:
                    break
            self.h264_frame_stats.append((frame_ts, frame_size))
            h264_fps = len(self.h264_frame_stats)
            h264_bitrate = 8 * sum(map(lambda t: t[1], self.h264_frame_stats))
            self.h264_stats_writer.writerow({"fps": h264_fps, "bitrate": h264_bitrate})

    def show_yuv_frame(self, window_name, yuv_frame):
        # the VideoFrame.info() dictionary contains some useful information
        # such as the video resolution
        info = yuv_frame.info()

        height, width = (  # noqa
            info["raw"]["frame"]["info"]["height"],
            info["raw"]["frame"]["info"]["width"],
        )

        # yuv_frame.vmeta() returns a dictionary that contains additional
        # metadata from the drone (GPS coordinates, battery percentage, ...)

        # convert pdraw YUV flag to OpenCV YUV flag
        # import cv2
        # cv2_cvt_color_flag = {
        #     olympe.VDEF_I420: cv2.COLOR_YUV2BGR_I420,
        #     olympe.VDEF_NV12: cv2.COLOR_YUV2BGR_NV12,
        # }[yuv_frame.format()]

    def replay_with_vlc(self):
        # Replay this MP4 video file using VLC
        mp4_filepath = os.path.join(self.tempd, "streaming.mp4")
        subprocess.run(shlex.split(f"vlc --play-and-exit {mp4_filepath}"), check=True)
    

# class PID:

#     def __init__(self, kp, ki, kd):
#         self.kp = kp
#         self.ki = ki
#         self.kd = kd

#         self.error_total = 0
#         self.error_prev = 0

#     def compute(self, error):
#         # accumulate error
#         self.error_total += error

#         # compute control input
#         val = self.kp*error + self.ki * self.error_total + self.kd * (error - self.error_prev)
        
#         # store for previous error
#         self.error_prev = error

class Util:

    @classmethod
    def haversine(cls, coord1, coord2):
        """
        Returns the distance between two coords (lat,lon)
        """
        lat1, lon1 = coord1
        lat2, lon2 = coord2

        # convert from decimal degrees to radians
        phi_1 = np.radians(lat1)
        phi_2 = np.radians(lat2)
        del_phi = np.radians(lat2-lat1)
        del_lambda = np.radians(lon2-lon1)

        a = np.sin(del_phi/2.0)**2 + np.cos(phi_1)*np.cos(phi_2)*np.sin(del_lambda/2.0)**2
        c = 2*np.arctan2(np.sqrt(a), np.sqrt(1-a))
        R = 6371000 # Earths mean radius [m]
        d = R*c  # distance between coord1, coord2 [m]

        return d
    
    @classmethod
    def bearing(cls, coord1, coord2):
        """
        Return the (initial) bearing (or heading from coord1 to coord2) in [rads]

        """
        lat1, lon1 = coord1
        lat2, lon2 = coord2

        # convert from decimal degrees to radians
        phi_1 = np.radians(lat1)
        phi_2 = np.radians(lat2)
        del_phi = np.radians(lat2-lat1)
        del_lambda = np.radians(lon2-lon1)

        a = np.sin(del_lambda)*np.cos(phi_2)
        b = np.cos(phi_1)*np.sin(phi_2)-np.sin(phi_1)*\
            np.cos(phi_2)*np.cos(del_lambda)

        theta = np.arctan2(a, b)

        return theta

def droneControllerExecute():
    drone_contoller = dronecontoller()
    drone_contoller.start()
    drone_contoller.startVideo()
    drone_contoller.fly()
    drone_contoller.stopVideo()
    drone_contoller.stop()


if __name__ == "__main__":
    droneControllerExecute()
