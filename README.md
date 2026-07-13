To launch SITL
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
(–console to show mavproxy console, –map to have the copter on map)

to start gazebo
gz sim -v4 -r iris_runway.sdf


pip install pyclean
pyclean --verbose .
 pip install geopy==2.3.0
 pip install Flask


https://github.com/21485619/pyspar/blob/master/mavlink_manager.py#L37
https://www.colorado.edu/recuv/2015/05/25/mavlink-protocol-waypoints
https://mavlink.io/en/messages/common.html#MAV_MISSION_RESULT

messages:
https://github.com/ArduPilot/pymavlink/blob/master/tools/mavlink_messages_size.py
https://github.com/mustafa-gokce/ardupilot-software-development/blob/main/pymavlink/vehicle-connection.py

