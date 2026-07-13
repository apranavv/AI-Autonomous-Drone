import sqlite3
import os
import time
from lib.utilities.droneobject import droneState
import requests
import json

class wayPointManager():
    def __init__(self, dronestate: droneState):
        self.droneconnection = dronestate.connection
        self.processing = True
        self.dronestate = dronestate
        self.mission_file = os.path.join(os.path.dirname(__file__), '..', "models", "waypoints.sqlite3")
        self.create_or_recreate_database()
        self.waypoints = {1: {"autocontinue": 1, "command": 16, "lat": -35.36273929, "lon": 149.1651582, "alt" : 10.0, "wpname": "first"}, # autocontinue, command, lat, lon, altitude
                          2: {"autocontinue": 1, "command": 16, "lat": -35.36267574, "lon": 149.16605724, "alt" : 10.0, "wpname": "second"},
                           3: {"autocontinue": 1, "command": 16, "lat": -35.36273929, "lon": 149.16605724, "alt" : 10.0, "wpname": "third"}}

        self.homeposition = {0: {"autocontinue": 1, "command": 16, "lat": -35.3632621, "lon": 149.1652373, "alt" : 583.9, "wpname": "homeposition"}}


    def execute(self):
        while self.processing:
            '''
            print("Quering for Waypoints from server")
            '''
            time.sleep(10)
   

    def drone_wp_fetch(self):
        last_wpkey = list(self.dronestate.waypoints.keys())[-1]
        result = self.get_waypoints(self.dronestate.waypoints(last_wpkey)["waypointname"])
        if result:
            lat, long, alt, command, wpname, autocontinue = result
            print(f"Latitude: {lat}, Longitude: {long}, Altitude: {alt}, Command: {command}")


    def get_waypoints(self):
        # Define the API endpoint
        seq = 1
        url = f'http://localhost:5000/api/location/{seq}' 

        try:
            # Send a GET request to the API
            response = requests.get(url)

            # Check if the request was successful
            if response.status_code == 200:
                # Parse the JSON response
                data = response.json()
                lat = data.get('lat')
                long = data.get('lon')
                alt = data.get('alt')
                command = data.get('command')
                wpname = data.get('wpname')
                autocontinue = data.get('autocontinue')

                try:
                    # Extract the required fields
                    '''
                    json_string = 
                    {
                    "wpvalues": [
                        {
                        "first": {
                            "lat": -123,
                            "lon": 49
                        }
                        }
                    ],
                    "boolean": true,
                    "type": "wp",
                    "subtype": "homeposition",
                    "number": 123,
                    "object": {
                        "a": "b",
                        "c": "d"
                    },
                    "string": "Hello World"
                    }
                    '''
                    data_dict = json.loads(response.json())
                    # Print the values of the dictionary

                    for key, value in data_dict.items():
                        print(f"{key}: {value}")
                except json.JSONDecodeError:
                    print("Invalid JSON string provided.")
            else:
                print(f"Error: Received status code {response.status_code}")
                return None
        except requests.exceptions.RequestException as e:
            print(f"An error occurred: {e}")
            return None

    def drone_sys_Altitude(self):
        # Example position data
        status_response = self.send_altitude(self.dronestate.altitude)
        if status_response:
            print(f"Status Response: {status_response}")

    def send_altitude(self, alt):
        url = 'http://localhost:5000/api/altitude' 

        # Create the payload with the position data
        payload = {
            'alt': alt
        }

        try:
            # Send a POST request to the API
            response = requests.post(url, json=payload)

            # Check if the request was successful
            if response.status_code == 200:
                # Parse the JSON response
                data = response.json()
                # Extract the status from the response
                status = data.get('status')
                return status
            else:
                print(f"Error: Received status code {response.status_code}")
                return None
        except requests.exceptions.RequestException as e:
            print(f"An error occurred: {e}")
            return None

    def drone_sys_Speed(self):
        status_response = self.send_speed(self.dronestate.groundspeed)
        if status_response:
            print(f"Status Response: {status_response}")

    def send_altitude(self, speed):
        # Define the API endpoint
        url = 'http://localhost:5000/api/speed' 

        # Create the payload with the position data
        payload = {
            'speed': speed
        }

        try:
            # Send a POST request to the API
            response = requests.post(url, json=payload)

            # Check if the request was successful
            if response.status_code == 200:
                # Parse the JSON response
                data = response.json()
                # Extract the status from the response
                status = data.get('status')
                return status
            else:
                print(f"Error: Received status code {response.status_code}")
                return None
        except requests.exceptions.RequestException as e:
            print(f"An error occurred: {e}")
            return None


    def drone_sys_position(self):
        # Example position data
        status_response = self.send_position_data(self.dronestate.currentLocation["latitude"], 
                                                  self.dronestate.currentLocation["longitude"], 
                                                    self.dronestate.currentLocation["altitude"])
        if status_response:
            print(f"Status Response: {status_response}")

    def send_position_data(self, lat, long, alt):
        # Define the API endpoint
        url = 'http://localhost:5000/api/position'  # Adjust the URL as needed

        # Create the payload with the position data
        payload = {
            'lat': lat,
            'long': long,
            'alt': alt
        }

        try:
            # Send a POST request to the API
            response = requests.post(url, json=payload)

            # Check if the request was successful
            if response.status_code == 200:
                # Parse the JSON response
                data = response.json()
                # Extract the status from the response
                status = data.get('status')
                return status
            else:
                print(f"Error: Received status code {response.status_code}")
                return None
        except requests.exceptions.RequestException as e:
            print(f"An error occurred: {e}")
            return None

    def create_or_recreate_database(self):
        try:
            # Delete any pre-existing database from the filesystem
            if (os.path.exists(self.mission_file)):
                os.remove(self.mission_file)
            # Create a new database
            db_conn = sqlite3.connect(self.mission_file)
            db_cursor = db_conn.cursor()
            db_cursor.execute('CREATE TABLE waypoints(id INTEGER, latitude REAL, longitude REAL, altitude REAL, command REAL, autoContinue TEXT, wpname TEXT)')
            print("Database created and Successfully Connected to SQLite")
        except sqlite3.Error as error:
            print("Error while connecting to sqlite", error)
        finally:
            if db_conn:
                db_conn.close()
                print("sqlite connection is closed")

    def db_insert_default_values(self):
        self.db_insert_waypoints(self.homeposition)
        self.db_insert_waypoints(self.waypoints)


    def db_insert_waypoints(self, wp):
        try:
            # Connect with database
            db_conn = sqlite3.connect(self.mission_file)
            db_cursor = db_conn.cursor()
            db_cursor.execute('DELETE FROM waypoints')
            db_conn.commit()
            # Store current values
            for key, value in wp.items():
                db_cursor.execute('''INSERT INTO waypoints(id, latitude, longitude, altitude, command, autocontinue, wpname)
                    VALUES(?,?,?,?,?,?,?)''', (key, value["lat"], value["lon"], value["alt"],                                                
                                               value["command"], value["autocontinue"], value["wpname"]))
            db_conn.commit()
        except sqlite3.Error as error:
            print("Failed to insert reocord into a sqlite table", error)
        finally:
            if db_conn:
                db_conn.close()
                print("sqlite connection is closed")


    def db_read_waypoints(self, seq):
        try:
            db_conn = sqlite3.connect(self.mission_file)
            db_cursor = db_conn.cursor()
            db_cursor.execute('SELECT id, latitude, longitude, altitude, command, autocontinue, wpname FROM waypoints where id = ?', (seq,))
            all_waypoint_rows = db_cursor.fetchone()
            return all_waypoint_rows                        
            #sql_delete_query = """DELETE from waypoints where id = ?"""
            #db_cursor.execute(sql_delete_query, (id,))
            #db_conn.commit()
        except sqlite3.Error as error:
            print("Failed to read single reocord from a sqlite table", error)
        finally:
            if db_conn:
                db_conn.close()
                print("sqlite connection is closed")

    
