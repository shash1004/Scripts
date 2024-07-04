from dronekit import connect, VehicleMode
from pymavlink import mavutil
import math
import time

# Function to calculate distance between two GPS coordinates
def distance_between_points(loc1, loc2):
    dlat = loc2.lat - loc1.lat
    dlon = loc2.lon - loc1.lon
    return math.sqrt(dlat**2 + dlon**2) * 111111

# Connect to the vehicle
vehicle = connect('127.0.0.1:14550', baud=921600, wait_ready=True)

# Arm the vehicle
print("Arming motors...")
vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True
while not vehicle.armed:
    time.sleep(1)
print("Motors armed.")

# Take off to 5m altitude
print("Taking off to 5m altitude...")
vehicle.simple_takeoff(5)
while True:
    altitude = vehicle.location.global_relative_frame.alt
    if altitude >= 5 * 0.95:  # Within 5% of target altitude
        print("Reached target altitude")
        break
    time.sleep(1)

# Yaw left by 90 degrees
print("Yawing left by 90 degrees...")
yaw_heading = math.radians(90)
msg = vehicle.message_factory.command_long_encode(
    0, 0,  # target system, target component
    mavutil.mavlink.MAV_CMD_CONDITION_YAW,  # command
    0,  # confirmation
    yaw_heading,  # param 1 (yaw in radians)
    0,  # param 2 (yaw speed)
    -1,  # param 3 (relative)
    1,  # param 4 (0 = absolute angle, 1 = relative angle)
    0, 0, 0)  # param 5-7 not used
vehicle.send_mavlink(msg)

# Wait for the vehicle to yaw
time.sleep(3)  # Adjust this time according to your drone's yaw rate

# Move forward for 2m
print("Moving forward for 2m...")
target_location = vehicle.location.global_relative_frame
target_location.lon -= 2 / (111111 * 0.95)
vehicle.simple_goto(target_location)

# Wait for the vehicle to reach the target position
while True:
    distance = distance_between_points(vehicle.location.global_relative_frame, target_location)
    if distance <= 0.5:  # Within 0.5m of target
        print("Reached target position")
        break
    time.sleep(1)

# Yaw right by 90 degrees
print("Yawing right by 90 degrees...")
yaw_heading = math.radians(-90)
msg = vehicle.message_factory.command_long_encode(
    0, 0,  # target system, target component
    mavutil.mavlink.MAV_CMD_CONDITION_YAW,  # command
    0,  # confirmation
    yaw_heading,  # param 1 (yaw in radians)
    0,  # param 2 (yaw speed)
    -1,  # param 3 (relative)
    1,  # param 4 (0 = absolute angle, 1 = relative angle)
    0, 0, 0)  # param 5-7 not used
vehicle.send_mavlink(msg)

# Wait for the vehicle to yaw
time.sleep(3)  # Adjust this time according to your drone's yaw rate

# Move forward for 3m
print("Moving forward for 3m...")
target_location.lat += 3 / (111111 * 0.95)
vehicle.simple_goto(target_location)

# Wait for the vehicle to reach the target position
while True:
    distance = distance_between_points(vehicle.location.global_relative_frame, target_location)
    if distance <= 0.5:  # Within 0.5m of target
        print("Reached target position")
        break
    time.sleep(1)

# Yaw right by 90 degrees
print("Yawing right by 90 degrees...")
yaw_heading = math.radians(-90)
msg = vehicle.message_factory.command_long_encode(
    0, 0,  # target system, target component
    mavutil.mavlink.MAV_CMD_CONDITION_YAW,  # command
    0,  # confirmation
    yaw_heading,  # param 1 (yaw in radians)
    0,  # param 2 (yaw speed)
    -1,  # param 3 (relative)
    1,  # param 4 (0 = absolute angle, 1 = relative angle)
    0, 0, 0)  # param 5-7 not used
vehicle.send_mavlink(msg)

# Wait for the vehicle to yaw
time.sleep(3)  # Adjust this time according to your drone's yaw rate

# Move forward for 5m in the opposite direction
print("Moving forward for 5m...")
target_location.lon += 5 / (111111 * 0.95)
vehicle.simple_goto(target_location)

time.sleep(3)

# Switch to RTL mode
print("Switching to RTL mode...")
vehicle.mode = VehicleMode("RTL")

# Wait for the vehicle to return to launch
while vehicle.mode.name != "RTL":
    time.sleep(1)
print("Returning to launch...")

# Wait for the vehicle to disarm
while vehicle.armed:
    time.sleep(1)
print("Vehicle disarmed.")

# Close vehicle object before exiting script
vehicle.close()

# Exit the script
exit()

