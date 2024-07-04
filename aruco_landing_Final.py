import time
import socket
import math
import argparse

from dronekit import connect,VehicleMode,LocationGlobalRelative,APIException
from pymavlink import mavutil

import cv2
import cv2.aruco as aruco
import numpy as np

aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_100) 
parameters = aruco.DetectorParameters_create()

takeoff_height = 5 #m
marker_size = 20

##Camera
horizontal_res = 640
vertical_res = 480
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)

horizontal_fov = 53.5 * (math.pi / 180 )  ##Pi  cam V1: 53.5   V2: 62.2
vertical_fov = 41.41 * (math.pi / 180)    ##Pi  cam V1: 41.41  V2: 48.8


cameraMatrix   = np.array([[2.37528546e+03, 0.00000000e+00, 1.20185910e+03],
                         [0.00000000e+00, 2.37016476e+03, 1.00334662e+03],
                         [0.00000000e+00, 0.00000000e+00, 1.00000000e+00]])
cameraDistortion   = np.array([0.09871162, -0.56082105, -0.00331366, -0.01650182,  0.52942413])

##Counters and script triggers
found_count=0
notfound_count=0

first_run=0         #Used to set initial time of function to determine FPS
start_time=0

#FUNCTIONS

def connectMyCopter():

	vehicle = connect('127.0.0.1:14550', baud=921600, wait_ready=True)
	return vehicle

def arm_and_takeoff(aTargetAltitude):

    print("Basic pre-arm checks")
    # Don't let the user try to arm until autopilot is ready
    while not vehicle.is_armable:
      print(" Waiting for vehicle to initialise...")
      time.sleep(1)

    print("Arming motors")
    # Copter should arm in GUIDED mode
    vehicle.mode    = VehicleMode("GUIDED")
    vehicle.armed   = True

    while not vehicle.armed:
      print(" Waiting for arming...")
      time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(aTargetAltitude) # Take off to target altitude

    # Check that vehicle has reached takeoff altitude
    while True:
       print(" Altitude: ", vehicle.location.global_relative_frame.alt)
       #Break and return from function just below target altitude.
       if vehicle.location.global_relative_frame.alt>=aTargetAltitude*0.95:
         print("Reached target altitude")
         break
       time.sleep(1)

    return None

def send_land_message(x,y):
    msg = vehicle.message_factory.landing_target_encode(
        0,
        0,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        -x,
        -y,
        0,
        0,
        0,)
    vehicle.send_mavlink(msg)
    vehicle.flush()

def lander():
    global first_run, notfound_count, found_count, marker_size, start_time
    if first_run == 0:
        print("Landing Begins!!")
        first_run = 1
        start_time = time.time()

    id_found = False
    ret, frame = cap.read()
    gray_img = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ids = ''
    corners, ids, rejected = aruco.detectMarkers(image=gray_img, dictionary=aruco_dict, parameters=parameters)   
    cv2.imshow('frame', frame) 
    cv2.waitKey(1) & 0xFF == ord('q')                   
    if vehicle.mode != 'LAND':
        vehicle.mode = VehicleMode("LAND")
        while vehicle.mode != 'LAND':
            print('WAITING FOR DRONE TO ENTER LAND MODE')
            time.sleep(1)

    if ids is not None and len(ids) > 0:
        max_id = max(ids)
        max_id_index = ids.tolist().index(max_id)

        corners_single = [corners[max_id_index]]
        corners_single_np = np.asarray(corners_single)

        ret = aruco.estimatePoseSingleMarkers(corners_single, marker_size, cameraMatrix=cameraMatrix,
                                               distCoeffs=cameraDistortion)
        (rvec, tvec) = (ret[0][0, 0, :], ret[1][0, 0, :])
        x = '{:.2f}'.format(tvec[0])
        y = '{:.2f}'.format(tvec[1])
        z = '{:.2f}'.format(tvec[2])

        y_sum = 0
        x_sum = 0

        x_sum = corners_single_np[0][0][0][0] + corners_single_np[0][0][1][0] + corners_single_np[0][0][2][0] + \
                corners_single_np[0][0][3][0]
        y_sum = corners_single_np[0][0][0][1] + corners_single_np[0][0][1][1] + corners_single_np[0][0][2][1] + \
                corners_single_np[0][0][3][1]

        x_avg = x_sum * .25
        y_avg = y_sum * .25

        x_ang = (x_avg - horizontal_res * .5) * (horizontal_fov / horizontal_res)
        y_ang = (y_avg - vertical_res * .5) * (vertical_fov / vertical_res)

        if vehicle.mode != 'LAND':
            vehicle.mode = VehicleMode('LAND')
            while vehicle.mode != 'LAND':
                time.sleep(1)
            print("------------------------")
            print("Vehicle now in LAND mode")
            print("------------------------")
            send_land_message(x_ang, y_ang)
        else:
            send_land_message(x_ang, y_ang)
            pass
        print("ID Found: ", max_id)
        print("X CENTER PIXEL: " + str(x_avg) + " Y CENTER PIXEL: " + str(y_avg))
        print("FOUND COUNT: " + str(found_count) + " NOTFOUND COUNT: " + str(notfound_count))
        print("MARKER POSITION: x=" + x + " y= " + y + " z=" + z)
        id_found = True
        print("")
    else:
        notfound_count = notfound_count + 1

    if not id_found:
        notfound_count = notfound_count + 1

#MAIN
vehicle = connectMyCopter()

#PARAMETERS TO ENABLE PRECISION LANDING
vehicle.parameters['PLND_ENABLED'] = 1
vehicle.parameters['PLND_TYPE'] = 1
vehicle.parameters['PLND_EST_TYPE'] = 0
vehicle.parameters['LAND_SPEED'] = 20  
vehicle.parameters['RNGFND1_TYPE'] = 1

arm_and_takeoff(takeoff_height)

while vehicle.armed==True:
    lander()

time.sleep(1)
