#!/usr/bin/env python3

###############################################
##      Open CV and Numpy integration        ##
###############################################

import numpy as np
import cv2
from PIL import Image
import torch
import matplotlib.pyplot as plt
from ultralytics import YOLO
from ultralytics.yolo.utils.plotting import Annotator

# for file name
numero_prova = '4'

# read camera output
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc('M','J','P','G'))
if not cap.isOpened():
	print("Cannot open camera")
	exit()

# cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3) # auto mode
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_AUTO_WB, 0.0) # Disable automatic white balance
# cap.set(cv2.CAP_PROP_AUTO_WB, 1.0) # Enable automatic white balance

# cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3) # Aperture Priority mode
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1) # Manual Mode
cap.set(cv2.CAP_PROP_EXPOSURE , 150) # set exposure time [ms] range: 1-5000

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

i = 0
count = 0

while (cap.isOpened()):

    # Capture frame-by-frame
    ret, frame = cap.read()
    color_image = np.asanyarray(frame)
    i =  i + 1

    # ATTENTION : capture modified for keeping less pictures
    # take cv2.write where you want to take the picture

    # cameraMatrix= np.matrix('757.71855361 ,  0.       ,  960.20343686; 0. ,        757.71855361, 551.8997717 ;0.    ,       0.    ,       1.        ')
    # distCoeffs = np.array([9.05658589e+01 , 4.23923237e+01, -1.39592578e-04,  3.53754706e-04,
    # 1.36143746e+00,  9.10562744e+01,  7.37095527e+01 , 8.72101796e+00,
    # 0.00000000e+00,  0.00000000e+00 , 0.00000000e+00 , 0.00000000e+00,
    # 0.00000000e+00 , 0.00000000e+00])

    # imgUnd = cv2.undistort(frame, cameraMatrix, distCoeffs, None)   
    imgUnd = color_image

    if (count%5) == 0:  
      
        cv2.imwrite("/home/biomech/catkin_ws/src/inail_vision_biomech/pic4photo/lastN/NEWpic" + str(int(count/5)) + ".png", imgUnd)
    
        print('--------------------- SCATTATA -----------------------')
    else:
        pass 

    # COMMENTA SE HAI GIA' I DATI DI CALIBRAZIONE ##################################################
    # imgUnd = color_image

    # Show images
    cv2.namedWindow('camera', cv2.WINDOW_AUTOSIZE)
    cv2.imshow('camera', imgUnd)
    if cv2.waitKey(1) == ord('q'):
        break

    count = count + 1
    # print(count)

# Stop streaming
pipeline.stop()

# cameraMatrix:  [[546.40287546   0.         321.66587865]
#  [  0.         546.40287546 238.34026709]
#  [  0.           0.           1.        ]]

# distCoeffs:  [[-7.87844579e+00  1.42947106e+01 -4.53613506e-04  2.41497462e-04
#    5.02589511e+00 -7.46585884e+00  1.09203535e+01  1.19364733e+01
#    0.00000000e+00  0.00000000e+00  0.00000000e+00  0.00000000e+00
#    0.00000000e+00  0.00000000e+00]]