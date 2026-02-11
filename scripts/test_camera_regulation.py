#!/usr/bin/env python3

import numpy as np
import cv2
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc('M','J','P','G'))
# cap = cv2.VideoCapture(0)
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

# check in the terminal if settings are changed:
# $ v4l2-ctl --list-ctrls-menus
# $ v4l2-ctl --list-formats
# $ gst-device-monitor-1.0
# $ print(cv2.getBuildInformation())
# pay attention on the device!
count = 0
while True:
    # Capture frame-by-frame
    ret, frame = cap.read()

    # if frame is read correctly ret is True
    if not ret:
        print("Can't receive frame (stream end?). Exiting ...")
        break

    cameraMatrix= np.matrix('757.71855361 ,  0.       ,  960.20343686; 0. ,        757.71855361, 551.8997717 ;0.    ,       0.    ,       1.        ')
    distCoeffs = np.array([9.05658589e+01 , 4.23923237e+01, -1.39592578e-04,  3.53754706e-04,
    1.36143746e+00,  9.10562744e+01,  7.37095527e+01 , 8.72101796e+00,
    0.00000000e+00,  0.00000000e+00 , 0.00000000e+00 , 0.00000000e+00,
    0.00000000e+00 , 0.00000000e+00])

    frame = cv2.undistort(frame, cameraMatrix, distCoeffs, None)

    # if (count%5) == 0:  
      
    #     cv2.imwrite("/home/biomech/catkin_ws/src/inail_vision_biomech/pic4photo/lastcal/pic" + str(int(count/5)) + ".png", frame)
    
    #     print('--------------------- SCATTATA -----------------------')
    # else:
    #     pass 

    # Our operations on the frame come here
    # gray = cv2.cvtColor(frame, cv.COLOR_BGR2GRAY)
    # Display the resulting frame
    cv2.imshow('frame', frame)
    if cv2.waitKey(1) == ord('q'):
        break

    count = count + 1
# When everything done, release the capture
cap.release()