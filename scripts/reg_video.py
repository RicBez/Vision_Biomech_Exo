#!/usr/bin/env python3

# Python program to save a 
# video using OpenCV
  
   
import cv2
import numpy as np
  
   
# Create an object to read 
# from camera
video = cv2.VideoCapture(0)
   
# We need to check if camera
# is opened previously or not
if (video.isOpened() == False): 
    print("Error reading video file")
  
# We need to set resolutions.
# so, convert them from float to integer.
frame_width = int(video.get(3))
frame_height = int(video.get(4))
   
size = (1920, 1080)
print(size)
   
# Below VideoWriter object will create
# a frame of above defined The output 
# is stored in 'filename.avi' file.
result = cv2.VideoWriter('video_exp.avi', 
                         cv2.VideoWriter_fourcc(*'MJPG'),
                         10, size)

cameraMatrix = np.matrix('753.36515889 ,  0.,         964.60318196;0,         753.36515889, 547.57101969;0,           0.,           1')
distCoeffs = np.array([7.86653107e-01, 9.08004768e-02, 5.93833101e-04, 3.25948910e-04,
4.07683531e-04, 1.14009080e+00, 2.72873687e-01, 7.59302740e-03,
0.00000000e+00, 0.00000000e+00 ,0.00000000e+00, 0.00000000e+00,
0.00000000e+00 ,0.00000000e+00])
    
while(True):
    ret, frame = video.read()
  
    if ret == True: 
  
        # Write the frame into the
        # file 'filename.avi'
        frame = cv2.undistort(frame, cameraMatrix, distCoeffs, None)   

        result.write(frame)

        # Display the frame
        # saved in the file
        cv2.imshow('Frame', frame)

        # Press S on keyboard 
        # to stop the process
        if cv2.waitKey(1) & 0xFF == ord('s'):
            break
  
    # Break the loop
    else:
        break
  
# When everything done, release 
# the video capture and video 
# write objects
video.release()
result.release()
    
# Closes all the frames
cv2.destroyAllWindows()
   
print("The video was successfully saved")