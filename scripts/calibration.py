#!/usr/bin/env python3

import cv2
import numpy as np
countb = 0


def cam_collect():

    cam = cv2.VideoCapture("/dev/video0")
    # change resolution
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480) 
    cam.set(cv2.CAP_PROP_FPS, 30)
    img_size = (cam.get(cv2.CAP_PROP_FRAME_WIDTH), cam.get(cv2.CAP_PROP_FRAME_HEIGHT))
    process = True

    grid_size = 0.04 # [meters]
    grid_shape = (8,5)
    plist = np.array([np.array([row,col,0])*grid_size for col in range(grid_shape[1]) for row in range(grid_shape[0])])
    corner_list = []    
    corner_map = []  
    frame_list = []

    count = 0

    while True:
        if process:
            success, frame = cam.read()

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, grid_shape)
        if ret:
            saved_frame = frame.copy()
            for num,corner in enumerate(corners):
                cv2.putText(frame, str(num), corner.astype(np.int32).flatten(), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 1)
            pass
        
        if success:
            cv2.imshow("hello", frame)
            key = cv2.waitKey(33)
            if key == 27: #escape character
                break
            elif key == ord("s") and ret: # snapshot
                corner_map.append(plist)
                corner_list.append(corners)
                frame_list.append(frame)
                cv2.imwrite(f"calib{count}.jpg", saved_frame)
                count += 1
            elif key == ord("p"): # pause
                process = not process

def file_collect(subpix=False):

    countb = 0

    grid_size = 0.04 # [meters]
    grid_shape = (8,5)
    plist = np.array([np.array([row,col,0],dtype=np.float32)*grid_size for col in range(grid_shape[1]) for row in range(grid_shape[0])])
    corner_list = []    
    corner_map = []  
    frame_list = []

    import glob
    files = glob.glob('/home/biomech/catkin_ws/src/inail_vision_biomech/pic4photo/lastN/*')

    for f in files:
        countb = countb + 1
        if countb < 200:
            print(f"leggo il file {f}")
            frame = cv2.imread(f)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(gray, grid_shape)
            if subpix:
                corners = cv2.cornerSubPix(gray, corners, (8,8), (-1,-1), None)
            if not ret:
                print("Immagine errata!")
                quit()
            
            corner_map.append(plist)
            corner_list.append(corners)
            frame_list.append(frame)
        else:
            break

    return corner_map, corner_list, frame_list, grid_shape, frame_list[0].shape[:2]

# cam_collect()
corner_map, corner_list, frame_list, grid_shape, img_size = file_collect(False)
retval, cameraMatrix, distCoeffs, rvecs, tvecs = cv2.calibrateCamera(corner_map, corner_list, img_size, None, None)
print("cameraMatrix: ", cameraMatrix)
print("distCoeffs: ", distCoeffs)

corner_map, corner_list, frame_list, grid_shape, img_size = file_collect(True)
retval, cameraMatrix, distCoeffs, rvecs, tvecs = cv2.calibrateCamera(corner_map, corner_list, img_size, None, None, flags=cv2.CALIB_FIX_ASPECT_RATIO+cv2.CALIB_RATIONAL_MODEL)
print("cameraMatrix: ", cameraMatrix)
print("distCoeffs: ", distCoeffs)

for num,img in enumerate(frame_list):
    img_und = cv2.undistort(img, cameraMatrix, distCoeffs)
    img = cv2.drawFrameAxes(img, cameraMatrix, distCoeffs, rvecs[num], tvecs[num], 0.1)
    img_und = cv2.drawFrameAxes(img_und, cameraMatrix, None, rvecs[num], tvecs[num], 0.1)
    cv2.imshow("undistorted image", cv2.hconcat((img,img_und)))
    cv2.waitKey(0)

cv2.destroyAllWindows()

# cameraMatrix:  [[546.40287546   0.         321.66587865]
#  [  0.         546.40287546 238.34026709]
#  [  0.           0.           1.        ]]
# distCoeffs:  [[-7.87844579e+00  1.42947106e+01 -4.53613506e-04  2.41497462e-04
#    5.02589511e+00 -7.46585884e+00  1.09203535e+01  1.19364733e+01
#    0.00000000e+00  0.00000000e+00  0.00000000e+00  0.00000000e+00
#    0.00000000e+00  0.00000000e+00]]

# calibrazione 1920 - 1080


# cameraMatrix:  [[1.22630217e+03 0.00000000e+00 9.83234379e+02]
#  [0.00000000e+00 1.22630217e+03 5.48794311e+02]
#  [0.00000000e+00 0.00000000e+00 1.00000000e+00]]
# distCoeffs:  [[ 3.31870800e+01 -5.06168932e+01  2.19894332e-03  3.64849756e-04
#   -5.36470417e+00  3.39178625e+01 -3.87983036e+01 -2.55277056e+01
#    0.00000000e+00  0.00000000e+00  0.00000000e+00  0.00000000e+00
#    0.00000000e+00  0.00000000e+00]]