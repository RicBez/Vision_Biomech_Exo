#!/usr/bin/python3
# Changelog 2022 Apr 8: added support for OAK D (requires depthAI)
import cv2 as cv
import numpy as np
import os.path
import sys
if 'depthai' in sys.modules:
    import depthai as dai

#chessSize=(5,8)
chessSize=(5,8)

camRgb = None
xoutVideo = None
device =  None
def getOAKcap():
    global device
    global camRgb
    global xoutVideo
    pipeline = dai.Pipeline()
    camRgb = pipeline.create(dai.node.ColorCamera)
    xoutVideo = pipeline.create(dai.node.XLinkOut)
    xoutVideo.setStreamName("video")
    camRgb.setBoardSocket(dai.CameraBoardSocket.RGB)
    camRgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    camRgb.setVideoSize(1920, 1080)
    xoutVideo.input.setBlocking(False)
    xoutVideo.input.setQueueSize(1)
    camRgb.video.link(xoutVideo.input)
    device = dai.Device(pipeline)
    video = device.getOutputQueue(name="video", maxSize=1, blocking=False)
    return video

# Carlo Alberto Avizzano 18/11/2021
# Questo programma consente di valutare diversi tipi di calibrazione con diverse tipologie di lenti e camere

chess = []
stop_criteria = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 0.001)
objpoints = []  # 3d points in real world space
imgpoints = []  # 2d points in image plane.
cameraMatrix = None
distortionCoeffs = None
cvflags = None

path = '/Users/CAlberto/ownCloud/PERCRO-IAS/Didattica/2021_2025/PerceptionML/Lessons/Ch2.Vision/imgs/chessboard/'

def saveImages():
    '''Salva le immagini raccolte'''
    for count, img in enumerate(chess):
        print(f"Salvo nel file IMG_{count}.jpg")
        cv.imwrite(f"IMG_{count}.jpg", img)


def infoCheckerboard():
    '''Information for board generation'''
    print(f'''You may generate your pesonal pattern at:
    https://calib.io/pages/camera-calibration-pattern-generator
    Using 210x297 for A4 size
    30mm for tile size
    and 6x9 RxC size
    ''')

def imageCollect(cam = None, depthAI=False):
    '''Procede alla cattura delle immagini per successiva calibrazione'''
    global gray
    global objpoints
    global imgpoints
    objp = np.zeros((chessSize[0]*chessSize[1], 3), np.float32)
    if cam is None:
        if depthAI:
            cam = getOAKcap()
        else:
            cam = cv.VideoCapture(0)
    objp[:, :2] = np.mgrid[0:chessSize[0], 0:chessSize[1]].T.reshape(-1, 2)
    count = 0
    while True:
        if depthAI:
            daiFrame = cam.get()
            img =daiFrame.getCvFrame()
            ret = True
        else:
            ret, img = cam.read()
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
        if not ret:
            print('Cannot read from device')
            break

        cv.imshow("calib", img)
        key = cv.waitKey(50)

        # Possible exit on user request
        if key == 27:
            break

        # Max 30 images
        if count == 30:            break

        if key == 13:
            ret, corners = cv.findChessboardCorners(gray, chessSize, None)
            if not ret:
                print('Immagine non valida')
            else:
                print(f"immagine acquisita: {count} (minimo 5)")
                cv.cornerSubPix(gray, corners, (8, 8), (-1, -1), stop_criteria)
                chess.append(img)
                count = count + 1
                print(f"ho trovato {corners.shape} vertici")
                if True:
                    cv.drawChessboardCorners(img, chessSize, corners, ret)
                    cv.imshow("calib", img)
                    key = cv.waitKey(2000)
                objpoints.append(objp)
                imgpoints.append(corners)
    if not depthAI:
        cam.release()


def imageLoad():
    """Carica una immagine da file e la analizza per ricercare i vertici"""
    global gray
    global objpoints
    global imgpoints
    objp = np.zeros((chessSize[0]*chessSize[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:chessSize[0], 0:chessSize[1]].T.reshape(-1, 2)
    for file in os.listdir(path):
        print(f"\nImmagine {file} -->", end='')
        img = cv.imread(path+file)
        if img is None or img.size == 0:
            continue
        chess.append(img)
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
        ret, corners = cv.findChessboardCorners(gray, chessSize, None)
        if ret == True:
            print(f"Trovati {corners.shape} vertici")
            cv.cornerSubPix(gray, corners, (8, 0), (-1, -1), stop_criteria)
            objpoints.append(objp)
            imgpoints.append(corners)
#            print (f"Vertici: {corners}")
        else:
            print("No corners found")



def showImgs():
    '''Mostra le immagini raccolte'''
    for img in chess:
        cv.imshow("Immagine", img)
        cv.setWindowProperty('Immagine',cv.WND_PROP_TOPMOST, 1)
        if cv.waitKey(0) == 27: break
    cv.destroyAllWindows()


def undistortTest():
    '''Verifica le proprietà di undistort sulle immagini'''
    global cameraMatrix
    global distortionCoeffs
    for img in chess:
        ################################################################
        imgUnd = cv.undistort(img, cameraMatrix, distortionCoeffs, None)
        ################################################################
        collate=cv.vconcat((img, imgUnd))
        dsize = (int(collate.shape[1]/4), int(collate.shape[0]/4))
        collate=cv.resize(collate, dsize)
        cv.imshow("calib", collate)
        if cv.waitKey(0) == 27:
            break
    cv.destroyAllWindows()


def calibrate():
    '''Esegue la calibrazione con le immagini raccolte'''
    global cameraMatrix
    global distortionCoeffs
    if len(imgpoints) < 5:
        print("Immagini non sufficienti")
        return
    ret, cameraMatrix, distortionCoeffs, rotVecs, tVecs = cv.calibrateCamera(objpoints, imgpoints, gray.shape, None, None, flags=cvflags)
    if ret:
        print(f"\nCoefficienti Distorsione {distortionCoeffs}")
        print(f"\nMatrice Camera K= {cameraMatrix}")
    else:
        print("Calibrazione Fallita")




def setFlags1():
    '''Fix Aspect Ratio'''
    global cvflags
    cvflags = cv.CALIB_FIX_ASPECT_RATIO

def setFlags2():
    '''Rational Model'''
    global cvflags
    cvflags = cv.CALIB_FIX_ASPECT_RATIO +  cv.CALIB_RATIONAL_MODEL

def setFlags3():
    '''Complete Model'''
    global cvflags
    cvflags = cv.CALIB_FIX_ASPECT_RATIO + cv.CALIB_FIX_S1_S2_S3_S4 + cv.CALIB_RATIONAL_MODEL


functions = (imageCollect, imageLoad, showImgs, calibrate, undistortTest, saveImages, setFlags1, setFlags2, setFlags3, infoCheckerboard)

while True:
    cv.destroyAllWindows()
    for i, l in enumerate(functions):
        print(f"{i} --> {l.__doc__}")
    try:
        sel = int(input("Your Choice"))
    except:
        print('Valore non valido')
        continue
    if sel >=0 and sel<len(functions):
        cv.namedWindow('calib', cv.WND_PROP_TOPMOST)
        functions[sel]()
    else:
        break

