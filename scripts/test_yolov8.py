#!/usr/bin/env python3

import cv2
from ultralytics import YOLO
from ultralytics.yolo.utils.plotting import Annotator

# import pre-trained model
model = YOLO("yolov8x.pt")

cap = cv2.VideoCapture(0)
if not cap.isOpened():
    print("Cannot open camera")
    exit()
while True:
    # Capture frame-by-frame
    ret, frame = cap.read()
    # if frame is read correctly ret is True
    if not ret:
        print("Can't receive frame (stream end?). Exiting ...")
        break
    
    # frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    # results = model.predict(source="frame", show=True)
    results = model.predict(source=frame)

    for r in results:
        
        annotator = Annotator(frame)
        
        boxes = r.boxes
        for box in boxes:
            # if you want only to view people
            c = box.cls
            if model.names[int(c)] == "person":
                b = box.xyxy[0]  # get box coordinates in (top, left, bottom, right) format
                print(model.names[int(c)])
                annotator.box_label(b, model.names[int(c)])
          
    frame = annotator.result()

    cv2.imshow('frame', frame)
    if cv2.waitKey(1) == ord('q'):
        break
# When everything done, release the capture
cap.release()
