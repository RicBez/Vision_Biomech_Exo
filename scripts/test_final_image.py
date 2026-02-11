#!/usr/bin/env python3

import time

import cv2
import matplotlib
import matplotlib.pyplot as plt
import numpy as np

matplotlib.use('TkAgg')
import json
from datetime import datetime

from ultralytics import YOLO
from ultralytics.yolo.utils.plotting import Annotator

# # # defining useful GLOBAL variables
# threshold for cinsidering centered the detected cardboxes (in 1920 x 1020)
Mx_cb_thresh = 1400
mx_cb_thresh = 300
My_cb_thresh = 750
my_cb_thresh = 300

# list of the detectable barcodes
codes_list = ['036000291452', 'altri codici a barre']

# threshold of confidence for the detection acceptance in the dictionary
confidence_thresh_person = 0.001
confidence_thresh_cardboard = 0.4

# right hand x threshold (if the x1 of the bb of the predicted 'person' is below 10, it is the right hand)
RHt = 20

# grasping IoU threshold
grasp_th = 0.05 # considering that in the sample picture the left hand has IoU = 0.13

# null bounding boxes info for non detected objects
absent = [[0, 0, 0, 0]]
absent_conf = [0, 0, 0, 0, 0]

# impossible value for box limit
IMP = 3000

# different set of labels depending on the nets that are used
# labels = {0: u'__background__', 1: u'person', 2: u'bicycle',3: u'car', 4: u'motorcycle', 5: u'airplane', 6: u'bus', 7: u'train', 8: u'truck', 9: u'boat', 10: u'traffic light', 11: u'fire hydrant', 12: u'stop sign', 13: u'parking meter', 14: u'bench', 15: u'bird', 16: u'cat', 17: u'dog', 18: u'horse', 19: u'sheep', 20: u'cow', 21: u'elephant', 22: u'bear', 23: u'zebra', 24: u'giraffe', 25: u'backpack', 26: u'umbrella', 27: u'handbag', 28: u'tie', 29: u'suitcase', 30: u'frisbee', 31: u'skis', 32: u'snowboard', 33: u'sports ball', 34: u'kite', 35: u'baseball bat', 36: u'baseball glove', 37: u'skateboard', 38: u'surfboard', 39: u'tennis racket', 40: u'bottle', 41: u'wine glass', 42: u'cup', 43: u'fork', 44: u'knife', 45: u'spoon', 46: u'bowl', 47: u'banana', 48: u'apple', 49: u'sandwich', 50: u'orange', 51: u'broccoli', 52: u'carrot', 53: u'hot dog', 54: u'pizza', 55: u'donut', 56: u'cake', 57: u'chair', 58: u'couch', 59: u'potted plant', 60: u'bed', 61: u'dining table', 62: u'toilet', 63: u'tv', 64: u'laptop', 65: u'mouse', 66: u'remote', 67: u'keyboard', 68: u'cell phone', 69: u'microwave', 70: u'oven', 71: u'toaster', 72: u'sink', 73: u'refrigerator', 74: u'book', 75: u'clock', 76: u'vase', 77: u'scissors', 78: u'teddy bear', 79: u'hair drier', 80: u'toothbrush'}
# labels = {0: u'__background__', 1: u'cardboard'}
# labels = {0: u'__background__', 1: u'person'}
# labels = {0: u'__background__', 1: u'cardboard', 2: u'person'}
# labels = {0: u'__background__', 1: u'person', 2: u'cardboard'}

# initialize the ID for frame names #################################to be adjusted depending on the inv_dyn requirements
ID = 0

# initialize state of the operator:
# GRASP identifies the double grasp phase
# FREE identifies the no-load condition
# each of the states leads to predefined versions of the dictionary
state = 'FREE'

# counter to be led to zero in order to go to FREE phase being in the LOAD phase
to_FREE = 7
free_val = 7

# num_photo = 185

# # # defining useful functions along the procedure
# functions for outputting pictures + bounding boxes
def box_label(image, box, label='', color=(128, 128, 128), txt_color=(255, 255, 255)):
  lw = max(round(sum(image.shape) / 2 * 0.003), 2)
  p1, p2 = (int(box[0]), int(box[1])), (int(box[2]), int(box[3]))
  # print('punti della box')
  # print(p1)
  # print(p2)
  cv2.rectangle(image, p1, p2, color, thickness=lw, lineType=cv2.LINE_AA)
  if label:
    tf = max(lw - 1, 1)  # font thickness
    w, h = cv2.getTextSize(label, 0, fontScale=lw / 3, thickness=tf)[0]  # text width, height
    outside = p1[1] - h >= 3
    p2 = p1[0] + w, p1[1] - h - 3 if outside else p1[1] + h + 3
    cv2.rectangle(image, p1, p2, color, -1, cv2.LINE_AA)  # filled
    cv2.putText(image,
                label, (p1[0], p1[1] - 2 if outside else p1[1] + h + 2),
                0,
                lw / 3,
                txt_color,
                thickness=tf,
                lineType=cv2.LINE_AA)

def plot_bboxes(image, boxes_c, boxes_h, labels=[], colors=[], score=True, conf=None):
    
  # Define labels
  if labels == []:
    # labels = {0: u'__background__', 1: u'person', 2: u'bicycle',3: u'car', 4: u'motorcycle', 5: u'airplane', 6: u'bus', 7: u'train', 8: u'truck', 9: u'boat', 10: u'traffic light', 11: u'fire hydrant', 12: u'stop sign', 13: u'parking meter', 14: u'bench', 15: u'bird', 16: u'cat', 17: u'dog', 18: u'horse', 19: u'sheep', 20: u'cow', 21: u'elephant', 22: u'bear', 23: u'zebra', 24: u'giraffe', 25: u'backpack', 26: u'umbrella', 27: u'handbag', 28: u'tie', 29: u'suitcase', 30: u'frisbee', 31: u'skis', 32: u'snowboard', 33: u'sports ball', 34: u'kite', 35: u'baseball bat', 36: u'baseball glove', 37: u'skateboard', 38: u'surfboard', 39: u'tennis racket', 40: u'bottle', 41: u'wine glass', 42: u'cup', 43: u'fork', 44: u'knife', 45: u'spoon', 46: u'bowl', 47: u'banana', 48: u'apple', 49: u'sandwich', 50: u'orange', 51: u'broccoli', 52: u'carrot', 53: u'hot dog', 54: u'pizza', 55: u'donut', 56: u'cake', 57: u'chair', 58: u'couch', 59: u'potted plant', 60: u'bed', 61: u'dining table', 62: u'toilet', 63: u'tv', 64: u'laptop', 65: u'mouse', 66: u'remote', 67: u'keyboard', 68: u'cell phone', 69: u'microwave', 70: u'oven', 71: u'toaster', 72: u'sink', 73: u'refrigerator', 74: u'book', 75: u'clock', 76: u'vase', 77: u'scissors', 78: u'teddy bear', 79: u'hair drier', 80: u'toothbrush'}
    labels = {0: u'__background__', 1: u'cardboard'}
    # labels = {0: u'__background__', 1: u'person'}
    # labels = {0: u'__background__', 1: u'cardboard', 2: u'person'}
    # labels = {0: u'__background__', 1: u'person', 2: u'cardboard'}
  # Define colors
  if colors == []:
    #colors = [(6, 112, 83), (253, 246, 160), (40, 132, 70), (205, 97, 162), (149, 196, 30), (106, 19, 161), (127, 175, 225), (115, 133, 176), (83, 156, 8), (182, 29, 77), (180, 11, 251), (31, 12, 123), (23, 6, 115), (167, 34, 31), (176, 216, 69), (110, 229, 222), (72, 183, 159), (90, 168, 209), (195, 4, 209), (135, 236, 21), (62, 209, 199), (87, 1, 70), (75, 40, 168), (121, 90, 126), (11, 86, 86), (40, 218, 53), (234, 76, 20), (129, 174, 192), (13, 18, 254), (45, 183, 149), (77, 234, 120), (182, 83, 207), (172, 138, 252), (201, 7, 159), (147, 240, 17), (134, 19, 233), (202, 61, 206), (177, 253, 26), (10, 139, 17), (130, 148, 106), (174, 197, 128), (106, 59, 168), (124, 180, 83), (78, 169, 4), (26, 79, 176), (185, 149, 150), (165, 253, 206), (220, 87, 0), (72, 22, 226), (64, 174, 4), (245, 131, 96), (35, 217, 142), (89, 86, 32), (80, 56, 196), (222, 136, 159), (145, 6, 219), (143, 132, 162), (175, 97, 221), (72, 3, 79), (196, 184, 237), (18, 210, 116), (8, 185, 81), (99, 181, 254), (9, 127, 123), (140, 94, 215), (39, 229, 121), (230, 51, 96), (84, 225, 33), (218, 202, 139), (129, 223, 182), (167, 46, 157), (15, 252, 5), (128, 103, 203), (197, 223, 199), (19, 238, 181), (64, 142, 167), (12, 203, 242), (69, 21, 41), (177, 184, 2), (35, 97, 56), (241, 22, 161)]
    colors = [(89, 161, 197),(67, 161, 255),(19, 222, 24),(186, 55, 2),(167, 146, 11),(190, 76, 98),(130, 172, 179),(115, 209, 128),(204, 79, 135),(136, 126, 185),(209, 213, 45),(44, 52, 10),(101, 158, 121),(179, 124, 12),(25, 33, 189),(45, 115, 11),(73, 197, 184),(62, 225, 221),(32, 46, 52),(20, 165, 16),(54, 15, 57),(12, 150, 9),(10, 46, 99),(94, 89, 46),(48, 37, 106),(42, 10, 96),(7, 164, 128),(98, 213, 120),(40, 5, 219),(54, 25, 150),(251, 74, 172),(0, 236, 196),(21, 104, 190),(226, 74, 232),(120, 67, 25),(191, 106, 197),(8, 15, 134),(21, 2, 1),(142, 63, 109),(133, 148, 146),(187, 77, 253),(155, 22, 122),(218, 130, 77),(164, 102, 79),(43, 152, 125),(185, 124, 151),(95, 159, 238),(128, 89, 85),(228, 6, 60),(6, 41, 210),(11, 1, 133),(30, 96, 58),(230, 136, 109),(126, 45, 174),(164, 63, 165),(32, 111, 29),(232, 40, 70),(55, 31, 198),(148, 211, 129),(10, 186, 211),(181, 201, 94),(55, 35, 92),(129, 140, 233),(70, 250, 116),(61, 209, 152),(216, 21, 138),(100, 0, 176),(3, 42, 70),(151, 13, 44),(216, 102, 88),(125, 216, 93),(171, 236, 47),(253, 127, 103),(205, 137, 244),(193, 137, 224),(36, 152, 214),(17, 50, 238),(154, 165, 67),(114, 129, 60),(119, 24, 48),(73, 8, 110)]

  # plot each boxes cartboard
  for box in boxes_c:
    #add score in label if score=True
    if score :
      label = labels[int(box[-1])+1] + " " + str(round(100 * float(box[-2]),1)) + "%"
    else :
      label = labels[int(box[-1])+1]
    #filter every box under conf threshold if conf threshold setted
    conf = confidence_thresh_cardboard
    if conf :
      if box[-2] > conf:
        # color = colors[int(box[-1])]
        # box_label(image, box, label, color)
        # show box format
        # print('boxes info')         # print(float(box[0]))          # print(box[0])         # print(box)
        k = int(box[5])               # 5 because the label is the sixth element 
        lab = labels[k+1]
        # print(lab)          # print(lab == 'cardboard')
        # section for blocking non-centered boxes
        if lab == 'cardboard':
          if centered_cardboard(box):
            color = colors[int(box[-1])]
            box_label(image, box, label, color)
          # else:
          #   color = colors[int(box[-1])]
          #   box_label(image, box, label, color)
        else:
          # color = colors[int(box[-1])]
          # box_label(image, box, label, color)
          pass
      else:
        pass

  labels = {0: u'__background__', 1: u'person'}#, 2: u'bicycle',3: u'car', 4: u'motorcycle', 5: u'airplane', 6: u'bus', 7: u'train', 8: u'truck', 9: u'boat', 10: u'traffic light', 11: u'fire hydrant', 12: u'stop sign', 13: u'parking meter', 14: u'bench', 15: u'bird', 16: u'cat', 17: u'dog', 18: u'horse', 19: u'sheep', 20: u'cow', 21: u'elephant', 22: u'bear', 23: u'zebra', 24: u'giraffe', 25: u'backpack', 26: u'umbrella', 27: u'handbag', 28: u'tie', 29: u'suitcase', 30: u'frisbee', 31: u'skis', 32: u'snowboard', 33: u'sports ball', 34: u'kite', 35: u'baseball bat', 36: u'baseball glove', 37: u'skateboard', 38: u'surfboard', 39: u'tennis racket', 40: u'bottle', 41: u'wine glass', 42: u'cup', 43: u'fork', 44: u'knife', 45: u'spoon', 46: u'bowl', 47: u'banana', 48: u'apple', 49: u'sandwich', 50: u'orange', 51: u'broccoli', 52: u'carrot', 53: u'hot dog', 54: u'pizza', 55: u'donut', 56: u'cake', 57: u'chair', 58: u'couch', 59: u'potted plant', 60: u'bed', 61: u'dining table', 62: u'toilet', 63: u'tv', 64: u'laptop', 65: u'mouse', 66: u'remote', 67: u'keyboard', 68: u'cell phone', 69: u'microwave', 70: u'oven', 71: u'toaster', 72: u'sink', 73: u'refrigerator', 74: u'book', 75: u'clock', 76: u'vase', 77: u'scissors', 78: u'teddy bear', 79: u'hair drier', 80: u'toothbrush'}

  # plot each boxes person
  old_boxes = [[IMP, IMP, IMP, IMP, IMP]]
  colors = [(2, 2, 230), (253, 246, 160), (40, 132, 70), (205, 97, 162), (149, 196, 30), (106, 19, 161), (127, 175, 225), (115, 133, 176), (83, 156, 8), (182, 29, 77), (180, 11, 251), (31, 12, 123), (23, 6, 115), (167, 34, 31), (176, 216, 69), (110, 229, 222), (72, 183, 159), (90, 168, 209), (195, 4, 209), (135, 236, 21), (62, 209, 199), (87, 1, 70), (75, 40, 168), (121, 90, 126), (11, 86, 86), (40, 218, 53), (234, 76, 20), (129, 174, 192), (13, 18, 254), (45, 183, 149), (77, 234, 120), (182, 83, 207), (172, 138, 252), (201, 7, 159), (147, 240, 17), (134, 19, 233), (202, 61, 206), (177, 253, 26), (10, 139, 17), (130, 148, 106), (174, 197, 128), (106, 59, 168), (124, 180, 83), (78, 169, 4), (26, 79, 176), (185, 149, 150), (165, 253, 206), (220, 87, 0), (72, 22, 226), (64, 174, 4), (245, 131, 96), (35, 217, 142), (89, 86, 32), (80, 56, 196), (222, 136, 159), (145, 6, 219), (143, 132, 162), (175, 97, 221), (72, 3, 79), (196, 184, 237), (18, 210, 116), (8, 185, 81), (99, 181, 254), (9, 127, 123), (140, 94, 215), (39, 229, 121), (230, 51, 96), (84, 225, 33), (218, 202, 139), (129, 223, 182), (167, 46, 157), (15, 252, 5), (128, 103, 203), (197, 223, 199), (19, 238, 181), (64, 142, 167), (12, 203, 242), (69, 21, 41), (177, 184, 2), (35, 97, 56), (241, 22, 161)]
  for box in boxes_h:
    #add score in label if score=True
    if score :
      label = labels[int(box[-1])+1] + " " + str(round(100 * float(box[-2]),1)) + "%"
    else :
      label = labels[int(box[-1])+1]
    #filter every box under conf threshold if conf threshold setted
    conf = confidence_thresh_person
    if conf :
      if box[-2] > conf:
        # color = colors[int(box[-1])]
        # box_label(image, box, label, color)
        # show box format
        # print('boxes info')         # print(float(box[0]))          # print(box[0])         # print(box)
        k = int(box[5])               # 5 because the label is the sixth element 
        lab = labels[k+1]
        # print(lab)          # print(lab == 'cardboard')
        # section for filtering human detections (check if a detected obj has more bounding boxes)
        if old_boxes == []:
          # color = colors[int(box[-1])]
          # box_label(image, box, label, color)
          print('------------------------------------------------------------------------------------')  
        else:
          if (box[2] - box[0]) < (box[3] - box[1]):
              overlapped = 1
          else:
            overlapped = 0
          print('overlapped')
          if not overlapped:  
            color = colors[int(box[-1])]
            box_label(image, box, label, color)  
          # for bb in old_boxes:    
            # if (abs(bb[0] - box[0]) < 50) | (abs(bb[1] - box[1]) < 50) | (abs(bb[2] - box[2]) < 50) | (abs(bb[3] - box[3]) < 50):
            # if (abs(bb[0] - box[0]) < 50) | (abs(bb[1] - box[1]) < 50) | (abs(bb[2] - box[2]) < 50) | (abs(bb[3] - box[3]) < 50):
            #   overlapped = 1
            # else:
            #   overlapped = 0
            # print(overlapped)
            # if not overlapped:  
            #   color = colors[int(box[-1])]
            #   box_label(image, box, label, color)    
    # else:
    #   color = colors[int(box[-1])]
    #   box_label(image, box, label, color)
    old_boxes.append(box)  
    
  #show image
  cv2.imshow('image', image) #if used in Python

# evaluates if the detected cardboard is centered or not
def centered_cardboard(bounding_box):

  x_c = (float(bounding_box[0]) + float(bounding_box[2]))/2
  y_c = (float(bounding_box[1]) + float(bounding_box[3]))/2

  # print('center of the box')
  # print(x_c)
  # print(y_c)

  if (x_c < Mx_cb_thresh) & (x_c > mx_cb_thresh):
    if (y_c < My_cb_thresh) & (y_c > my_cb_thresh):
      return 1
    else: 
      return 0
  else:
    return 0

# computation of IoU
def compute_IoU(boxA, boxB):

  # determine the (x, y)-coordinates of the intersection rectangle
  # print('box cohordinates')
  # print(boxA[0][0], boxB[0][0])
  # print(boxA[0][1], boxB[0][1])
  # print(boxA[0][2], boxB[0][2])
  # print(boxA[0][3], boxB[0][3])
  xA = max(boxA[0][0], boxB[0][0])
  yA = max(boxA[0][1], boxB[0][1])
  xB = min(boxA[0][2], boxB[0][2])
  yB = min(boxA[0][3], boxB[0][3])

  # # determine the (x, y)-coordinates of the intersection rectangle
  # print(boxA[0], boxB[0])
  # print(boxA[1], boxB[1])
  # print(boxA[2], boxB[2])
  # print(boxA[3], boxB[3])  
  # xA = max(boxA[0], boxB[0])
  # yA = max(boxA[1], boxB[1])
  # xB = min(boxA[2], boxB[2])
  # yB = min(boxA[3], boxB[3])

  # compute the area of intersection rectangle
  interArea = max(0, xB - xA + 1) * max(0, yB - yA + 1)

  # compute the area of both the predictions rectangles
  boxAArea = (boxA[0][2] - boxA[0][0] + 1) * (boxA[0][3] - boxA[0][1] + 1)
  boxBArea = (boxB[0][2] - boxB[0][0] + 1) * (boxB[0][3] - boxB[0][1] + 1)
  # print('box area')
  # print(boxAArea)
  # print(boxBArea)

  # # compute the area of both the predictions rectangles
  # boxAArea = (boxA[2] - boxA[0] + 1) * (boxA[3] - boxA[1] + 1)
  # boxBArea = (boxB[2] - boxB[0] + 1) * (boxB[3] - boxB[1] + 1)
  # print(boxAArea)
  # print(boxBArea)

  # compute the intersection over union by taking the intersection
  # area and dividing it by the sum of predictions areas - the interesection area
  iou = interArea / float(boxAArea + boxBArea - interArea)

  # return the intersection over union value
  return iou

# from results to dictionary of detected objects (conf >= confidence_thresh)
# if the 'confidence' variable is 1 --> dicitonary with confidence included
def make_obj_list_c(detection_res, confidence):

  res_dict = {}
  res_dict_conf = {}
  lab_memory = []
  labels = {0: u'__background__', 1: u'cardboard'}

  for i in range(len(detection_res)):

    if detection_res[i][4] >= confidence_thresh_cardboard:
      k = detection_res[i][5]                   # 5 because the label is the sixth element 
      lab = labels[k+1]                         # k+1 because of the offset on 'labels'

      if lab in lab_memory:
        res_dict[lab + '_b'] = []
        res_dict[lab + '_b'].append(detection_res[i][0:4])
        res_dict_conf[lab + '_b'] = []
        res_dict_conf[lab + '_b'] = detection_res[i][0:5] 
      else:
        if lab == 'cardboard':
          if centered_cardboard(detection_res[i]):
            res_dict[lab] = []
            res_dict[lab].append(detection_res[i][0:4])
            res_dict_conf[lab] = []
            res_dict_conf[lab] = detection_res[i][0:5]
        else: 
          res_dict[lab] = []
          res_dict[lab].append(detection_res[i][0:4])
          res_dict_conf[lab] = []
          res_dict_conf[lab] = detection_res[i][0:5] 

      lab_memory.append(lab)
    else:
      pass
    # print('lab memory')
    # print(lab_memory)

  # function for deleting empty keys from the dictionary
  for el in list(res_dict.keys()):
    if res_dict[el] == []:
      del res_dict[el]
  for el in list(res_dict_conf.keys()):
    if res_dict_conf[el] == []:
      del res_dict_conf[el]

  # add right and left hand if they are not detected
  if 'right_hand' not in res_dict:
    res_dict['right_hand'] = absent
    res_dict_conf['right_hand'] = absent_conf
  else:
    pass

  if 'left_hand' not in res_dict:
    res_dict['left_hand']  = absent
    res_dict_conf['left_hand']  = absent_conf   
  else:
    pass

  if 'cardboard' not in res_dict:
    res_dict['cardboard'] = absent
    res_dict_conf['cardboard'] = absent_conf
  else:
    pass

  # return a dictionary of detected objects with bounding boxes info and label 
  # confidence is considered in res_dict_conf
  if confidence:
    return res_dict_conf
  else:
    return res_dict

def make_obj_list_h(detection_res, confidence):

  res_dict = {}
  res_dict_conf = {}
  lab_memory = []
  labels = {0: u'__background__', 1: u'person'}

  for i in range(len(detection_res)):

    if detection_res[i][4] >= confidence_thresh_person:
      k = detection_res[i][5]                   # 5 because the label is the sixth element 
      lab = labels[k+1]                         # k+1 because of the offset on 'labels'

      if lab in lab_memory:
        res_dict[lab + '_b'] = []
        res_dict[lab + '_b'].append(detection_res[i][0:4])
        res_dict_conf[lab + '_b'] = []
        res_dict_conf[lab + '_b'] = detection_res[i][0:5]
        lab_memory.append(lab + '_b')

      else:
        res_dict[lab] = []
        res_dict[lab].append(detection_res[i][0:4])
        res_dict_conf[lab] = []
        res_dict_conf[lab] = detection_res[i][0:5] 
        lab_memory.append(lab)
      
    else:
      pass
    # print('lab_memory')
    # print(lab_memory)

    #print(list(res_dict.keys()))

  # function for deleting empty keys from the dictionary
  for el in list(res_dict.keys()):
    if res_dict[el] == []:
      del res_dict[el]
  for el in list(res_dict_conf.keys()):
    if res_dict_conf[el] == []:
      del res_dict_conf[el]

  # print(res_dict)
  # rename person and person_b with right and left hand (based on bb positions)
  if 'person' in res_dict:

    print('controllo res dict')
    print(res_dict['person'])
    if res_dict['person'][0][0] < RHt:
      key = 'left_hand'
      res_dict[key] = res_dict.pop('person')
      res_dict_conf[key] = res_dict_conf.pop('person')
    else:
      key = 'right_hand'
      res_dict[key] = res_dict.pop('person')
      res_dict_conf[key] = res_dict_conf.pop('person')

  else:
    pass

  if 'person_b' in res_dict:

    print('controllo res dict b')
    print(res_dict['person_b'])
    if res_dict['person_b'][0][0] < RHt:
      key = 'left_hand'
      res_dict[key] = res_dict.pop('person_b')
      res_dict_conf[key] = res_dict_conf.pop('person_b')
    else:
      key = 'right_hand'
      res_dict[key] = res_dict.pop('person_b')
      res_dict_conf[key] = res_dict_conf.pop('person_b')

  else:
    pass

  # add right and left hand if they are not detected
  if 'right_hand' not in res_dict:
    res_dict['right_hand'] = absent
    res_dict_conf['right_hand'] = absent_conf
  else:
    pass

  if 'left_hand' not in res_dict:
    res_dict['left_hand']  = absent
    res_dict_conf['left_hand']  = absent_conf   
  else:
    pass

  if 'cardboard' not in res_dict:
    res_dict['cardboard'] = absent
    res_dict_conf['cardboard'] = absent_conf
  else:
    pass

  # return a dictionary of detected objects with bounding boxes info and label 
  # confidence is considered in res_dict_conf
  if confidence:
    return res_dict_conf
  else:
    return res_dict

# function for printing results 
def final_check(dictionary_res):

  # check if person is in the dictionary
  # print('dictionary check : right and left hands')
  # print(output_dict['right_hand'])
  # print(output_dict['left_hand'])

  # # compute IoU between persons (should be zero)
  # print('IoU between persons')
  # print(compute_IoU(output_dict['right_hand'], output_dict['left_hand']))

  # compute IoU between hands and cell-phone (will be cardboxes)
  print('IoU between right hand and cardboard')
  # print(output_dict['right_hand'])
  # print(output_dict['cardboard'])
  print(compute_IoU(output_dict['right_hand'], output_dict['cardboard']))

  # compute IoU between hands and cell-phone (will be cardboxes)
  print('IoU between left hand and cardboard')
  print(compute_IoU(output_dict['left_hand'], output_dict['cardboard']))

# function for evaluating grasp (for now just prints)
def grasp_eval(dictionary_res):

  # IoU with hands
  # print(output_dict['right_hand'])
  # print(output_dict['cardboard'])
  RhC_IOU = compute_IoU(output_dict['right_hand'], output_dict['cardboard'])
  LhC_IOU = compute_IoU(output_dict['left_hand'], output_dict['cardboard'])

  # print('computed intersection over union')
  # print(RhC_IOU)
  # print(LhC_IOU)
  # output the detected grasp configuration (the threshold can be changed)
  RG = (RhC_IOU >= grasp_th) & (RhC_IOU != 1)
  LG = (LhC_IOU >= grasp_th) & (LhC_IOU != 1)

  if RG & LG:
    print('grasped with both hands')
  else:
    if RG:
      print('grasped with right hand')
    elif LG:
      print('grasped with left hand')
    else:
      print('no grasp detected')

  return [RG, LG]

# build hand dict as expected in inverse_dynamics_node.cpp
def make_hand_dict(grasp_info, dict_res):
  hand_dictionary = {}
  # print(dict_res['right_hand'])
  # print(dict_res['left_hand'])
  
  if grasp_info[0] == 1:
    hand_dictionary['right_hand'] = dict_res['right_hand'][4]
  else: 
    hand_dictionary['right_hand'] = 0

  if grasp_info[1] == 1:
    hand_dictionary['left_hand'] = dict_res['left_hand'][4]
  else: 
    hand_dictionary['left_hand'] = 0


  return hand_dictionary

# funtion for merging two dictionaries with possible common elements
def Merge(dict_1, dict_2, conf):

  # these passages avoid that a null content for hands or cardboard 
  #(that is put in dictionary in case of no detection)
  # overwrites a valid detection info

  if conf:  # works with dictionary with confidence
    if dict_1['right_hand'][0] == absent_conf[0]:
      if dict_2['right_hand'][0] == absent_conf[0]:
        pass
      else:
        del dict_1['right_hand']
    else:
      del dict_2['right_hand']

    if (dict_1['left_hand'][0] == absent_conf[0]):
      if (dict_2['left_hand'][0] == absent_conf[0]):
        pass
      else:
        del dict_1['left_hand']
    else:
      del dict_2['left_hand']

    if (dict_1['cardboard'][0] == absent_conf[0]):
      if (dict_2['cardboard'][0] == absent_conf[0]):
        pass
      else:
        del dict_1['cardboard']
    else:
      del dict_2['cardboard']

  else: # works on dictionary without confidence
    if (dict_1['right_hand'][0][1] == absent[0][1]):
      if (dict_2['right_hand'][0][1] == absent[0][1]):
        pass
      else:
        del dict_1['right_hand']
    else:
      del dict_2['right_hand']

    if (dict_1['left_hand'][0][1] == absent[0][1]):
      if (dict_2['left_hand'][0][1] == absent[0][1]):
        pass
      else:
        del dict_1['left_hand']
    else:
      del dict_2['left_hand']

    # print(absent[0][1])
    # print(int(dict_1['cardboard'][0][1]))
    if (dict_1['cardboard'][0][1] == absent[0][1]):
      if (dict_2['cardboard'][0][1] == absent[0][1]):
        pass
      else:
        del dict_1['cardboard']
    else:
      del dict_2['cardboard']

  result = dict_1 | dict_2
  return result

# function for getting transition bools (variables to decide which is the current phase)
def get_transition_bools(dict, barcode):
  
  left_hand_check = [int(dict['left_hand'][0][0]), int(dict['left_hand'][0][1]), int(dict['left_hand'][0][2]), int(dict['left_hand'][0][3])]
  # print('left hand check', left_hand_check)
  # print('absent', absent[0])
  if left_hand_check == absent[0]:
    LH = 0
  else:
    LH = 1
  
  right_hand_check = [int(dict['right_hand'][0][0]), int(dict['right_hand'][0][1]), int(dict['right_hand'][0][2]), int(dict['right_hand'][0][3])]  
  if right_hand_check == absent[0]:
    RH = 0
  else:
    RH = 1
  
  cardboard_check = [int(dict['cardboard'][0][0]), int(dict['cardboard'][0][1]), int(dict['cardboard'][0][2]), int(dict['cardboard'][0][3])]
  if cardboard_check == absent[0]: 
    CB = 0
  else:
    CB = 1
  
  if barcode in codes_list:
    # print('barcode', barcode)
    bc = 1
  else:
    bc = 0

  bool_res_vec = [LH, RH, CB, bc]
  # print('bool results', bool_res_vec)

  return bool_res_vec

# function for determining the current state given the bool vector 
def get_state(bool_vec, act_state, count):

  cur_state = act_state

  B = bool_vec[3] # barcode
  L = bool_vec[0] # left hand
  R = bool_vec[1] # right hand
  C = bool_vec[2] # cardboard
  H = L|R         # hand

  if (act_state == 'FREE') & ((B & H & C) | (B & H)):
    cur_state = 'LOAD'
    count = free_val 

  if (act_state == 'FREE') & (not H):
    cur_state = 'FREE'
    count = free_val 

  if (act_state == 'LOAD') & ((B & H & C) | (B & H) | (H & C)):
    cur_state = 'LOAD'
    count = free_val 
  else:
  # if (act_state == 'LOAD') & (not H):
    count = count - 1
    if count == 0:
      cur_state = 'FREE'
      count = free_val 

  return cur_state, count

# function for drawing a plot of the bool val that identifies the state during the acquisition
def print_state(st_bin):
  plt.rcParams["figure.figsize"] = [10, 3]
  plt.rcParams["figure.autolayout"] = True
  x = range(0, len(st_bin))
  y = st_bin
  # print('x', x)
  # print('y', y)
  plt.title("state report")
  plt.plot(x, y, color="red")
  plt.savefig("state_report.png")

# change the brightness of the image
def change_brightness(img, value=30):
  hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
  h, s, v = cv2.split(hsv)
  v = cv2.add(v,value)
  v[v > 255] = 255
  v[v < 0] = 0
  final_hsv = cv2.merge((h, s, v))
  img = cv2.cvtColor(final_hsv, cv2.COLOR_HSV2BGR)
  return img

def adjust_contrast_brightness(img, contrast:float=1.0, brightness:int=0):
    """
    Adjusts contrast and brightness of an uint8 image.
    contrast:   (0.0,  inf) with 1.0 leaving the contrast as is
    brightness: [-255, 255] with 0 leaving the brightness as is
    """
    brightness += int(round(255*(1-contrast)/2))
    return cv2.addWeighted(img, contrast, img, 0, brightness)

## undistort 1920
# cameraMatrix = np.matrix('1.22448863e+03, 0.00000000e+00, 9.69595184e+02; 0.00000000e+00, 1.22448863e+03, 5.34805174e+02; 0.00000000e+00, 0.00000000e+00, 1.00000000e+00')
# distCoeffs = np.array([1.13042158e+01, -1.77005220e+01,  6.33404659e-04,  2.73997541e-03,
# 7.16995994e-01,  1.19043256e+01, -1.42615761e+01, -5.07101297e+00,
# 0.00000000e+00,  0.00000000e+00,  0.00000000e+00,  0.00000000e+00,
# 0.00000000e+00,  0.00000000e+00])

# undistort 640
# cameraMatrix = np.matrix('546.40287546,   0,         321.66587865; 0,         546.40287546, 238.34026709;0, 0, 1')
# distCoeffs= np.array([-7.87844579e+00,  1.42947106e+01, -4.53613506e-04,  2.41497462e-04,
#    5.02589511e+00, -7.46585884e+00,  1.09203535e+01,  1.19364733e+01,
#    0.00000000e+00,  0.00000000e+00,  0.00000000e+00,  0.00000000e+00,
#    0.00000000e+00,  0.00000000e+00])

# CAPTURE CAMERA
# cap = cv2.VideoCapture(0)

# CAPTURE MP4 FILE
# cap = cv2.VideoCapture('/home/biomech/catkin_ws/src/inail_vision_biomech/data/EXP_20_03_23/002.mp4')

# if not cap.isOpened():
# 	print("Cannot open camera")
# 	exit()

# r, frame = cap.read()
# print('Resolution: ' + str(frame.shape[0]) + ' x ' + str(frame.shape[1]))

# used to record the time when we processed last frame
# rev_frame_time = 0
# used to record the time at which we processed current frame
# new_frame_time = 0

# # import barcode method
bd = cv2.barcode.BarcodeDetector()

# # import pre-trained model
# PERSON DETECTION (hands)
model_h = YOLO("yolov8n.pt")
# model = YOLO("yolov8n.pt")

# CARDBOARD DETECTION
# model_C = YOLO("/home/biomech/catkin_ws/src/inail_vision_biomech/net_temp/msi_cardboard_6500/detect/cardboard6500_pretrain_N/weights/best.pt")
model_c = YOLO("/home/biomech/catkin_ws/src/inail_vision_biomech/net_temp/msi_cardboard_6500/detect/cardboard6500_pretrain_N/weights/best.pt")

# open the json files
# grasp_file_name = "/home/biomech/catkin_ws/src/inail_vision_biomech/data/" + "grasps.json"
# pred_file_name = "/home/biomech/catkin_ws/src/inail_vision_biomech/data/" + "prediction.json"

# # open the json files to be written
# grasp_fp = open(grasp_file_name, 'w+')
# pred_fp = open(pred_file_name, 'w+')

# binary vector for recording the state during the test
# state_bin = []

# test_pic = 'pic' + str(ID)

#####################
# la picture perfetta è la pic4photo/picdef21.png
#####################

###################### 31 top con cartone aperto (usa range (31, 32) nel for sottostante per vederla)

###################### 134, 201 top con cartone chiuso

for i in range(201, 202):

  # READ IMAGE
  img = cv2.imread("/home/biomech/catkin_ws/src/inail_vision_biomech/pic4photo/lastN/NEWpic" +str(i) + ".png", 1) 

  # alpha = 2 # Contrast control (1.0-3.0)
  # beta = 0 # Brightness control (0-100)

  # img = cv2.convertScaleAbs(img, alpha=alpha, beta=beta)
  # img = change_brightness(img, value=-20) #decreases

  ######  # img = adjust_contrast_brightness(img, 1.2, 20)

  # cv2.imshow('image', img)
  image = np.asarray(img)
  image_code = img

  # Read the bar code
  ret_bc, barcode, _, points = bd.detectAndDecode(image)
  # print(int(barcode[0]))
  print(ret_bc)
  if ret_bc:
    print('barcode detected in the picture', i)

  # display barcode bounding box
  if ret_bc:
    frame = cv2.polylines(image, points.astype(int), True, (0, 255, 0), 3)

  # # Capture frame-by-frame
  # ret, frame = cap.read()

  # # if video finished or no Video Input
  # if not ret:
  #   print("Can't receive frame (stream end?). Exiting ...")
    
  # undistort 1920 1080
  # imgUnd = cv2.undistort(frame, cameraMatrix, distCoeffs, None)    

  # time when we finish processing for this frame
  # new_frame_time = time.time()
  # fps = 1/(new_frame_time-prev_frame_time)
  # prev_frame_time = new_frame_time

  # Read the bar code
  # ret_bc, decoded_info, _, points = bd.detectAndDecode(img)
  # give a default (not significant) value to detected info in case of no detection
  # if decoded_info == ():
  #   decoded_info = ('1')

  # imgUnd = cv2.resize(imgUnd, (640, 480), interpolation = cv2.INTER_LINEAR) 
  # OpenCV reads images in BGR color format by default. 
  # frame_RGB = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

  # Display the resulting frame with fps
  # cv2.putText(frame, str(int(fps)), (7, 70), cv2.FONT_HERSHEY_SIMPLEX, 2, (100, 255, 0), 3, cv2.LINE_AA)

  # display bounding box
  if ret_bc:
    imgUnd = cv2.polylines(image, points.astype(int), True, (0, 255, 0), 3)
    # print('BARCODE', decoded_info[0])

  # results = model.predict(imgUnd, show = True, classes = 0)
  results_c = model_c.predict(image, classes = 0)
  results_h = model_h.predict(image, classes = 0)

  # print(results_c[0].boxes.boxes)
  print(results_h[0].boxes.boxes)

  # print(results[0].boxes.boxes)
  plot_bboxes(image, results_c[0].boxes.boxes, results_h[0].boxes.boxes, score=False, conf=0.4)
  # the 0 as second argument makes the dictionary without confidence for each detection
  # output_dict_c = make_obj_list_c((results_c[0].boxes.boxes).cpu().numpy(), 0)
  # # print('output dictionary cardboards')
  # # print(output_dict_c)
  # output_dict_h = make_obj_list_h((results_h[0].boxes.boxes).cpu().numpy(), 0)
  # # print('output dictionary human')
  # # print(output_dict_h)
  # output_dict = Merge(output_dict_c, output_dict_h, 0)
  # print('output dictionary')
  # print(output_dict)
  # print(output_dict['left_hand'])
  # print(output_dict['right_hand'])
  # print(output_dict['cardboard'])

  # the 1 as second argument makes the dictionary with confidence for each detection
  # output_dict_conf_c = make_obj_list_c((results_c[0].boxes.boxes).cpu().numpy(), 1)
  # # print('output dictionary with confidence cardboards')
  # # print(output_dict_conf_c)
  # output_dict_conf_h = make_obj_list_h((results_h[0].boxes.boxes).cpu().numpy(), 1)
  # # print('output dictionary with confidence human')
  # # print(output_dict_conf_h)
  # output_dict_conf = Merge(output_dict_conf_h, output_dict_conf_c, 1)
  # print('output dictionary with confidence')
  # print(output_dict_conf)

  # evaluate the grasp (laft, right or both)
  # ATTENTION: all the objects of interest are surely in the dictionary, 
  # because make_obj_list fills the output_dict with 
  # null vectors (absent or absent_conf) in case of no-detection
  # 1 --> grasp
  # 0 --> no grasp
  # grasp_case = grasp_eval(output_dict)

  # hand_dict = make_hand_dict(grasp_case, output_dict_conf)

  # # # check results and IoUs, contains useful prints for debug 
  # # final_check(output_dict)

  # # # bool values that will determine the state of the operator based on the detections
  # bool_vec = get_transition_bools(output_dict, decoded_info[0])

  # # # determine the transition (or not) of the state given the bool values (if the global var to_FREE keeps track)
  # state, to_FREE = get_state(bool_vec, state, to_FREE)

  # # # write json given the determined state
  # write_json(state)

  # current_time = datetime.now()
  # time_dict = {'day': current_time.day, 'month': current_time.month, 'year': current_time.year, 'hour': current_time.hour, 'minute': current_time.minute, 'seconds':current_time.second, 'milliseconds': int(current_time.microsecond/1000)}

  # if state == 'FREE':
  #   state_bin.append(0)
  #   print(state)
  #   # build the grasp_dict and prediction_dicrt and write grasp and pred info into the json file
  #   grasp_dict = {"frame name": str(test_pic)}
  #   grasp_dict["detected objects"] =  []

  #   grasp_dict["detected objects"].append({"name":'NOTHING', "left grip": 0, "right grip": 0})
  #   grasp_dict['time'] = time_dict

  #   mega_dictionary = {"frame name": grasp_dict["frame name"], 'cardboard':[0, 0, 0, 0, 0], 'right hand': 0, 'left hand': 0, 'time': time_dict}

  #   grasp_json_string = json.dumps(grasp_dict) + "\n"
  #   grasp_fp.write(grasp_json_string)

  #   predictions_json_string = json.dumps(mega_dictionary) + "\n"
  #   pred_fp.write(predictions_json_string)

  # else:
  #   state_bin.append(1)
  #   print(state)
  #   grasp_dict = {"frame name": str(test_pic)}
  #   grasp_dict["detected objects"] =  []

  #   grasp_dict["detected objects"].append({"name": '036000291452', "left grip": 1, "right grip": 1})

  #   grasp_dict['time'] = time_dict

  #   mega_dictionary = {"frame name": '036000291452', 'cardboard':[int(output_dict_conf['cardboard'][4]), int(output_dict_conf['cardboard'][0]), int(output_dict_conf['cardboard'][1]), int(output_dict_conf['cardboard'][2]), int(output_dict_conf['cardboard'][3])], 'right hand': int(hand_dict['right_hand']*100), 'left hand': int(hand_dict['left_hand']*100), 'time': time_dict}

  #   grasp_json_string = json.dumps(grasp_dict) + "\n"
  #   grasp_fp.write(grasp_json_string)

  #   predictions_json_string = json.dumps(mega_dictionary) + "\n"
  #   pred_fp.write(predictions_json_string)

  time.sleep(1)

  if cv2.waitKey(1) == ord('q'):
    print_state(state_bin)


while True:
  if cv2.waitKey(1) == ord('q'):
    cv2.destroyAllWindows()

# cv2.namedWindow('camera', cv2.WINDOW_AUTOSIZE)
# cv2.imshow('camera', imgUnd)
# if cv2.waitKey(1) == ord('q'):
#   print_state(state_bin)
#   break

# When everything done, release the capture
# cap.release()

# print_state(state_bin)

#draw a plot for checking the state prediction
# print_state_(state_bin)

##############################################
# comodo comando di lancio nodo dinamica inversa
# rosrun inail_human_biomech inverse_dynamics_node -o 0 --bvh 002.bvh --fld 1 --grasp_json /home/biomech/catkin_ws/src/inail_vision_biomech/data/grasps.json
# deve essere però messo il bvh file del moto, quello del joint map lo acquisisce da solo

# x =[-3.727109    ,  101.0307 ,    -150.0105  ,     130.386   ,   6.618218   ,  -0.928107    ,  2.420988  ,   -3.137538 ,     0.724966  ,     1.04585    , -7.216907   ,   0.341056  ,    1.037824  ,   -1.397437   ,   0.447251    ,    0.8138 ,      4.78926,      0.338994 ,      0.75305,      14.75525,     -0.387831,       1.55984   ,  -8.617295     , -1.01386     , 3.323339      ,4.430574     , 8.500019  ,   -6.104814 ,    -13.40558  ,      78.516 ,     -2.07078 ,     13.12772  ,    0.659744 ,      0.46333 ,     3.308702     , 1.996316  ,   -0.373691  ,    6.190038      ,-12.2086   ,   4.024964  ,   -11.15467,     -79.89877   ,   3.018877    ,  8.236985   ,   0.496543   ,   3.061747     , 0.629877  ,   -0.001974  ,   -5.346613  ,   -4.146553   ,  -1.893479  ,   -0.268091    ,  0.155425,     -0.108238,     -9.991265    , -2.304775  ,    1.372597   ,   5.635203     , -3.16669     , 4.230129 ,    -0.299185  ,   -2.043312,    -0.086573 ,     7.257006   ,  -2.474827   ,  -4.453944    ,-0.3285337  , -0.06599472 ,    0.5032397  ,    1.133189     ,   -1.994   ,  -0.299976  ,   -1.108471 ,    1.233501     , 0.324934  ,  -0.5053996   ,  0.5483561  ,   0.1312695    ,  -0.50036  ,   0.5490761 ,   0.07991361  ,  -0.3693305    , 0.4115671 ,   0.05831533  ,   0.3388529   , -0.9292057  ,  -0.1665467   ,   0.712983   ,  -1.717303,    -0.4566835    ,-0.4144468   ,   -2.99784 ,    -3.280298   ,   1.177346  ,   0.5898728  ,    3.649148   ,  0.1444684    ,  1.095992   ,  0.1099112 ,   0.05831533,  -0.004319654  ,  -0.2282217  ,   0.7700984 ,     -3.37221   ,   3.011039 ,     2.057595 ,     2.109431  ,    -5.11975 ,   -0.1970242      ,4.516199  , -0.09167267  ,   0.3458123  ,   0.4725222  ,   0.6030718  ,   0.3141349  ,    2.259179  ,    1.113991   ,  -2.035277  ,  -0.6539477   ,  -1.922726   ,  0.4185265 ,   -0.2922966  ,   0.9644828   ,   -2.99688  ,    1.527478   ,  0.4197264   ,   1.149748  ,   0.3321334 ,    0.8384929 ,    0.9488841  ,  -0.3770098   , -0.3414927  ,   0.000000    , 0.000000 ,    0.000000 ,    0.000000  ,   0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000,     0.000000    , 0.000000    , 0.000000,     20             , 3     ,      2023       ,      17       ,      25      ,       56    ,    302.167]
