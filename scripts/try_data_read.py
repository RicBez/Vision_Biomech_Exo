#!/usr/bin/env python3

import numpy as np
import cv2
import torch
import matplotlib.pyplot as plt
from ultralytics import YOLO
from ultralytics.yolo.utils.plotting import Annotator
from datetime import datetime
import json

torch.cuda.empty_cache()

# null bounding boxes info for non detected objects
absent = [0, 0, 0, 0]
absent_conf = [0, 0, 0, 0, 0]

# import pre-trained model

# PERSON DETECTION (hands)
# model_H = YOLO("yolov8l.pt")

# CARDBOARD DETECTION
model_C = YOLO("/home/biomech/catkin_ws/src/inail_vision_biomech/net_temp/msi_cardboard_6500/detect/cardboard6500_pretrain_N/weights/best.pt")

# right hand x threshold (if the x1 of the bb of the predicted 'person' is below 10, it is the right hand)
RHt = 10

# grasping IoU threshold
grasp_th = 0.07 # considering that in the sample picture the left hand has IoU = 0.13 just because the 'phone' is way bigger then the hand box

# ID of the picture
data_folder = 'ric_lab'
test_pic = '150'  # 1 for only box #150 for both hands

labels = {0: u'__background__', 1: u'person', 2: u'bicycle',3: u'car', 4: u'motorcycle', 5: u'airplane', 6: u'bus', 7: u'train', 8: u'truck', 9: u'boat', 10: u'traffic light', 11: u'fire hydrant', 12: u'stop sign', 13: u'parking meter', 14: u'bench', 15: u'bird', 16: u'cat', 17: u'dog', 18: u'horse', 19: u'sheep', 20: u'cow', 21: u'elephant', 22: u'bear', 23: u'zebra', 24: u'giraffe', 25: u'backpack', 26: u'umbrella', 27: u'handbag', 28: u'tie', 29: u'suitcase', 30: u'frisbee', 31: u'skis', 32: u'snowboard', 33: u'sports ball', 34: u'kite', 35: u'baseball bat', 36: u'baseball glove', 37: u'skateboard', 38: u'surfboard', 39: u'tennis racket', 40: u'bottle', 41: u'wine glass', 42: u'cup', 43: u'fork', 44: u'knife', 45: u'spoon', 46: u'bowl', 47: u'banana', 48: u'apple', 49: u'sandwich', 50: u'orange', 51: u'broccoli', 52: u'carrot', 53: u'hot dog', 54: u'pizza', 55: u'donut', 56: u'cake', 57: u'chair', 58: u'couch', 59: u'potted plant', 60: u'bed', 61: u'dining table', 62: u'toilet', 63: u'tv', 64: u'laptop', 65: u'mouse', 66: u'remote', 67: u'keyboard', 68: u'cell phone', 69: u'microwave', 70: u'oven', 71: u'toaster', 72: u'sink', 73: u'refrigerator', 74: u'book', 75: u'clock', 76: u'vase', 77: u'scissors', 78: u'teddy bear', 79: u'hair drier', 80: u'toothbrush'}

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

def plot_bboxes(image, boxes, labels=[], colors=[], score=True, conf=None):
  #Define COCO Labels
  if labels == []:
    labels = {0: u'__background__', 1: u'person', 2: u'bicycle',3: u'car', 4: u'motorcycle', 5: u'airplane', 6: u'bus', 7: u'train', 8: u'truck', 9: u'boat', 10: u'traffic light', 11: u'fire hydrant', 12: u'stop sign', 13: u'parking meter', 14: u'bench', 15: u'bird', 16: u'cat', 17: u'dog', 18: u'horse', 19: u'sheep', 20: u'cow', 21: u'elephant', 22: u'bear', 23: u'zebra', 24: u'giraffe', 25: u'backpack', 26: u'umbrella', 27: u'handbag', 28: u'tie', 29: u'suitcase', 30: u'frisbee', 31: u'skis', 32: u'snowboard', 33: u'sports ball', 34: u'kite', 35: u'baseball bat', 36: u'baseball glove', 37: u'skateboard', 38: u'surfboard', 39: u'tennis racket', 40: u'bottle', 41: u'wine glass', 42: u'cup', 43: u'fork', 44: u'knife', 45: u'spoon', 46: u'bowl', 47: u'banana', 48: u'apple', 49: u'sandwich', 50: u'orange', 51: u'broccoli', 52: u'carrot', 53: u'hot dog', 54: u'pizza', 55: u'donut', 56: u'cake', 57: u'chair', 58: u'couch', 59: u'potted plant', 60: u'bed', 61: u'dining table', 62: u'toilet', 63: u'tv', 64: u'laptop', 65: u'mouse', 66: u'remote', 67: u'keyboard', 68: u'cell phone', 69: u'microwave', 70: u'oven', 71: u'toaster', 72: u'sink', 73: u'refrigerator', 74: u'book', 75: u'clock', 76: u'vase', 77: u'scissors', 78: u'teddy bear', 79: u'hair drier', 80: u'toothbrush'}
  #Define colors
  if colors == []:
    #colors = [(6, 112, 83), (253, 246, 160), (40, 132, 70), (205, 97, 162), (149, 196, 30), (106, 19, 161), (127, 175, 225), (115, 133, 176), (83, 156, 8), (182, 29, 77), (180, 11, 251), (31, 12, 123), (23, 6, 115), (167, 34, 31), (176, 216, 69), (110, 229, 222), (72, 183, 159), (90, 168, 209), (195, 4, 209), (135, 236, 21), (62, 209, 199), (87, 1, 70), (75, 40, 168), (121, 90, 126), (11, 86, 86), (40, 218, 53), (234, 76, 20), (129, 174, 192), (13, 18, 254), (45, 183, 149), (77, 234, 120), (182, 83, 207), (172, 138, 252), (201, 7, 159), (147, 240, 17), (134, 19, 233), (202, 61, 206), (177, 253, 26), (10, 139, 17), (130, 148, 106), (174, 197, 128), (106, 59, 168), (124, 180, 83), (78, 169, 4), (26, 79, 176), (185, 149, 150), (165, 253, 206), (220, 87, 0), (72, 22, 226), (64, 174, 4), (245, 131, 96), (35, 217, 142), (89, 86, 32), (80, 56, 196), (222, 136, 159), (145, 6, 219), (143, 132, 162), (175, 97, 221), (72, 3, 79), (196, 184, 237), (18, 210, 116), (8, 185, 81), (99, 181, 254), (9, 127, 123), (140, 94, 215), (39, 229, 121), (230, 51, 96), (84, 225, 33), (218, 202, 139), (129, 223, 182), (167, 46, 157), (15, 252, 5), (128, 103, 203), (197, 223, 199), (19, 238, 181), (64, 142, 167), (12, 203, 242), (69, 21, 41), (177, 184, 2), (35, 97, 56), (241, 22, 161)]
    colors = [(89, 161, 197),(67, 161, 255),(19, 222, 24),(186, 55, 2),(167, 146, 11),(190, 76, 98),(130, 172, 179),(115, 209, 128),(204, 79, 135),(136, 126, 185),(209, 213, 45),(44, 52, 10),(101, 158, 121),(179, 124, 12),(25, 33, 189),(45, 115, 11),(73, 197, 184),(62, 225, 221),(32, 46, 52),(20, 165, 16),(54, 15, 57),(12, 150, 9),(10, 46, 99),(94, 89, 46),(48, 37, 106),(42, 10, 96),(7, 164, 128),(98, 213, 120),(40, 5, 219),(54, 25, 150),(251, 74, 172),(0, 236, 196),(21, 104, 190),(226, 74, 232),(120, 67, 25),(191, 106, 197),(8, 15, 134),(21, 2, 1),(142, 63, 109),(133, 148, 146),(187, 77, 253),(155, 22, 122),(218, 130, 77),(164, 102, 79),(43, 152, 125),(185, 124, 151),(95, 159, 238),(128, 89, 85),(228, 6, 60),(6, 41, 210),(11, 1, 133),(30, 96, 58),(230, 136, 109),(126, 45, 174),(164, 63, 165),(32, 111, 29),(232, 40, 70),(55, 31, 198),(148, 211, 129),(10, 186, 211),(181, 201, 94),(55, 35, 92),(129, 140, 233),(70, 250, 116),(61, 209, 152),(216, 21, 138),(100, 0, 176),(3, 42, 70),(151, 13, 44),(216, 102, 88),(125, 216, 93),(171, 236, 47),(253, 127, 103),(205, 137, 244),(193, 137, 224),(36, 152, 214),(17, 50, 238),(154, 165, 67),(114, 129, 60),(119, 24, 48),(73, 8, 110)]
  
  #plot each boxes
  for box in boxes:
    #add score in label if score=True
    if score :
      label = labels[int(box[-1])+1] + " " + str(round(100 * float(box[-2]),1)) + "%"
    else :
      label = labels[int(box[-1])+1]
    #filter every box under conf threshold if conf threshold setted
    if conf :
      if box[-2] > conf:
        color = colors[int(box[-1])]
        box_label(image, box, label, color)
    else:
      color = colors[int(box[-1])]
      box_label(image, box, label, color)

  #show image
  cv2.imshow('image', image) #if used in Python

# computation of IoU
def compute_IoU(boxA, boxB):

	# determine the (x, y)-coordinates of the intersection rectangle
	xA = max(boxA[0][0], boxB[0][0])
	yA = max(boxA[0][1], boxB[0][1])
	xB = min(boxA[0][2], boxB[0][2])
	yB = min(boxA[0][3], boxB[0][3])

	# compute the area of intersection rectangle
	interArea = max(0, xB - xA + 1) * max(0, yB - yA + 1)

	# compute the area of both the predictions rectangles
	boxAArea = (boxA[0][2] - boxA[0][0] + 1) * (boxA[0][3] - boxA[0][1] + 1)
	boxBArea = (boxB[0][2] - boxB[0][0] + 1) * (boxB[0][3] - boxB[0][1] + 1)

	# compute the intersection over union by taking the intersection
	# area and dividing it by the sum of predictions areas - the interesection area
	iou = interArea / float(boxAArea + boxBArea - interArea)

	# return the intersection over union value
	return iou

# from results to dictionary of detected objects (conf >= 70)
# if 'confidence' is 1 --> dicitonary with confidence included
def make_obj_list(detection_res, confidence):

  res_dict = {}
  res_dict_conf = {}
  lab_memory = []

  for i in range(len(detection_res)):
    #print(detection_res[i])

    if detection_res[i][4] >= 0.7:
      k = detection_res[i][5]                   # 5 because the label is the sixth element 
      lab = labels[k+1]                         # k+1 because of the offset on 'labels'
      #print(lab) 

      if lab in lab_memory:
        res_dict[lab + '_b'] = []
        res_dict[lab + '_b'].append(detection_res[i][0:4])
        res_dict_conf[lab + '_b'] = detection_res[i][0:5] 
      else:
        res_dict[lab] = []
        res_dict[lab].append(detection_res[i][0:4])
        res_dict_conf[lab] = detection_res[i][0:5] 

      lab_memory.append(lab)
    else:
      pass

  # rename person and person_b with right and left hand (based on bb positions)
  if 'person' in res_dict:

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

  # ATTENTION : this block must be corrected ---------------------------------------
  # when yolo gets the cardboxes 
  # in order to avoid problems, the detection of cellphone or book
  # is considered, just because the sampled box is recognized as 
  # such objects from yolo
  if 'cell phone' not in res_dict:
    if 'book' in res_dict:
      res_dict['cell phone'] = res_dict.pop('book')
      res_dict_conf['cell phone'] = res_dict_conf.pop('book')
    else:
      res_dict['cell phone'] = absent
      res_dict_conf['cell phone'] = absent_conf
  else:
    pass

  # return a dictionary of detected objects with bounding boxes info and label 
  # confidence is considered in res_dict_conf
  # print(res_dict_conf)
  if confidence:
    return res_dict_conf
  else:
    return res_dict

# function for printing results 
def final_check(dictionary_res):

  # check if person is in the dictionary
  print('dictionary check : right and left hands')
  print(output_dict['right_hand'])
  print(output_dict['left_hand'])

  # # compute IoU between persons (should be zero)
  # print('IoU between persons')
  # print(compute_IoU(output_dict['right_hand'], output_dict['left_hand']))

  # compute IoU between hands and cell-phone (will be cardboxes)
  print('IoU between right hand and phone')
  print(compute_IoU(output_dict['right_hand'], output_dict['cell phone']))

  # compute IoU between hands and cell-phone (will be cardboxes)
  print('IoU between left hand and phone')
  print(compute_IoU(output_dict['left_hand'], output_dict['cell phone']))

# function for evaluating grasp (for now just prints)
def grasp_eval(dictionary_res):

  # IoU with hands
  RhCP_IOU = compute_IoU(output_dict['right_hand'], output_dict['cell phone'])
  LhCP_IOU = compute_IoU(output_dict['left_hand'], output_dict['cell phone'])

  # output the detected grasp configuration (the threshold can be changed)
  RG = (RhCP_IOU >= grasp_th)
  LG = (LhCP_IOU >= grasp_th)

  if RG & LG:
    print('grasped with both hands')
  else:
    if RG:
      print('grasped with right hand')
    if LG:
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
    pass

  if grasp_info[1] == 1:
    hand_dictionary['left_hand'] = dict_res['left_hand'][4]
  else: 
    pass

  return hand_dictionary

# import barcode method
bd = cv2.barcode.BarcodeDetector()

# reads image
img = cv2.imread("/home/biomech/catkin_ws/src/inail_vision_biomech/data/" + str(data_folder) + "/pic" + str(test_pic) + ".png", 1) 
# cv2.imshow('image', img)
image = np.asarray(img)
image_code = img

################### undistort (UNCOMMENT ONLY IF VIDEO IS DISTORTED)

cameraMatrix = np.matrix('546.40287546,0,321.66587865; 0,546.40287546, 238.34026709; 0,0,1')

distCoeffs = np.array([-7.87844579e+00,  1.42947106e+01, -4.53613506e-04,  2.41497462e-04,
5.02589511e+00, -7.46585884e+00, 1.09203535e+01,  1.19364733e+01,
0.00000000e+00,  0.00000000e+00,  0.00000000e+00,  0.00000000e+00,
0.00000000e+00,  0.00000000e+00])

image = cv2.undistort(image, cameraMatrix, distCoeffs, None)

####################################################################

# Read the bar code
ret_bc, barcode, _, points = bd.detectAndDecode(image)
print(int(barcode[0]))
print(ret_bc)

# display barcode bounding box
if ret_bc:
  frame = cv2.polylines(image, points.astype(int), True, (0, 255, 0), 3)
		
# cv2.imshow('frame RGB', image)
results = model.predict(image)

plot_bboxes(image, results[0].boxes.boxes, score=True, conf=0.85)

#print(results[0].boxes.cpu().numpy())
#print(len((results[0].boxes.boxes).cpu().numpy()))

# the 0 as second argument makes the dictionary without confidence for each detection
output_dict = make_obj_list((results[0].boxes.boxes).cpu().numpy(), 0)
print('output dictionary')
print(output_dict['cell phone'][0])

# the 1 as second argument makes the dictionary with confidence for each detection
output_dict_conf = make_obj_list((results[0].boxes.boxes).cpu().numpy(), 1)
print('output dictionary with confidence')
print(output_dict_conf['cell phone'])

# evaluate the grasp (laft, right or both)
# ATTENTION: all the objects of interest are surely in the dictionary, 
# because make_obj_list fills the output_dict with 
# null vectors (absent or absent_conf) in case of no-detection
# 1 --> grasp
# 0 --> no grasp
grasp_case = grasp_eval(output_dict)

hand_dict = make_hand_dict(grasp_case, output_dict_conf)

# check results and IoUs, contains useful prints for debug 
final_check(output_dict)

# build the grasp_dict and prediction_dicrt and 
# write grasp and pred info into the json file
grasp_dict = {"frame name": 'pic' + str(test_pic)}
grasp_dict["detected objects"] =  []

grasp_dict["detected objects"].append({"name": int(barcode[0]), "left grip": int(grasp_case[1]), "right grip": int(grasp_case[0])})

current_time = datetime.now()
time_dict = {'day': current_time.day, 'month': current_time.month, 'year': current_time.year, 'hour': current_time.hour, 'minute': current_time.minute, 'seconds':current_time.second, 'milliseconds': int(current_time.microsecond/1000)}
grasp_dict['time'] = time_dict

# print(grasp_dict)

mega_dictionary = {"frame name": grasp_dict["frame name"], 'cell phone':[int(output_dict_conf['cell phone'][4]), int(output_dict['cell phone'][0][0]), int(output_dict['cell phone'][0][1]), int(output_dict['cell phone'][0][2]), int(output_dict['cell phone'][0][3])], 'right hand': int(hand_dict['right_hand']*100), 'left hand': int(hand_dict['left_hand']*100), 'time': time_dict}
print('mega dictionary')
print(mega_dictionary)

grasp_json_string = json.dumps(grasp_dict) + "\n"

grasp_file_name = "/home/biomech/catkin_ws/src/inail_vision_biomech/data/" + "grasps.json"
grasp_fp = open(grasp_file_name, 'w+')
grasp_fp.write(grasp_json_string)

predictions_json_string = json.dumps(mega_dictionary) + "\n"

pred_file_name = "/home/biomech/catkin_ws/src/inail_vision_biomech/data/" + "prediction.json"
pred_fp = open(pred_file_name, 'w+')
pred_fp.write(predictions_json_string)

while True:
  if cv2.waitKey(1) == ord('q'):
    cv2.destroyAllWindows()

cv2.waitKey(0)
cv2.destroyAllWindows()
