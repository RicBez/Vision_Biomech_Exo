import cv2
import pydarknet
import glob
import numpy as np
import os
## @package auxiliary_functions.py
#  Documentation for this module.
#
#  More details.

'''
Auxiliary functions for video recording and processing
'''
## This function draws rectangle around a dected object in an image.
#
#  \param img is a cv2 image (numpy array)
#  \param class_name the name of the object's class
# \param fl_score a float containing the score for the class
# \param box is a tuple containing the bounds for the box
def draw_rectangle(img, class_name, fl_score, box, show_score=False):
# nn_output is a 
# img is a numpy array obtained with cv2.imread()
	score = '  %.2f' % fl_score	# float 
	x, y, w, h = box	# tuple with bounds

	left = int(x - w/2)
	top = int(y - h/2)
	right = int(x + w/2)
	bottom = int(y + h/2) 

	p1 = (left, top)
	p2 = (right, bottom)
	cv2.rectangle(img, p1, p2, (0,255,0), 3)

	### Draw box title
	font = cv2.FONT_HERSHEY_SIMPLEX
	font_scale = 0.6
	text = class_name
	if show_score:
		text = text + score
	rectangle_bgr = (0,255,0)

	# get the width and height of the text box
	(text_width, text_height) = cv2.getTextSize(text, font, fontScale=font_scale, thickness=1)[0]
	# set the text start position
	text_offset_x = left

	if top < 20:
		text_offset_y = top + 18
	else:
		text_offset_y = top
	# make the coords of the box with a small padding of two pixels
	box_coords = ((text_offset_x, text_offset_y), (text_offset_x + text_width - 2, text_offset_y - text_height - 2))
	cv2.rectangle(img, box_coords[0], box_coords[1], rectangle_bgr, cv2.FILLED)
	cv2.putText(img, text, (text_offset_x, text_offset_y), font, fontScale=font_scale, color=(0, 0, 0), thickness=1)

## This function performs image detection on all images in data_folder
# \param datacfg path to yolo .data file
# \param cfgfile path to yolo configuration file
# \param weightfile path to the file containing the Yolo NN weights
# \param data_folder path to the folder containing the images
# \param output_folder path to the folder where the results will be stored
# \param thresh threshold for image detection
# \param hier_thresh threshold for image detection
# \param file_type image file type: .jpg, .png etc...
def detect_all_images(datacfg, cfgfile, weightfile, data_folder, output_folder, thresh, hier_thresh, file_type = '*.*'):
	net = pydarknet.Detector(bytes(cfgfile, encoding="utf-8"), 
					bytes(weightfile, encoding="utf-8"), 
					0,
					bytes(datacfg, encoding="utf-8"))

	# Process all images in the folder
	pattern = data_folder + file_type
	f = open(output_folder + "results.txt", "w+")
	count = 1

	for filename in glob.glob(pattern):		# check all images in data_folder
		print("%d of %d" % (count, len(glob.glob(pattern))))
		image_name = filename.replace(data_folder, '')
		f.write(image_name + '\n')
		img = cv2.imread(filename)
		img2 = pydarknet.Image(img)
		
		# Detection
		outputs = net.detect(img2, thresh, hier_thresh)

		# Draw boxes and save image
		for output in outputs:
			draw_rectangle(img, output)
			print(output, file = f)
		cv2.imwrite(output_folder + image_name, img)
		f.write('\n\n')
		count += 1
	
	f.close()

## This function process one or more videos and creates a video output with bounded boxes
# \param source_videos is a list of all source videos
# \param fourcc see opencv documentation
# \param fps frames per second of the output video
# \param datacfg path to yolo .data file
# \param cfgfile path to yolo configuration file
# \param weightfile path to the file containing the Yolo NN weights
# \param thresh threshold for image detection
# \param hier_thresh threshold for image detection
# \param N one frame every N will be processed
# \param res resolution of the output video
def process_video(source_videos, fourcc, fps, datacfg, cfgfile, weightfile, thresh, hier_thresh, N = 1, res = (640, 480)):
	# This function processes the source_videos and returns a list with the name of the processed videos.
	# Once a video has been processed, the modified frames are stored in the processed_frames folder.

	# Initialize neural network
	net = pydarknet.Detector(bytes(cfgfile, encoding="utf-8"), 
					bytes(weightfile, encoding="utf-8"), 
					0,
					bytes(datacfg, encoding="utf-8"))
	processed_videos = []

	for source_video in source_videos:
		video_name = source_video.replace('.avi', '')
		txt_file_name = source_video.replace('.avi', '.txt')

		f = open(txt_file_name, 'w+')
		output_video = video_name + '_processed.avi'
		cap = cv2.VideoCapture(source_video)

		out = cv2.VideoWriter(output_video, fourcc, fps, res)
		processed_videos.append(output_video)

		ret = True
		count = 0
		count_2 = 0 
		while(ret):
			ret, frame = cap.read()
			if ret==True and count%N == 0:
				img = pydarknet.Image(frame)
				outputs = net.detect(img, thresh, hier_thresh)

				f.write('frame%d.jpg\n' %count_2)
				for output in outputs:
					draw_rectangle(frame, output)
					print(output, file = f)
				
				f.write('\n\n')
				out.write(frame)
				count_2 += 1
			count += 1
			
		cap.release()
		out.release()
		f.close()

	return processed_videos

## This function extracts all frames from a video
def extract_frames_from_video(destination_folder, source_video, N = 1):
	cap = cv2.VideoCapture(source_video)

	count = 0
	ret, frame = cap.read()
	print("here")
	while(ret):
		if count % N == 0:
			cv2.imwrite(destination_folder + "frame_31_05_%d.jpg" % count, frame)
		ret, frame = cap.read()
		count += 1

	cap.release()

## This function creates a video from frames
def create_video_from_frames(output_video, frame_folder, fps = 20, fourcc = cv2.VideoWriter_fourcc(*'XVID'), res = (640,480)):
	# This function requires that the frames in the frame folders are called frame0.jpg, frame1.jpg, ...

	i = 0
	out = cv2.VideoWriter(output_video, fourcc, fps, res)
	
	while(os.path.isfile(frame_folder + 'frame%d.jpg' %i)):
		print(i)
		img = cv2.imread(frame_folder + 'frame%d.jpg' %i)
		out.write(img)
		i += 1

	out.release()
