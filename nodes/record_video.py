#!/usr/bin/env python3
import cv2
import os
from shutil import rmtree
import datetime
import argparse

def str2bool(v):
    if isinstance(v, bool):
       return v
    if v.lower() in ('yes', 'true', 't', 'y', '1'):
        return True
    elif v.lower() in ('no', 'false', 'f', 'n', '0'):
        return False
    else:
        raise argparse.ArgumentTypeError('Boolean value expected.')

if __name__ == '__main__':
	parser = argparse.ArgumentParser(description="Records a video. A folder with \
				video name will be created in directory dir. The frames of the capture\
				will be stored in a subfolder called frames/. The name of each frame has the format:\
				ii_dd_mm_yy_hh_mm_ss_mm.jpg, with m indicating months, minutes and milliseconds, ii\
				is an integer used to preserve frame order.")
	parser.add_argument("dir", help="Destination directory.")
	parser.add_argument("video_name", help="name of video")
	parser.add_argument("--cam_id", help="This cam_id (chosen by the user) is for identifying a group of cameras in a setup.", 
						default=0, type=int)
	parser.add_argument("--resx", help="Camera x resolution.", default=800, type=int)
	parser.add_argument("--resy", help="Camera y resolution.", default=600, type=int)
	parser.add_argument("--fps", help="fps of recorded video", default=20.0, type=float)
	parser.add_argument("--debug", help="Run the node in debug mode.", default=False, type=str2bool)
	
	args = parser.parse_args()

	video_name = args.video_name.replace('.avi', '')

	if not os.path.isdir(args.dir):
		print("Specified directory \'%s\' does not exists, do you want to create it? y/n" % args.dir)
		answer = input()
		if answer == 'y':
			print("Creating folder \'%s\'..." % args.dir)
			os.mkdir(args.dir)
			print("Created!")
		else:
			quit()

	if args.dir[-1:] != '/':
		args.dir += '/'

	if os.path.isdir(args.dir + video_name):
		print("A subfolder in folder %s already exists. Do you want to replace it? y/n" % args.dir)
		answer = input()
		if answer == 'y':
			print("Deleting old %s directory..." % (args.dir+video_name))
			rmtree(args.dir + video_name)
			print("Creating directory again...")
			os.mkdir(args.dir + video_name)
			print("Created!")
		else: 
			print("Quitting...")
			quit()
	else:
		os.mkdir(args.dir + video_name)
	
	os.mkdir(args.dir + video_name + "/frames/")

	fourcc = cv2.VideoWriter_fourcc(*'XVID')
	cap = cv2.VideoCapture(args.cam_id)	
	cap.set(cv2.CAP_PROP_FPS, args.fps)	
	cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.resx)
	cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.resy)
	out = cv2.VideoWriter(args.dir + video_name + "/" + video_name + ".avi", fourcc, args.fps, (args.resx, args.resy))

	print("Recording video, select video window and press q to quit...")

	ii = 0
	while(cap.isOpened()):
		ret, frame = cap.read()
		if ret == True:
			out.write(frame)
			cv2.imshow('frame',frame)
			frame_name = datetime.datetime.utcnow().strftime('%d_%m_%Y_%H_%M_%S_%f')[:-3]
			string_ii = "%05d" % ii
			cv2.imwrite(args.dir + video_name + "/frames/" + string_ii + "_" + frame_name + '.jpg', frame)
			if cv2.waitKey(1) & 0xFF == ord('q'):
				break
		else:
			raise Exception('Failed to record the video\n')
			quit()
		ii += 1
	cap.release()
	out.release()
	cv2.destroyAllWindows()
	print("Video registrato con successo\n")



