# INAIL_human_biomech
This is the INAIL_human_biomech package. It contains code for: 
- retraining yolo on the inail dataset
- generate human urdf files to work with ros
- a ros node used to solve inverse dynamics
- a ros node used to run objectect detection
- bvh files coming from a 3D motion tracking technology
- ros custom messages
- a Doxyfile located in /include/inail_human_biomech/ to generate documentation automatically
- recording a video with opencv


The inverse_dynamics_node and the neural_network_node can run both in online and offline mode. When running online
the data coming from a USB camera connected to the PC and the motion data coming from the motion tracking technlogy 
are analyzed at run time to perform a ergonomic risk analysis. When running offline, the motion and vision data must
be stored in two separate files, that are analyzed by these nodes.

## Docker [MTL]
To start the docker follow these steps (after you have corrected installed docker).
On local machine (Linux) clone this repository

```console
git clone git@bitbucket.org:AFilippeschi/inail_vision_biomech.git
```

go to docker directory and start creating the image with yolo and ROS

```console
cd inail_vision_biomech/docker/
./build.sh
```

if `build.sh` can not be executable run

```console
chmod +x build.sh
```

After the image is created successfully run the container
```console
./run.sh
```

python3 /opt/ros/melodic/bin/roscore
continue...

## Useful command for YOLOv8
You can perform a sanity check for correct functioning of YOLOV8. Go inside the container and then inside the yolo directory

```console
cd inail_vision_biomech/docker/
./run.sh
biomech@<pc_name>:~$ cd /usr/src/ultralytics
```
Run `iPython` shell

```console
biomech@<pc_name>:~$ ipython
```
and then send following commands

```python
from ultralytics import YOLO

# Load a model

model = YOLO("yolov8n.yaml")  # build a new model from scratch
model = YOLO("yolov8n.pt")  # load a pretrained model (recommended for training)

# Use the model

model.train(data="coco128.yaml", epochs=3)  # train the model
metrics = model.val()  # evaluate model performance on the validation set
results = model("https://ultralytics.com/images/bus.jpg", save=True)  # predict on an image
```
Read the terminal output to find the result in the directory.


# TODO for project
- check compatibility with inverse dynamics node

# List of objects to detect
- boxes with barcode (for dentifying inertial properties)

## Prerequisites
1) installed `darknet`, as explained in https://github.com/AlexeyAB/darknet#how-to-train-to-detect-your-custom-objects

2) matlab version `MATLAB` greater than (2018a?)

3) ROS version >= melodic (?)

4) ros package `orocos_kdl`

5) ros package `kdl_parser`

6) `pydarknet` python wrapper for `darknet`, see https://github.com/madhawav/YOLO3-4-Py

7) Opencv (version?))

8) compile the package with `catkin_make`, see also how to create a catkin workspace http://wiki.ros.org/ROS/StartGuide

### OFFLINE
To run offline:

1) open a terminal and type `roscore` command;

2) open another terminal and type: `rosrun inail_human_biomech neural_network_node`

The necessary arguments and optional flags can be displayed with 

`rosrun inail_human_biomech neural_network_node --help`

make sure that you set the `--online` flag to `false`

3) run command: `rosrun inail_human_biomech inverse_dynamics_node -o 0` to run the inverse_dynamics node analysis offline.

Optional flags and mandatory arguments can be shown with `rosrun inail_human_biomech inverse_dynamics_node -h` help line.

4) After the inverse dynamics results were created, you can analyze them with the script `/nodes/ridr.py`

### ONLINE
Not yet completed, we're working on that.
