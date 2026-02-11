cmake_minimum_required(VERSION 2.8.3)
project(inail_human_biomech)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  #gazebo_ros
  kdl_parser
  orocos_kdl
  roscpp
  roslib
  rospy
  message_generation
  std_msgs
)

#find_package(gazebo REQUIRED) #gazebo-ros
#catkin_python_setup()

add_message_files(
	FILES 
	carriedObjData.msg
	carriedObjectsData.msg
)

generate_messages(
	DEPENDENCIES
	std_msgs
)


link_directories(${GAZEBO_LIBRARY_DIRS}) #compilare con gazebo-ros

catkin_package(
		INCLUDE_DIRS include
		LIBRARIES tree_id_solver inail_print_functions 
		DEPENDS
		#gazebo_ros
	  	CATKIN_DEPENDS
	  		roscpp
			message_runtime
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${orocos_kdl_INCLUDE_DIRS}
  ${kdl_parser_INCLUDE_DIRS}
  #${GAZEBO_INCLUDE_DIRS} #necessario per gazebo
  #${SDFormat_INCLUDE_DIRS} #necessario per gazebo
  #${Boost_INCLUDE_DIR} #necessario per #gazebo-plugins
)

add_library(tree_id_solver src/treeidsolver.cpp)
add_library(inail_print_functions src/print_functions.cpp)

add_executable(inverse_dynamics_node 
				src/inverse_dynamics_node.cpp
				src/human_biomech.cpp)
				
target_link_libraries (inverse_dynamics_node
						tree_id_solver
						inail_print_functions 
						${orocos_kdl_LIBRARIES}
						${kdl_parser_LIBRARIES}
						${catkin_LIBRARIES} 
						# ${GAZEBO_LIBRARIES}
)




