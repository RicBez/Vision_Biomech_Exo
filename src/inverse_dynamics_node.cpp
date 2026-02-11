#include <iostream>
#include <fstream>
#include <sstream>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include "ros/ros.h"
#include <ros/package.h>
#include "inail_human_biomech/treeidsolver.hpp"
#include "inail_human_biomech/print_functions.hpp"
#include "inail_human_biomech/argparse.h"
#include "inail_human_biomech/json.hpp"
#include "inail_human_biomech/human_biomech.hpp"

#define POSE_THRESHOLD 0.18

// Global variables
unsigned int current_line = 0;	// Current line of input file
unsigned int num_time_par = 7;

// The main function does the following: 
// 1) reads the urdf files necessary to solve the inverse dynamics and initialize their solvers
// 2) initialize joint map and link map data structures
// 3) start reading data from bvh file: first sweep forward with reference tree, than sweep backward with solver tree
// 4) export computed wrenches

int main( int argc, char* argv[]){
	ros::init(argc, argv, "inverse_dynamics_node");
    std::string		package_name = "inail_human_biomech";
	ArgumentParser parser("Argument parser example");
	parser.add_argument("-o", "1: online, 0: offline.", true);
	parser.add_argument("--bvh", "name bvh file for offline mode, whithin this package bvh folder.");
	parser.add_argument("--fld", "first line with data in bvh file.");
	parser.add_argument("--grasp_json", "json file with grasp data from neural network.");
	parser.add_argument("--mass_json", "name of json file within this package's matlab folder.");
	parser.add_argument("--debug", "activate debug options.");
	try {
	    parser.parse(argc, argv);
	} 	catch (const ArgumentParser::ArgumentNotFound& ex) {
		std::cout << ex.what() << std::endl;
		return 0;
	}

	if (parser.is_help()){
		std::cout << "This node is responsible for computing the inverse dynamics of the human model. The joint position, \
					velocities and accelerations can be read from a bvh file (in offline mode) or from a ros topic (in online\
					mode, YET TO BE IMPLEMENTED). For now, the first line of bvh file motion data must be specified.\
					When running offline the following parameters are required:\n \
					1) --bvh\
					2) --fld\
					3) --grasp_json" << std::endl;
		return 0;
	}
	unsigned int first_line_with_data;
	unsigned int online = parser.get<unsigned int>("o");
	std::string bvh_file;
	std::string grasp_json;
	unsigned int debug = parser.get<unsigned int>("debug");
	std::cout << std::endl;

	if (online){
		std::cout << "\033[1;36m\n\nRunning inverse dynamics node in online mode\033[0m" << std::endl;
	}
	else{
		if (!parser.exists("bvh")){
			std::cout << "Please specify a bvh file when in offline mode" << std::endl;
			return false;
		}
		else bvh_file = parser.get<std::string>("bvh");
		if (!parser.exists("grasp_json")){
			std::cout << "Please specify a json file with grasp data from neural network" << std::endl;
			return false;
		}
		else grasp_json = parser.get<std::string>("grasp_json");
		if(!parser.exists("fld")){
			std::cout << "Please specify first line with data in bvh file when in offline mode" << std::endl;
			return false;
		}
		else first_line_with_data = parser.get<unsigned int>("fld");
		std::cout << "\033[1;36mRunning inverse dynamics node in offline mode\033[0m\n" << std::endl;
	}

	std::string mass_json;
	if (parser.exists("mass_json")){
		mass_json = ros::package::getPath(package_name) + "/matlab/" + parser.get<std::string>("mass_json");
		std::cout << "\033[1;33mReading mass properties from \033[0m\'" << mass_json << std::endl;
	} else{
		mass_json = ros::package::getPath(package_name) + "/matlab/"+ "mass_dictionaryAM.json";
		ROS_INFO("\033[1;33mMissing input argument for mass json file, reading mass properties from \033[0m\'%s \033[1;33minstead\033[0m", mass_json.c_str());
	}

	unsigned int 	ns, nj, ns_leg, nj_leg;
    KDL::Tree 		hip_tree, lfoot_tree, rfoot_tree, left_leg_tree, right_leg_tree;

    //Files and folders
    std::string 	urdf_folder = ros::package::getPath(package_name) + "/matlab/urdf_files_MTL/";
   	std::string 	joint_index_map_file = ros::package::getPath(package_name) + "/matlab/urdf_files_MTL/joint_index_map";
	std::string		bvh_data_file = ros::package::getPath(package_name) + "/bvh_files/" + bvh_file;					// uncomment when finished testing
	std::string		output_file = bvh_data_file.substr(0, bvh_data_file.find(".bvh")) + "_results_M1_RS_1.json";			// uncomment when finished testing

	///////////////////////////////////////////////////////////
    // Load URDF files, initialize trees, chains and solvers //
    ///////////////////////////////////////////////////////////
    std::string 	urdf_file;
    ROS_INFO("\033[1;33mSearching urdf files in \033[0m\"%s", urdf_folder.c_str());
    
    // Complete Trees
    std::cout << std::endl;
    urdf_file = urdf_folder + "hip_root.urdf";
    ROS_INFO("\033[1;33mLoading urdf file \033[0m\"%s\"", urdf_file.c_str());
	if (!kdl_parser::treeFromFile(urdf_file, hip_tree)){
	  ROS_ERROR("Failed to construct tree\n");
	  return false;
	}
	ROS_INFO("Hip tree loaded");
	ns = hip_tree.getNrOfSegments();
	nj = hip_tree.getNrOfJoints();
	unsigned int nchannels = nj -1;


	urdf_file = urdf_folder + "lfoot_root.urdf";
    ROS_INFO("\033[1;33mLoading urdf file \033[0m\"%s\"", urdf_file.c_str());
	if (!kdl_parser::treeFromFile(urdf_file, lfoot_tree)){
	  ROS_ERROR("Failed to construct tree\n");
	  return false;
	}
	ROS_INFO("Left foot root tree loaded");


	urdf_file = urdf_folder + "rfoot_root.urdf";
    ROS_INFO("\033[1;33mLoading urdf file \033[0m\"%s\"", urdf_file.c_str());
	if (!kdl_parser::treeFromFile(urdf_file, rfoot_tree)){
	  ROS_ERROR("Failed to construct tree\n");
	  return false;
	}
	ROS_INFO("Right foot root tree loaded");


	// Leg Trees
	urdf_file = urdf_folder + "left_leg.urdf";
    ROS_INFO("\033[1;33mLoading urdf file \033[0m\"%s\"", urdf_file.c_str());
	if (!kdl_parser::treeFromFile(urdf_file, left_leg_tree)){
	  ROS_ERROR("Failed to construct tree\n");
	  return false;
	}
	ROS_INFO("Left leg tree loaded");
	ns_leg = left_leg_tree.getNrOfSegments();
	nj_leg = left_leg_tree.getNrOfJoints();

	urdf_file = urdf_folder + "right_leg.urdf";
    ROS_INFO("\033[1;33mLoading urdf file \033[0m\"%s\"", urdf_file.c_str());
	if (!kdl_parser::treeFromFile(urdf_file, right_leg_tree)){
	  ROS_ERROR("Failed to construct tree\n");
	  return false;
	}
	ROS_INFO("Right leg tree loaded");
	if (ns_leg != left_leg_tree.getNrOfSegments() || nj_leg != left_leg_tree.getNrOfJoints()){
		ROS_ERROR("Urdf files must refer to the same tree: uncompatible different number of joints or links between urdf files\n");
		return false;
	}
	/////////////////////////////////////////////////////////////////////////////////////////////////////
	/////////////////////////////////////////////////////////////////////////////////////////////////////

	//////////////////////////////
	// INVERSE DYNAMICS SOLVERS //
	//////////////////////////////
    KDL::Wrench null_wrench, left_hand_ext_wrench, right_hand_ext_wrench, 
    			left_hip_wrench, right_hip_wrench, hip_wrench; // Default init wrench is 0

	KDL::Vector 	 grav(0, -9.81, 0);  	// gravity expressed in world frame
	TreeIdSolver_RNE hip_tree_solver(hip_tree, grav);
	TreeIdSolver_RNE lfoot_tree_solver(lfoot_tree, grav);
	TreeIdSolver_RNE rfoot_tree_solver(rfoot_tree, grav);
	TreeIdSolver_RNE left_leg_tree_solver(left_leg_tree, grav);
	TreeIdSolver_RNE right_leg_tree_solver(right_leg_tree, grav);

	CarriedObj_t 	carried_obj;

    // Initialize joint and link maps based on hip_tree_solver: for each link in hip_tree_solver this for-loop
    // creates an element of joint_map. Each element of joint_map is a map between a link or a joint name and 
    // their properties.
    // These properties are stored in a struct defined in treeidsolver.cpp which contains the joint variables, 
    // and their first and second order derivatives for the joint_map, and the parent-to-child transform and wrench 
    // for link_map.
    // During the initialization, the structure Joint_RNE_t and Link_RNE_t fields are initialized to 0.
    JntMap 	joint_map;
   	LinkMap link_map;

   	init_maps(hip_tree, hip_tree.getRootSegment(), link_map, joint_map);
   	
   	Joint_RNE_t default_Joint_RNE;
	joint_map.insert(std::make_pair("WorldRightAnkle_J", default_Joint_RNE));		// Add a fake joint for each possible contact point with world
	joint_map.insert(std::make_pair("WorldLeftAnkle_J", default_Joint_RNE));
	
   	std::cout << "Joint map size: " << joint_map.size() << std::endl;
   	std::cout << "Link map size: " << link_map.size() << std::endl;

   	// Associate index in bvh file to each joint
   	std::ifstream 	ifs;
	ifs.open(joint_index_map_file, std::ifstream::in);
	if (!associate_index_in_bvh(ifs, joint_map)){
		std::cout << "Error in associating index to joints" << std::endl;
		return false;
	}
	ifs.close();

	std::ifstream 	bvh_data_fs;
    if (!online){
		bvh_data_fs.open(bvh_data_file, std::ifstream::in);
	    ROS_INFO("\033[1;33mLoading motion data from file \033[0m\"%s\"  ...", bvh_data_file.c_str());
		if (!bvh_data_fs.is_open()){
		  ROS_ERROR("Failed to open the file.\n");
		  return false;
		}
		jump_to_line(first_line_with_data, bvh_data_fs);
	}

	// Save results to:	
	std::ofstream 	results_file;
	results_file.open(output_file);
	
	//////////////////////////////////////////////////////////////////////
	//////////////////////////////////////////////////////////////////////
	std::map<std::string, int> poseDict;
	std::string pose;

	// Add possible poses
	poseDict.insert(std::make_pair("both", 1));
	poseDict.insert(std::make_pair("left", 2));
	poseDict.insert(std::make_pair("right", 3));
	poseDict.insert(std::make_pair("jump", 4));

	//////////////////////////////////////////////////////////////////////
	//////////////////////////////////////////////////////////////////////
	// MASS DATA
	nlohmann::json mass_dict;		// Mass dicionary
	std::map<std::string, Object_t> objects;

	std::ifstream 	mass_data_fs;
	mass_data_fs.open(mass_json, std::ifstream::in);
	if (mass_data_fs.is_open()) {
		ROS_INFO("\033[1;33mLoading mass data from file \033[0m%s", mass_json.c_str());
    	mass_data_fs >> mass_dict;
	} else {
		std::cout << "\033[1;31mError opening mass json file \033[0m" << mass_json << std::endl;
	}
	mass_data_fs.close();
	json2mass(objects, mass_dict);

	// GRASP DATA
	std::vector<grasp_t> grasps;
	std::ifstream grasp_data_fs;
	if (!online){
		if (debug) std::cout << "Trying to open " << grasp_json << std::endl;
		grasp_data_fs.open(grasp_json, std::ifstream::in);
		if (grasp_data_fs.is_open()){
			ROS_INFO("\033[1;33mLoading grasp data from \033[0m %s", grasp_json.c_str());
			std::string 	str;
			std::cout << str << std::endl;;
			while(getline(grasp_data_fs, str)){
				grasp_t tmp;
				std::istringstream ss(str);
				nlohmann::json json_val;
				ss >> json_val;
				json2grasp(tmp, json_val);
				grasps.push_back(tmp);
			}
			if (debug){
				std::cout << "Read " << grasps.size() << " grasps in grasp json" << std::endl;
			}
		}
		else{
			std::cout << "\033[1;31mGrasp data json file is not opened!\033[0m" << std::endl;
			return false;
		}
	}
	//////////////////////////////////////////////////////////////////////
	//////////////////////////////////////////////////////////////////////

	// Inverse dynamics computations
	if (!online){
		unsigned int count = 0;
		unsigned int size_check = 3*(nj - 1) + num_time_par;
		ROS_INFO("\033[1;36mExpected %d columns in bvh data file: %d for joint variables, %d for TIME stamps\033[0m", size_check, 3*(nj-1), num_time_par);
		
		grasp_time_t current_time;
        foot_contact_t current_contact;
        grasp_t current_grasp;
        while (read_q(joint_map, current_time, current_contact, bvh_data_fs, size_check, nj - 1, debug)) {
		// while (read_q(joint_map, current_time, bvh_data_fs, size_check, nj - 1, debug)) {
		 	if (debug){
				std::cout << "current t: ";
				print_grasp_time(current_time);
				std::cout << "\033[1;35mCorrect grasp index found is \033[0m"<< search_correct_grasp(current_time, grasps) << std::endl;
				print_grasp(grasps[search_correct_grasp(current_time, grasps)]);
			}
			current_grasp = grasps[search_correct_grasp(current_time, grasps)];
			 
			// ROS_INFO("pre sweep forward");
			hip_tree_solver.sweep_forward(joint_map, link_map);
			pose = determine_pose(current_contact);
			if (debug) {
				std::cout << "hips position: ";
				printVector(link_map.at("Hips").T.p);
				std::cout << std::endl;
				std::cout << "left ankle: ";
				printVector(link_map.at("LeftAnkle").T.p);
				std::cout << std::endl;
				std::cout << "right ankle: ";
				printVector(link_map.at("RightAnkle").T.p);
				std::cout << std::endl;
				std::cout << "determined_pose: " << pose << std::endl;
			}
			
			// ROS_INFO("pre compute_dynamic_external_wrenches");

			compute_dynamic_external_wrenches(link_map, current_grasp, objects);	//Compute external wrenches applied to hands
			// ROS_INFO("post cdew");
			
			switch (poseDict[pose]){
				case 1:	
					hip_tree_solver.sweep_backward(joint_map, link_map, "Chest_1", hip_tree);
					distribute_wrench_over_legs(hip_tree, link_map, joint_map, "cog", current_grasp, objects);

					left_leg_tree_solver.sweep_backward(joint_map, link_map, "world", hip_tree);
					joint_map.at("WorldLeftAnkle_J").f = joint_map.at("joint0").f;

					right_leg_tree_solver.sweep_backward(joint_map, link_map, "world", hip_tree);
					joint_map.at("WorldRightAnkle_J").f = joint_map.at("joint0").f;
					break;

				case 2:	
					lfoot_tree_solver.sweep_backward(joint_map, link_map, "world", hip_tree);
					joint_map.at("WorldLeftAnkle_J").f = joint_map.at("joint0").f;
					break;

				case 3:		
					rfoot_tree_solver.sweep_backward(joint_map, link_map, "world", hip_tree);
					joint_map.at("WorldRightAnkle_J").f = joint_map.at("joint0").f;
					break;
				
				case 4:		
					hip_tree_solver.sweep_backward(joint_map, link_map, "world", hip_tree);
					break;

				default:
					ROS_ERROR("Could not compute inverse dynamics: pose name \"%s\" is invalid\n", pose.c_str());
					return false;
			}
			count++;

			// ROS_INFO("post switch");
			
			if (debug){
				std::cout << "\033[1;36m JOINT MAP\n\033[0m";
				print_jointmap(joint_map);
			}
			// ROS_INFO("post if debug");

			save_results(results_file, joint_map, link_map, current_time, pose);
			// ROS_INFO("post  SAVE RES");
		}
		ROS_INFO("%d lines of data were analyzed", count);
		bvh_data_fs.close();
		results_file.close();
	} else std::cout << "\033[1;31m Online mode not yet implemented\033[0m" << std::endl;
	return 0;
}


//rosrun inail_human_biomech inverse_dynamics_node -o 0 --bvh M1_RS_1.bvh --fld 140 --grasp_json /home/biomech/catkin_ws/src/inail_vision_biomech/data/M1_RS_1.json


