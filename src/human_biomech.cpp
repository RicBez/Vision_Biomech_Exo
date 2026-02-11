#include "inail_human_biomech/human_biomech.hpp"
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include "ros/ros.h"
#include "inail_human_biomech/treeidsolver.hpp"
#include <fstream>
#include <sstream>
#include <typeinfo>


extern unsigned int current_line;
extern unsigned int num_time_par;



void distribute_wrench_over_legs(const KDL::Tree &my_tree, LinkMap &link_map, JntMap &joint_map, 
								std::string type, grasp_t current_grasp, std::map<std::string, Object_t> &objects)
{
	double k_left, k_right;

	if (type == "cog"){
		KDL::Vector cog = get_COG(my_tree, link_map, current_grasp, objects);
		cog.data[1] = 0; // Porjection of COG on the orizonal plane
		KDL::Vector left_foot_pos 	= link_map.at("LeftAnkle").T.p;
		KDL::Vector right_foot_pos 	= link_map.at("RightAnkle").T.p;
		double 		d_right, d_left;

		d_right = (cog - right_foot_pos).Norm();
		d_left = (cog - left_foot_pos).Norm();

		k_left = d_right / (d_left + d_right);
		k_right = d_left / (d_left + d_right);
	}
	else {	// Distribute wrench equally on the two legs
		k_left = 0.5;
		k_right = 0.5;
	}

	joint_map.at("Hips_J").f 		= link_map.at("Hips").f_inertial + link_map.at("Chest_1").X * joint_map.at("Chest_1_J").f;
	joint_map.at("LeftHip_1_J").f 	= link_map.at("LeftHip_1").X.Inverse(k_left * joint_map.at("Hips_J").f);
	joint_map.at("RightHip_1_J").f 	= link_map.at("RightHip_1").X.Inverse(k_right * joint_map.at("Hips_J").f); 

	link_map.at("LeftHip_1").f_inertial 	+=  joint_map.at("LeftHip_1_J").f;
	link_map.at("RightHip_1").f_inertial 	+=  joint_map.at("RightHip_1_J").f;
}

void compute_dynamic_external_wrenches( LinkMap &link_map, grasp_t current_grasp, std::map<std::string, Object_t> &objects){
	int i = 0;
	// Instead of appliying external wrenches to the links, the link inertia contribute is modified. This way it is possible
	// to call compute_external_wrenches after the sweep_forward has been called. If compute_eternal_wrenches were called
	// before sweep forward, the oriantation matrices of the links should be computed, therefore they would be computed twice.
	for (auto detected_obj : current_grasp.obj){	//For each detected object
		// ROS_INFO("eccoci %d", objects[detected_obj.name].inertia);
		std::cout<< detected_obj.lhand_grip_type <<std::endl;
		std::cout<< detected_obj.name <<std::endl;
//		std::cout << objects[detected_obj.name].left_hand_grip_frames[detected_obj.lhand_grip_type] << std::endl;
		KDL::RigidBodyInertia I_l = objects[detected_obj.name].left_hand_grip_frames[detected_obj.lhand_grip_type] * objects[detected_obj.name].inertia;	
		KDL::RigidBodyInertia I_r = objects[detected_obj.name].right_hand_grip_frames[detected_obj.rhand_grip_type] * objects[detected_obj.name].inertia;

		if ((detected_obj.lhand_grip_type != 0) && (detected_obj.rhand_grip_type != 0)){
			link_map.at("LeftWrist").f_inertial 	+= (I_l * link_map.at("LeftWrist").a  + link_map.at("LeftWrist").v  * (I_l * link_map.at("LeftWrist").v))  / 2;
			link_map.at("RightWrist").f_inertial 	+= (I_r * link_map.at("RightWrist").a + link_map.at("RightWrist").v * (I_r * link_map.at("RightWrist").v)) / 2;
		} else if (detected_obj.lhand_grip_type != 0) {
			link_map.at("LeftWrist").f_inertial 	+= I_l * link_map.at("LeftWrist").a + link_map.at("LeftWrist").v * (I_l * link_map.at("LeftWrist").v);
		} else if (detected_obj.rhand_grip_type != 0) {
			link_map.at("RightWrist").f_inertial 	+= I_r * link_map.at("RightWrist").a + link_map.at("RightWrist").v * (I_r * link_map.at("RightWrist").v);
		}
		// i = i+1;
		// ROS_INFO("eccoci %d", i);
	}
}

KDL::Vector get_COG(const KDL::Tree &my_tree, LinkMap &link_map, grasp_t current_grasp, std::map<std::string, Object_t> &objects){
	KDL::Vector cog = KDL::Vector::Zero();
	double mass = 0, eps = 1e-05;

	for (auto el : link_map){
		mass 	+= my_tree.getSegment(el.first)->second.segment.getInertia().getMass();
		cog 	+= my_tree.getSegment(el.first)->second.segment.getInertia().getMass() * (el.second.T.p + el.second.T.M * my_tree.getSegment(el.first)->second.segment.getInertia().getCOG());
	}

	for (auto detected_obj : current_grasp.obj){
		if ((detected_obj.lhand_grip_type != 0) && (detected_obj.rhand_grip_type != 0)){
			KDL::Vector l_cog_pos, r_cog_pos;
			l_cog_pos = (link_map.at("LeftWrist").T * objects[detected_obj.name].left_hand_grip_frames[detected_obj.lhand_grip_type]).p;
			r_cog_pos = (link_map.at("RightWrist").T * objects[detected_obj.name].right_hand_grip_frames[detected_obj.rhand_grip_type]).p;
			mass 	+= objects[detected_obj.name].inertia.getMass();
			cog 	+= objects[detected_obj.name].inertia.getMass()/2 * l_cog_pos;
			cog 	+= objects[detected_obj.name].inertia.getMass()/2 * r_cog_pos;
		} else if (detected_obj.lhand_grip_type != 0){
			KDL::Vector l_cog_pos;
			l_cog_pos = (link_map.at("LeftWrist").T * objects[detected_obj.name].left_hand_grip_frames[detected_obj.lhand_grip_type]).p;
			mass 	+= objects[detected_obj.name].inertia.getMass();
			cog 	+= objects[detected_obj.name].inertia.getMass() * l_cog_pos;
		} else if (detected_obj.rhand_grip_type != 0){
			KDL::Vector r_cog_pos;
			r_cog_pos = (link_map.at("RightWrist").T * objects[detected_obj.name].right_hand_grip_frames[detected_obj.rhand_grip_type]).p;
			mass 	+= objects[detected_obj.name].inertia.getMass();
			cog 	+= objects[detected_obj.name].inertia.getMass() * r_cog_pos;
		}
	}

	if (mass > eps){
		cog = cog / mass;
	} else {
		std::cout << "No masses are associated to tree" << std::endl;
	}
	return cog;
}


//////////	File read/write functions	///////////
std::string read_pose(){
	// NOTA NOTA NOTA : VA ASSEGNATO 0 0 0 AL GIUNTO link0, SEMPRE!
	std::string pose = "boh";
	return pose;
}


bool associate_index_in_bvh(std::ifstream &bvh_map_file, JntMap &joint_map){	
	// This function creates a map between bvh file and joint names as expressed in the bvh_map_file. 
	// With the joint_indexvariable it is very easy to read from bvh file and associate a q to each joint in joint_map.
	int i;
	std::map<std::string, int> joint_index_map;
	std::string name;

	if (bvh_map_file.is_open()){
		while(bvh_map_file >> name >> i){
			joint_index_map.insert(std::make_pair(name, i));
		}
	}
	else {
		std::cout << "Error opening file" << std::endl;
	}

	for (auto el : joint_index_map){
		if (joint_map.find(el.first) == joint_map.end()){
			std::cout << el.first << " not found\n";
			std::cout << "Urdf and bvh_map_file joint names do not agree, check urdf and bvh_map_file joint number and names" << std::endl;
			return false;
		}
	}

	for (auto el : joint_index_map){
		joint_map.at(el.first).index_in_bvh_file = el.second;
	}
	return true;
}


void jump_to_line(unsigned int line_num, std::ifstream &ifs){
	std::string str;
	if (line_num <= 0){
		std::cout << "\033[1;31mError: inserted non positive number line\033[0m" << std::endl;
		return;
	}
	for (unsigned int i=0; i<line_num - 1; i++){
		getline(ifs, str);
	}
	current_line = line_num;
}



// Auxiliary functions
void init_maps(const KDL::Tree &my_tree, const KDL::SegmentMap::const_iterator &link, LinkMap &link_map, JntMap &joint_map){
	std::string link_name, joint_name;
	Link_RNE_t default_Link_RNE;
	Joint_RNE_t default_Joint_RNE;
	link_name = link->first;
   	link_map.insert(std::make_pair(link_name, default_Link_RNE));

	if (link_name != my_tree.getRootSegment()->first){
		joint_name = link->second.segment.getJoint().getName();
		joint_map.insert(std::make_pair(joint_name, default_Joint_RNE));
	}

	for (unsigned int i = 0; i < GetTreeElementChildren(link->second).size(); i++){
		init_maps(my_tree, GetTreeElementChildren(link->second)[i], link_map, joint_map);
	}
}

bool is_greater_time(grasp_time_t t1, grasp_time_t t2){ //True if t1 is greater or equal than t2
	if (t1.year > t2.year) return true;
	else{
		if (t1.month > t2.month) return true;
		else{
			if (t1.day > t2.day) return true;
			else{
				if (t1.hour > t2.hour) return true;
				else{
					if (t1.minute > t2.minute) return true;
					else{
						if (t1.seconds > t2.seconds) return true;
						else{
							if (t1.milliseconds >= t2.milliseconds) return true;
							else return false;
						}
					}
				}
			}
		}
	}
}

unsigned int search_correct_grasp(grasp_time_t current_time, std::vector<grasp_t> &grasps){
	unsigned int k=0;
	do{
		k++;
	} while(is_greater_time(current_time, grasps[k].time) && (k < grasps.size()));
	// ROS_INFO("in search correct grasp k is  %d", k);
	return (k - 1);
}

// std::string determine_pose(LinkMap &link_map, double threshold){
// 	if ((link_map.at("RightAnkle").T.p[1] <= threshold) && (link_map.at("LeftAnkle").T.p[1] <= threshold)){
// 		return "both";
// 	} else if ((link_map.at("RightAnkle").T.p[1] > threshold) && (link_map.at("LeftAnkle").T.p[1] <= threshold)){
// 		return "left";
// 	} else if ((link_map.at("RightAnkle").T.p[1] <= threshold) && (link_map.at("LeftAnkle").T.p[1] > threshold)){
// 		return "right";
// 	} else return "jump";
// }

std::string determine_pose(foot_contact_t &current_contact){
   if ((current_contact.right_c == 1) && (current_contact.left_c == 1)){
           return "both";
   } else if ((current_contact.right_c == 0) && (current_contact.left_c == 1)){
           return "left";
   } else if ((current_contact.right_c == 1) && (current_contact.left_c == 0)){
           return "right";
   } else return "jump";
}

bool json2grasp(grasp_t &grasp, nlohmann::json &grasp_json){
	CarriedObj_t cobj;

	grasp.frame_name = grasp_json["frame name"];
	grasp.time.year = grasp_json["time"]["year"].get<int>();	
	grasp.time.month = grasp_json["time"]["month"].get<int>();
	grasp.time.day = grasp_json["time"]["day"].get<int>();
	grasp.time.hour = grasp_json["time"]["hour"].get<int>();
	grasp.time.minute = grasp_json["time"]["minute"].get<int>();
	grasp.time.seconds = grasp_json["time"]["seconds"].get<int>();
	grasp.time.milliseconds = grasp_json["time"]["milliseconds"].get<int>();

	grasp.obj.clear();
	for(auto el : grasp_json["detected objects"]){
		cobj.name = el["name"];
		cobj.lhand_grip_type = el["left grip"];
		cobj.rhand_grip_type = el["right grip"];
		grasp.obj.push_back(cobj);
	}
	return true;
}

bool json2mass(std::map<std::string, Object_t> &objects, nlohmann::json &mass_json){
	for (auto el : mass_json["item"].items()){
		Object_t curr_obj;
		curr_obj.name = el.key();
		double mass = el.value()["mass"];
		KDL::Vector og(el.value()["cog"]["x"], 
						el.value()["cog"]["y"],
						el.value()["cog"]["z"]);
		KDL::RotationalInertia inertia(el.value()["barycentric_inertia_tensor"]["ixx"],
								el.value()["barycentric_inertia_tensor"]["iyy"],
								el.value()["barycentric_inertia_tensor"]["izz"],
								el.value()["barycentric_inertia_tensor"]["ixy"],
								el.value()["barycentric_inertia_tensor"]["ixz"],
								el.value()["barycentric_inertia_tensor"]["iyz"]);
		curr_obj.inertia = KDL::RigidBodyInertia(mass, og, inertia);

		for (auto grip : el.value()["left_grips"]){
			KDL::Vector p(grip["Vector"][0], grip["Vector"][1], grip["Vector"][2]);
			KDL::Rotation R(grip["Rotation"][0][0], grip["Rotation"][0][1], grip["Rotation"][0][2],
							grip["Rotation"][1][0], grip["Rotation"][1][1], grip["Rotation"][1][2],
							grip["Rotation"][2][0], grip["Rotation"][2][1], grip["Rotation"][2][2]);
			curr_obj.left_hand_grip_frames.push_back(KDL::Frame(R, p));
		}

		for (auto grip : el.value()["right_grips"]){
			KDL::Vector p(grip["Vector"][0], grip["Vector"][1], grip["Vector"][2]);
			KDL::Rotation R(grip["Rotation"][0][0], grip["Rotation"][0][1], grip["Rotation"][0][2],
							grip["Rotation"][1][0], grip["Rotation"][1][1], grip["Rotation"][1][2],
							grip["Rotation"][2][0], grip["Rotation"][2][1], grip["Rotation"][2][2]);
			curr_obj.right_hand_grip_frames.push_back(KDL::Frame(R, p));
		}
		ROS_INFO("Got object: \'%s\'", curr_obj.name.c_str());
		objects[curr_obj.name] = curr_obj;
	}
}

void save_results(std::ofstream &ofs, const JntMap &joint_map, const LinkMap &link_map, grasp_time_t time, std::string pose){
	nlohmann::json j;
	j["time"] = {{"year", time.year}, 
				{"month", time.month}, 
				{"day", time.day}, 
				{"hour", time.hour}, 
				{"minute", time.minute}, 
				{"seconds", time.seconds}, 
				{"milliseconds", time.milliseconds}};
	for (auto el : joint_map){
		j["joint_map"][el.first]["torque"] = el.second.torque;
		j["joint_map"][el.first]["q"] = el.second.q;
		j["joint_map"][el.first]["q_dot"] = el.second.q_dot;
		j["joint_map"][el.first]["q_dotdot"] = el.second.q_dotdot;
		j["joint_map"][el.first]["wrench"]["force"] = {el.second.f.force[0], el.second.f.force[1], el.second.f.force[2]};
		j["joint_map"][el.first]["wrench"]["torque"] = {el.second.f.torque[0], el.second.f.torque[1], el.second.f.torque[2]};
	}

	for (auto el : link_map){
		j["link_map"][el.first]["absolute transformation"]["rotation"] = {{el.second.T.M.data[0], el.second.T.M.data[1], el.second.T.M.data[2]},
											{el.second.T.M.data[3], el.second.T.M.data[4], el.second.T.M.data[5]},
											{el.second.T.M.data[6], el.second.T.M.data[7], el.second.T.M.data[8]}};
		j["link_map"][el.first]["relative transformation"]["rotation"] = {{el.second.X.M.data[0], el.second.X.M.data[1], el.second.X.M.data[2]},
		 									{el.second.X.M.data[3], el.second.X.M.data[4], el.second.X.M.data[5]},
											{el.second.X.M.data[6], el.second.X.M.data[7], el.second.X.M.data[8]}};	
		j["link_map"][el.first]["absolute transformation"]["vector"] = {el.second.T.p.data[0], el.second.T.p.data[1], el.second.T.p.data[2]};	
		j["link_map"][el.first]["relative transformation"]["vector"] = {el.second.X.p.data[0], el.second.X.p.data[1], el.second.X.p.data[2]};									
	}
	j["pose"] = pose;
	ofs << std::setprecision(4) << std::fixed << j;
	ofs << "\n";
}

bool read_q(JntMap &joint_map, grasp_time_t &current_time, foot_contact_t &current_contact, std::ifstream &bvh_data, unsigned int size_check, 
//bool read_q(JntMap &joint_map, grasp_time_t &current_time, std::ifstream &bvh_data, unsigned int size_check, 
			unsigned int data_num, bool debug){
	//Reads and converts to the correct unit of measurement
	int num_contact_par = 2;
	std::vector<double> q(data_num * 3);
	std::vector<unsigned int> p(2);
	std::vector<double> tmp(num_time_par);

	if (debug) std::cout << "Invoking read q" << std::endl;

	std::string 	str;
	if (getline(bvh_data, str)){
		std::cout << str << std::endl;
		if (debug) std::cout << "bvh data file is opened, num time par = " << num_time_par << std::endl;
	
		std::istringstream ss(str);
		if (debug) std::cout << "Read line from bvh file: " << str << std::endl;

		double q_val;
		for(unsigned int k=0; k< q.size(); k++){
			if (ss >> q_val){
				q[k] = q_val;
			} else {
				ROS_INFO("\033[1;31mline %d in bvh data was too short, failed to read line\033[0m", current_line);
				return false;
			}
		}
		if (debug){
			std::cout << "Read variable q: " << q.size() << std::endl;
			for (double el : q){
				std::cout << el << " ";
			}
			std::cout << std::endl;
		}

		for (unsigned int k=0; k<num_time_par; k++){
			ss >> tmp[k];
		}

		if (debug){
			std::cout << "Read variable time: " << tmp.size() << std::endl;
			for (auto el : tmp){
				std::cout << el << " ";
			}
			std::cout << std::endl;
			std::cout << "Assigning time values to current_time variable...";
		}

		std::cout << typeid(current_time.milliseconds).name() << std::endl;

		current_time.day = tmp[0];
		current_time.month = tmp[1];
		current_time.year = tmp[2];
		current_time.hour = tmp[3];
		current_time.minute = tmp[4];
		current_time.seconds = tmp[5];
		current_time.milliseconds = tmp[6];

		if (debug) std::cout << " assigned!" <<std::endl;

		for (unsigned int k=0; k<num_contact_par; k++){
			ss >> p[k];
		}

		if (debug) std::cout << " contact taken!" <<std::endl;

		current_contact.left_c = p[0];
		current_contact.right_c = p[1];
		
		// ROS_INFO("print qval");
		std::cout << q_val << std::endl;

		if (ss >> q_val){
			std::cout << q_val << std::endl;
			std::cout << "\033[1;31mline %d in bvh data was too long, failed to read line\033[0m" << std::endl;
			return false;
		}
	} else {
		ROS_INFO("End of bvh data file reached");
		return false;
	}

	// Unit of measurement conversion
	// Linear data are expressed in cm -> convert to m
	// Angular data are expressed in degrees -> convert to radians
	if (q.size() == 3 * data_num){
		// Unit of measurements conversion
		if (debug) std::cout << "q.size is equal to 3 * data_num, converting unit of measurement... ";
		for (size_t k=0; k < q.size() - 1 ; k++){
			if ( k%data_num <= 2 ){
				q[k] *= 1e-02;
			}
			else q[k] *= 3.14159265/180;
			std::cout << q[k] << std::endl;
		}
		if (debug) std::cout << " converted!" << std::endl;

		// Assegna dal vettore q i valori delle variabilidi giunto
		for (auto &el : joint_map){
			if (el.second.index_in_bvh_file != 0){
				el.second.q = q[el.second.index_in_bvh_file - 1]; //Indeces in bvh file are from 1 to 66, q is from 0 to 65
				el.second.q_dot = q[el.second.index_in_bvh_file - 1 + data_num]; 
				el.second.q_dotdot = q[el.second.index_in_bvh_file - 1 + 2*data_num];
			}
		}

		if (debug) std::cout << "finished assigning values to joint_map variable" << std::endl;
		current_line++;
		if (debug) ROS_INFO("Successfully read line");
		return true;
	} else if (q.size() == 0){
		ROS_INFO("End of file reached.");
		return false;
	} else {
		ROS_ERROR("Error at line %u of input file: expected %d entries, %lu were read.", current_line, size_check, q.size());
		return false;
	}
}

void print_grasp(grasp_t &grasp){
	std::cout << "{\n\t\"frame name\": " << grasp.frame_name << std::endl;
	std::cout << "\t\"time\": " << "\t\tday: " << grasp.time.day << std::endl <<
						"\t\tmonth: " << grasp.time.month << std::endl <<
						"\t\tyear: " << grasp.time.year << std::endl <<
						"\t\thour: " << grasp.time.hour << std::endl <<
						"\t\tminute :" << grasp.time.minute << std::endl <<
						"\t\tseconds: " << grasp.time.seconds << std::endl <<
						"\t\tmilliseconds: " << grasp.time.milliseconds << std::endl;
	std::cout << "\tDetected objects: " << std::endl;
	for (auto el : grasp.obj){
		std::cout << "\t" << el.name << " R: " << el.rhand_grip_type << " L: " << el.lhand_grip_type << std::endl;
	}
	std::cout << "}" << std::endl;
}

void print_grasp_time(grasp_time_t &time){
	std::cout << "\t\tday: " << time.day << std::endl <<
				"\t\tmonth: " << time.month << std::endl <<
				"\t\tyear: " << time.year << std::endl <<
				"\t\thour: " << time.hour << std::endl <<
				"\t\tminute :" << time.minute << std::endl <<
				"\t\tseconds: " << time.seconds << std::endl <<
				"\t\tmilliseconds: " << time.milliseconds << std::endl;
}
