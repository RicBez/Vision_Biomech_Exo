#ifndef _HUMAN_BIOMECH_H_INCLUDED
#define _HUMAN_BIOMECH_H_INCLUDED
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <string>
#include <vector>
#include <iostream>
#include "inail_human_biomech/treeidsolver.hpp"
#include "inail_human_biomech/json.hpp"
/*! @file human_biomech.hpp
 *  @brief Provides functions that are specific for the human body simulation.
 *
 *
 */

//! A structure used to store the inertial and grasp information of a carried object
/*! \sa CarriedObj_t, grasp_t
*/
struct Object_t{
    //! The object name
    std::string             name = "None";
    //! The object inertia properties
    /*!
        The inertial properties are: the mass of the object, the cog position and the 
        barycentric inertia tensor of the object. They can be manually changed or they can be
        read from a json mass dictionary file with json2mass function
        \sa json2mass(std::map<std::string, Object_t> &objects, nlohmann::json &mass_json)
    */
    KDL::RigidBodyInertia   inertia     = KDL::RigidBodyInertia::Zero();
    //! The object left hand frames
    /*! 
        This variable stores the coordinate reference transformations between the left hand frame and the barycentric
        frame. Each frame corresponds to a different hand position that must be recognized by the vision neural network.
        This variable can be read from a json mass dictionary file.
    */
    std::vector<KDL::Frame> left_hand_grip_frames;
    //! The object right hand frames
    /*! 
        This variable stores the coordinate reference transformations between the right hand frame and the barycentric
        frame. Each frame corresponds to a different hand position that must be recognized by the vision neural network.
        This variable can be read from a json mass dictionary file.
    */
    std::vector<KDL::Frame> right_hand_grip_frames;
} ;

//! A structure used to exhange grasp information between neural network node and inverse dynamics node
/*! 
    This variable tells the left and right hand possible frames for an object with name \param name.
*/
struct CarriedObj_t{
    //! The name of the object. 
	std::string name = "None";
    //! The index of the Object left hand frame
    /*!
        \sa Object_t
    */
	unsigned int lhand_grip_type=0;
    //! The index of the Object right hand frame
    /*!
        \sa Object_t
    */
	unsigned int rhand_grip_type=0;
};

//! A structure used to store the grasp information of each object in a given frame, i.e. the output of the Yolo Neural Network
struct grasp_t{
    //! The name of the frame the grasp refers to
    std::string frame_name;
    //! The time when the frame was captured
    grasp_time_t time;
    //! A vector which stores the carried object information for each object in the frame
    std::vector<CarriedObj_t> obj;
};

////////////////////////////////////////////
///////// FILE FUNCTIONS //////////////////
////////////////////////////////////////////


//! This function is used to load joint indexes from a bvh_map_file into the joint_map variable
/*! 
    \param bvh_map_file the file must be organized on two columns, on the first colomn name of the joints, on the second column
        index of each joint a in the bvh data file
    \param joint_map where the results are stored.
*/
bool associate_index_in_bvh(std::ifstream &bvh_map_file, JntMap &joint_map);
//! A simple function to move to a line.
/*! \param line_num line number where you want to move, indexes starts from 1
    \param ifs input file stream
*/
void jump_to_line(unsigned int line_num, std::ifstream &ifs);
//! Read joint variables and stores them in \var joint_map
/*!
    \param joint_map where the joint variables are stored
    \param current_time the time when the values were captured by the Xsense suit
    \param size_check should be 3 * (number of channels) + #time_parameters
    \param n_joint number of joints
    \param debug if set to true, show additional debug options
*/
bool read_q(JntMap &joint_map, grasp_time_t &current_time, foot_contact_t &current_contact, std::ifstream &bvh_data, unsigned int size_check, unsigned int n_joints, bool debug=false);
// bool read_q(JntMap &joint_map, grasp_time_t &current_time, std::ifstream &bvh_data, unsigned int size_check, unsigned int n_joints, bool debug=false);

//! Save joint map and link map values in a json file specified by ofs
void save_results(std::ofstream &ofs, const JntMap &joint_map, const LinkMap &link_map, grasp_time_t time, std::string pose);



//////////////////////////////////////////////
///////// INVERSE DYNAMICS FUNCTIONS /////////
//////////////////////////////////////////////
//! A function to compute the external wrenches applied to the hands
/*! This function computed the external wrenches applied by the carried object(s) to each hand. They are added as inertial contributes
    to the link_map variables associated to the hands.
    \param link_map 
    \param current_grasp contains the information about which object is being held
    \param objects is a variable where all the inertial information coming from the mass_dictonary.json file are stored
*/
void compute_dynamic_external_wrenches( LinkMap &link_map, grasp_t current_grasp, std::map<std::string, Object_t> &objects);
//! A function used to solve the leg redundancy
/*! This function distributes the wrench over the two legs to solve the redundancy
    \param my_tree is the tree used during the sweep forward computation
    \param link_map
    \param joint_map
    \param type can be "both" or "cog" to distribute the wrench according to the equal or cog policy
    \param current_grasp is required to compute the COG taking into account the carried masses
    \param objects is a variable where all the inertial information coming from the mass_dictonary.json file are stored
*/
void distribute_wrench_over_legs(const KDL::Tree &my_tree, LinkMap &link_map, JntMap &joint_map, 
								std::string type, grasp_t current_grasp, std::map<std::string, Object_t> &objects);
//! A function used to compute the COG position of a human body carrying a mas
/*! \param my_tree is the tree used during the forward computation
    \param link_map
    \param current_grasp
    \param objects
    \sa distribute_wrench_over_legs()
*/
KDL::Vector get_COG(const KDL::Tree &my_tree, LinkMap &link_map, grasp_t current_grasp, std::map<std::string, Object_t> &objects);



///////////////////////////////////////
///////// AUXILIARY FUNCTIONS /////////
///////////////////////////////////////
//! A function used to initialize the link_map and joint_map variables from a tree.
/*! \param my_tree the tree used for initialization
    \param link since this function is recursive, call it setting link = my_tree.getRootSegment()
    \param link_map
    \param joint_map
*/
void init_maps(const KDL::Tree &my_tree, const KDL::SegmentMap::const_iterator &link, LinkMap &link_map, JntMap &joint_map);
//! Compare times t1 and t2
/*!
    This functions returns true if t1 comes later than t2 or if t1 and t2 are equal.
*/
bool is_greater_time(grasp_time_t t1, grasp_time_t t2);
//! This function is used to convert a json corresponding to a grasp to a grasp_t varible
/*! An example usege is shown in inverse_dynamics_node.cpp
*/
bool json2grasp(grasp_t &grasp, nlohmann::json &grasp_json);
//! This function is used to convert a json corresponding to a mass dictionary to an object variable
/*! An example usege is shown in inverse_dynamics_node.cpp
*/
bool json2mass(std::map<std::string, Object_t> &objects, nlohmann::json &mass_json);
//! This function searches the grasp stored in grasps whose time is closest but less than the current time.
unsigned int search_correct_grasp(grasp_time_t current_time, std::vector<grasp_t> &grasps);
//! This function determines the leg support of the human body based on the positions of the human limbs stored in link_map
// std::string determine_pose(LinkMap &link_map, double threshold);
std::string determine_pose(foot_contact_t &current_contact);

void print_grasp(grasp_t &grasp);
void print_grasp_time(grasp_time_t &time);

#endif