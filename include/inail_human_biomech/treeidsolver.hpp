// Author: Luca Crosato
// email: lucacrosato7@gmail.com
// 
// This script contains a class named TreeIdSolver_RNE which implements
// the Recursive Newton Euler algorithm to solve the inverse dynamics
// of a tree-like structure (not suitable for parallel robots).
//
// The structure MUST be connected to the world with a dummy link, here called "world" 
// for Gazebo compatibility, for instance:
//  - Segment world is connected by NoName and has 1 children
//      - Segment link0_a is connected by joint0_a and has 2 children
//          - Segment link1_a is connected to link0_a by joint1_a and has 0 children
//          - Segment link1_b is connected to link0_a by joint1_b and has 1 children
//              - Segment link2_b is connected to link1_b by joint2_b and has 0 children
//
// When calling the solver a starting link must be specified. The solver will 
// compute the joint wrenches of all direct and indirect children of the starting 
// link AND the wrench at the parent joint of the starting link.
// So if the starting point in the above structure is "link1_b", the wrenches of "joint1_b"
// and "joint2_b" would be computed. 
/*! \mainpage Inail Human Biomech 
    This is the Inail Human Biomech project documentation. 
    - A general KDL derived class to solve the inverse dynamics of a tree is present in \ref TreeIdSolver_RNE 
    to solve the inverse dynamics of a tree structure is defined in \ref treeidsolver.hpp.
    - Auxiliary print functions are defined in \ref print_functions.hpp.
    - Specific functions for the solution of the inverse dynamics of a human body model are defined in \ref human_biomech.hpp
*/

/*! @file treeidsolver.hpp
 *  @brief This file contains the inverse dynamics RNE implementation for a tree and the associated structures and classes.
 *
 *
 */

#ifndef TREE_ID_SOLVER_H
#define TREE_ID_SOLVER_H
#include <kdl/chainidsolver.hpp>
#include <iostream>
#include <map>
#include <kdl/tree.hpp>

//! Time structure used to store the date and time of a grasp.
/*! 
    \sa grasp_t
*/
struct grasp_time_t{
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int seconds;
    int milliseconds;
};

struct foot_contact_t{
   int left_c;
   int right_c;
};


//! A structure is used for associating the computed joint variables to each Joint.
struct Joint_RNE_t{
	//! Joint position
    double q = 0;
    //! Joint velocity
    double q_dot = 0;
    //! Joint acceleration
    double q_dotdot = 0;
    //! Torque applied by the joint
    double torque;
    //! Wrench exchanged by parent and child via this Joint
    /*!
		This is the spatial force that the parent link exerts on child link
    */
    KDL::Wrench f; 
    //! Index of the joint in bvh file, defaults to 0
    unsigned int index_in_bvh_file = 0;
    //! The time when the joint variables were captured
    /*! 
    	This is not strictly necessary to compute inverse dynamics, but is used 
    	for saving the timestamp in a result file.
    */
    grasp_time_t time;
};

//! A structure is used for associating the computed acceleration, wrenches, etc. to each Link.
struct Link_RNE_t{
	//! Spatial acceleration
    KDL::Twist a;
    //! Spatial velocity
    KDL::Twist v; 
    //! Spatial unit velocity associated to the parent joint movement
    KDL::Twist S;
    //! Child to parent transformation
    KDL::Frame X;
    //! Link to world transformation
    KDL::Frame T;  
    //! Inertial contribute to Newton-Euler equations
    KDL::Wrench f_inertial;
    //! External wrench applied to the link, expressed in its origin
    KDL::Wrench f_ext;
    //! Flag telling whether this link variables were computed
    bool computed = false;
};

//! \typedef
/*! This variable is used to associate the link properties computed by the
    sweep forward function of RNE algorithm
    \sa Link_RNE_t, TreeIdSolver_RNE#sweep_forward()
*/ 
typedef std::map<std::string, Link_RNE_t> LinkMap;
//! \typedef
/*! This variable is used to associate the joint properties used for the forward
    computations of the RNE algorithm
    \sa Joint_RNE_t, TreeIdSolver_RNE#sweep_forward()
*/ 
typedef std::map<std::string, Joint_RNE_t> JntMap;

//! This <b>abstract</b> class incapsulates the inverse dynamics solver for a Tree.
class TreeIdSolver_RNE{
private:
	const KDL::Tree &tree; 
    KDL::Twist   ag;
    
    KDL::Wrench sweep_backward( JntMap &joint_map, 
                                LinkMap &link_map, 
                                const KDL::SegmentMap::const_iterator &link, 
                                const KDL::Tree &forward_tree);
    void sweep_forward( const JntMap &joint_map, 
                        LinkMap &link_map, 
                        const KDL::SegmentMap::const_iterator &link);   
public:
    //! Constructor for the solver, it will create all the necessary memory
    /*!
        \param tree is a reference to the tree that this class refers to
        \param grav is the gravity expressed in world frame
    */
	TreeIdSolver_RNE(const KDL::Tree &tree_, const KDL::Vector grav);
    //! A destructor
	~TreeIdSolver_RNE();
    //! Performs RNE algorithm forward recursion
    /*! Performs RNE algorithm forward recursion. This member function uses the 
        joint variables stored in <var>joint_map</var> and stores the results in 
        the <var>link_map</var> variable. To start the recursion from root segment
        if start argument is not passed
        \param joint_map is used to associate joint variables to each joint
        \param link_map is used to store the results of the forward recursion
        \param start the name of the starting link, by default is the root segment of the tree
    */
    void sweep_forward( const JntMap &joint_map, LinkMap &link_map, 
                    std::string start="root");
    
    //! Performs RNE algorithm backward recursion
    /*!
        This member function performs the backward recursion from the leaves up the link
        whose name is specified with start. 
        \param joint_map is used to associate joint variables to each joint
        \param link_map is used to store the results of the forward recursion
        \param start is where the backward recursion will stop
        \param forward_tree is a reference to the tree used in the forward recursion.
    */
	void sweep_backward(JntMap &joint_map, 
						LinkMap &link_map, 
						std::string start, 
						const KDL::Tree &forward_tree);
    //! Performs RNE algorithm, with both forward and backward recursion.
    /*!
        This function can only be used if the forward and backward trees coincide. Otherwise use 
        the forward and backward recursion separately. 
        It was decided to separate the forward and backward recursion because of the project 
        specifications, but in general you will want to run this function instead of the two 
        separate sweep functions.
        \param joint_map is used to associate joint variables to each joint
        \param link_map is used to store the results of the forward recursion
    */
    void tree_RNE(JntMap &joint_map, 
                        LinkMap &link_map);
};

#endif
