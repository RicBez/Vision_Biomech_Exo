#ifndef _PRINT_F_INCLUDED_H
#define _PRINT_F_INCLUDED_H

#include <kdl/chainidsolver.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include "treeidsolver.hpp"
#include <iostream>
/*! @file print_functions.hpp
 *  @brief This file contains the inverse dynamics RNE implementation for a tree and the associated structures and classes.
 *
 *	
 */

void printLink(const KDL::SegmentMap::const_iterator &link, const std::string & prefix);
void printTree(const KDL::Tree &my_tree);
void printChain(const KDL::Chain &my_chain);
void printWrench(const KDL::Wrench & wrench, std::string title);
void print_q(KDL::JntArray &q);
void print_linkmap(const LinkMap &link_map);
void printTwist(const KDL::Twist &twist);
void printFrame(const KDL::Frame &X);
void printVector(const KDL::Vector &v);
void print_jointmap(const JntMap &joint_map);
void printInertia(const KDL::RigidBodyInertia &I);

#endif