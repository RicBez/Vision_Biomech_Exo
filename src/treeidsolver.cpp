#include "inail_human_biomech/treeidsolver.hpp"
#include <iostream>
/*! @file treeidsolver.cpp
*/

TreeIdSolver_RNE::TreeIdSolver_RNE(const KDL::Tree &tree_, const KDL::Vector grav):
    // grav is specified in world frame
    tree(tree_)
    {   
        this->ag = - KDL::Twist(grav, KDL::Vector::Zero());
    }

TreeIdSolver_RNE::~TreeIdSolver_RNE(){}

void TreeIdSolver_RNE::sweep_forward( const JntMap &joint_map, LinkMap &link_map, 
                    std::string start)
{
    if (start == "root")
        sweep_forward(joint_map, link_map, this->tree.getRootSegment()->first);
    else 
        sweep_forward(joint_map, link_map, this->tree.getSegment(start));
}

void TreeIdSolver_RNE::sweep_forward( const JntMap &joint_map, LinkMap &link_map, 
                    const KDL::SegmentMap::const_iterator &link)
{
    // Xab :    [v]_a = Xab * [v]_b
    // [v]_a : coordinates of vector v in base A
    if (link->first == this->tree.getRootSegment()->first){
        link_map.at(link->first).T = KDL::Frame();
        link_map.at(link->first).X = KDL::Frame();
        link_map.at(link->first).v = KDL::Twist::Zero();
        link_map.at(link->first).a = this->ag;
    }
    else{
        double q, q_dot, q_dotdot;
        KDL::Segment    link_segment = this->tree.getSegment(link->first)->second.segment;
        std::string     parent_joint = link_segment.getJoint().getName();
        std::string     parent_link_name = this->tree.getSegment(link->first)->second.parent->first;
        KDL::Frame      Xpc, Twc;
        KDL::Twist      v, a, vj, S, v_par_in_child_ref;

        q       = joint_map.at(parent_joint).q;
        q_dot   = joint_map.at(parent_joint).q_dot; 
        q_dotdot = joint_map.at(parent_joint).q_dotdot;

        Xpc = link_segment.pose(q);
        Twc = link_map.at(parent_link_name).T * Xpc;

        //std::cout << link->first << Xpc << Twc << std::endl;

        //vj  = link_segment.twist(q, q_dot);
        vj = Xpc.M.Inverse(link_segment.twist(q, q_dot));
        S   = Xpc.M.Inverse(link_segment.twist(q, 1.0));
        //v = Xpc.Inverse(link_map.at(parent_link_name).v) + vj;
        v = Xpc.Inverse(link_map.at(parent_link_name).v)+vj;

        // a   =   Xpc.Inverse(link_map.at(parent_link_name).a) 
        //         + S * q_dotdot 
        //         + Xpc.M.Inverse(link_map.at(parent_link_name).v) * v;
            // std::cout << link->first;
            // std::cout << " parent: " << parent_link_name;
            // printTwist(Xpc.Inverse(link_map.at(parent_link_name).a) );
            // printFrame(Xpc);
            // std::cout << std::endl;
        
        a   =   Xpc.Inverse(link_map.at(parent_link_name).a) 
                + S * q_dotdot 
                + v*vj;

        // Save in link_map
        link_map.at(link->first).X = Xpc;
        link_map.at(link->first).T = Twc;  
        link_map.at(link->first).v = v;
        link_map.at(link->first).a = a;
        link_map.at(link->first).S = S;
        KDL::RigidBodyInertia    I = link->second.segment.getInertia();
        
        link_map.at(link->first).f_inertial = I*a + v*(I*v) - link_map.at(link->first).f_ext;       // Inertial forces associated to link in its parent joint frame
    }

    for (auto child : link->second.children){
        sweep_forward(joint_map, link_map, child);
    }
    return;
}

void TreeIdSolver_RNE::sweep_backward(JntMap &joint_map, LinkMap &link_map, std::string start, const KDL::Tree &forward_tree)
{
    // This one is for a easier class interface
    if ((start == "world") || (start == "root"))
        sweep_backward(joint_map, link_map, this->tree.getRootSegment(), forward_tree);
    else{
        sweep_backward(joint_map, link_map, this->tree.getSegment(start), forward_tree);
    }
}

KDL::Wrench TreeIdSolver_RNE::sweep_backward(JntMap &joint_map, LinkMap &link_map, const KDL::SegmentMap::const_iterator &link, const KDL::Tree &forward_tree){
    // forward_tree is the tree used for the sweep_forward
    if (link->second.children.size() == 0){
        std::string parent_joint = link->second.segment.getJoint().getName();

        if (link->second.parent->first == forward_tree.getSegment(link->first)->second.parent->first){
            joint_map.at(parent_joint).f = link_map.at(link->first).f_inertial;
            joint_map.at(parent_joint).torque = dot(link_map.at(link->first).S, joint_map.at(parent_joint).f);
            return link_map.at(link->first).f_inertial;
        }     
        else{
            KDL::Wrench w;
            w = link_map.at(link->second.parent->first).X.Inverse(link_map.at(link->first).f_inertial);
            joint_map.at(parent_joint).f = - w;
            joint_map.at(parent_joint).torque = dot(link_map.at(link->second.parent->first).S, joint_map.at(parent_joint).f);
            return w;
        }
    }
    else{
        KDL::Wrench w;

        for (auto child : link->second.children){
            if (link->first != forward_tree.getSegment(child->first)->second.parent->first){
                w += sweep_backward(joint_map, link_map, child, forward_tree);
            }
            else{
                w += link_map.at(child->first).X * sweep_backward(joint_map, link_map, child, forward_tree);
            }
        }
        w += link_map.at(link->first).f_inertial;

        if (link->first != this->tree.getRootSegment()->first){
            std::string parent_joint = link->second.segment.getJoint().getName();

            if (link->second.parent->first == forward_tree.getSegment(link->first)->second.parent->first){
                joint_map.at(parent_joint).f = w;
                joint_map.at(parent_joint).torque = dot(link_map.at(link->first).S, joint_map.at(parent_joint).f);
                return w;
            }
            else{
                w = link_map.at(link->second.parent->first).X.Inverse(w);
                joint_map.at(parent_joint).f = - w;
                joint_map.at(parent_joint).torque = dot(link_map.at(link->second.parent->first).S, joint_map.at(parent_joint).f);
                return w;
            }
        }
        else{
            return w;
        }
    }
}

void TreeIdSolver_RNE::tree_RNE(JntMap &joint_map, 
                        LinkMap &link_map)
{
    sweep_forward(joint_map, link_map);
    sweep_backward(joint_map, link_map, "root", this->tree);
}