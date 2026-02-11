#include "inail_human_biomech/print_functions.hpp"
// #include <kdl_parser/kdl_parser.hpp>
#include <iomanip>

#define INV_DIN_PRECISION 3

void printLink(const KDL::SegmentMap::const_iterator &link, const std::string & prefix){
	std::cout << prefix << "- Segment " << GetTreeElementSegment(link->second).getName() << 
	" is connected by " << GetTreeElementSegment(link->second).getJoint().getName() << 
	" and has " << GetTreeElementChildren(link->second).size() << " children" << std::endl;
	
	for (unsigned int i = 0; i < GetTreeElementChildren(link->second).size(); i++){
		printLink(GetTreeElementChildren(link->second)[i], prefix + " ");
	}
}  

void printTree(const KDL::Tree &my_tree){
	std::cout << " ======================================" << std::endl;
	std::cout << " Tree has " << my_tree.getNrOfSegments() << " link(s) and a root link" << std::endl;
	std::cout << " Tree has " << my_tree.getNrOfJoints() << " joint(s)" << std::endl;
	std::cout << " ======================================" << std::endl;
	KDL::SegmentMap::const_iterator root = my_tree.getRootSegment();
	printLink(root, "");
	std::cout << " ======================================\n\n" << std::endl;
}

void printChain(const KDL::Chain &my_chain){
	unsigned int ns = my_chain.getNrOfSegments();
	std::cout << " ======================================" << std::endl;
	std::cout << " Chain has " << ns << " link(s)" << std::endl;
	std::cout << " ======================================" << std::endl;
	for (unsigned int i = 0; i<ns; i++){
		for (unsigned int j=0; j<i; j++){
			std::cout << "  ";
		}
		std::cout << "- Segment " << my_chain.getSegment(i).getName() <<
		" is connected by " << my_chain.getSegment(i).getJoint().getName() << std::endl;
	}
	std::cout << " ======================================\n\n" << std::endl;
} 
 
void printWrench(const KDL::Wrench & wrench, std::string title){
	std::cout << std::setprecision(INV_DIN_PRECISION) << std::fixed << title << " [(" << 
		wrench.force[0] << ", " <<
		wrench.force[1] << ", " <<
		wrench.force[2] << "), (" <<
		wrench.torque[0] << ", " <<
		wrench.torque[1] << ", " <<
		wrench.torque[2] << ")] ";
}

void printTwist(const KDL::Twist &twist){
	std::cout << std::setprecision(INV_DIN_PRECISION) << std::fixed << " [lin:(" << 
		twist.vel[0] << ", " <<
		twist.vel[1] << ", " <<
		twist.vel[2] << "), rot:(" <<
		twist.rot[0] << ", " <<
		twist.rot[1] << ", " <<
		twist.rot[2] << ")] ";
}


void print_q(KDL::JntArray &q){
	for (unsigned int j=0; j<q.rows(); j++){
		std::cout << "q(" << j << ")= " << q(j) << std::endl;
	}
	std::cout << std::endl;
}

void print_linkmap(const LinkMap &link_map){
	for (const auto &el : link_map){
		std::cout << el.first; 
		// std::cout << (el.second.computed ? "YES" : "NO") << "\n";
		std::cout << "\tS:";
		printTwist(el.second.S);
		std::cout << std::endl;
		std::cout << "\tv:";
		printTwist(el.second.v);
		std::cout << std::endl;
		std::cout << "\t\ta:";
		printTwist(el.second.a);
		std::cout << std::endl;
		// printWrench(el.second.f_ext, "\tf_ext");
		// std::cout << std::endl;
		// std::cout << "\t\tX: ";
		// printFrame(el.second.X);
		// std::cout << "\t\tT: ";
		printFrame(el.second.T);
		std::cout << std::endl;
		// printWrench(el.second.f_inertial, "\t\tf_in: ");
		// std::cout << std::endl << std::endl;
	}
}

void printFrame(const KDL::Frame &X){
	std::cout << "Rotation:\t";
	std::cout << X.M.data[0] << "\t" << X.M.data[1] << "\t" << X.M.data[2] << "\n\t\t\t\t" <<
				X.M.data[3] << "\t" << X.M.data[4] << "\t" << X.M.data[5] << "\n\t\t\t\t" <<
				X.M.data[6] << "\t" << X.M.data[7] << "\t" << X.M.data[8] << "\n\t\t"; 
	std::cout << "\tvector: [" << X.p.data[0]<< ", " << X.p.data[1] << ", " << X.p.data[2] << "]\n";
}

void printVector(const KDL::Vector &v){
	std::cout << "(" << v.data[0] <<
				", " << v.data[1] <<
				", " << v.data[2] << ")";
}
void print_jointmap(const JntMap &joint_map){
	int i=0;
	for (const auto &el : joint_map){
		std::cout << el.first;
		// std::cout << "\tindex: " << el.second.index_in_bvh_file;
		std::cout << "\tq:" << el.second.q;
		std::cout << "  q_d: " << el.second.q_dot;
		std::cout << "  q_dd: " << el.second.q_dotdot;
		printWrench(el.second.f, "\twrench: ");
		std::cout << "\t\u03C4: " << el.second.torque;
		
		
		std::cout << std::endl;
	}
	std::cout << std::endl;
}

void printInertia(const KDL::RigidBodyInertia &I){
	KDL::RotationalInertia In= I.getRotationalInertia();
	std::cout << "cog_pos: ";
	printVector(I.getCOG());
	std::cout << "\tmass: " << I.getMass() << "\n\t\t\t\t" ;
	std::cout << In.data[0] << "\t" << In.data[1] << "\t" << In.data[2] << "\n\t\t\t\t" <<
				In.data[3] << "\t" << In.data[4] << "\t" << In.data[5] << "\n\t\t\t\t" <<
				In.data[6] << "\t" << In.data[7] << "\t" << In.data[8] << "\n"; 
}

