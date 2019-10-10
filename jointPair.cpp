#include "jointPair.hpp"

JointPair::JointPair(int clientID, const char *rightJointName, const char *leftJointName) {
	_rightJoint = new Joint(clientID, rightJointName);
	_leftJoint = new Joint(clientID, leftJointName);
}


void JointPair::reset() {
	_rightJoint->reset();
	_leftJoint->reset();
}

std::vector<float> JointPair::update() {
	std::vector<float> r;
	r.push_back(_rightJoint->update()[0]);
	r.push_back(_leftJoint->update()[0]);

	if (LOCAL_DEBUG)
		std::cout << "Vector size of joint Pair " << r.size() << std::endl;

	return r;
}

void JointPair::setJointStats(float posAmp, float negAmp, float neutralAngle, float phase, float T) {
	_rightJoint->setJointStats(posAmp, negAmp, neutralAngle, phase, T);
	_leftJoint->setJointStats(posAmp, negAmp, neutralAngle, phase + PHASE, T);
}

const char * JointPair::getName() {
	std::string right(_rightJoint->getName());
	std::string left(_leftJoint->getName());
	std::string ret = right + "," + left;
	return ret.c_str();
}
