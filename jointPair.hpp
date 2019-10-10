#ifndef JOINTPAIR
#define JOINTPAIR

#define  PHASE		   	0.0
#define  LOCAL_DEBUG 	0

#include "joint.hpp"
#include <vector>

class JointPair : public JointInterface {
	public:
		Joint* _leftJoint;
		Joint* _rightJoint;
		JointPair(int clientID, const char *rightJointName, const char *leftJointName);
		void setJointStats(float posAmp, float negAmp, float zeroAngle, float phase, float T);
		std::vector<float> update();
		void reset();
		const char *getName();
};

#endif
