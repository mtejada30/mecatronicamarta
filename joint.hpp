#ifndef JOINT_H
#define JOINT_H

#define LOCAL_DEBUG_JOINT 	0

#include "VRepClass.hpp"
#include "helpers.hpp"
#include <iostream>
#include <math.h>
#include <iomanip>
#include <fstream>
#include <vector>

class JointInterface
{
	public:
		JointInterface(){}
		virtual ~JointInterface(){}
		virtual void setJointStats(float posAmp, float negAmp, float neutralAngle, float phase, float T) = 0;
		virtual std::vector<float> update() = 0;
		virtual void reset() = 0;
		virtual const char *getName() = 0; 
		bool _enabled = true;
};


class Joint : public VRepClass, public JointInterface {
	private:
		float _posAmp;
		float _negAmp;
		float _neutralAngle;
		float _t;
		float _tDelta;
		float _initPhase;
		float _amplFactor = 0;
		float _superiorLimit = 0;
		const char *jointName;
  
		simxFloat _initAngle;
	public:
		float setJointTargetPosition(float targetAngle);
		Joint(int clientID, const char *jointName);
		void setJointStats(float posAmp, float negAmp, float neutralAngle, float phase, float T_ms);
		std::vector<float> update();
		void reset();
		void increaseTime();
		float _currentAngle;
		float _neutralAngleDelta;
		const char *getName(); 
		float getJointTargetPosition();
		
};

#endif
