#ifndef ROBOT_H
#define  ROBOT_H

#define  RECORD 		1
#define  DEBUG_ROBOT 	0

#include <iostream>
#include <fstream>
#include "VRepClass.hpp"
#include "joint.hpp"
#include "shape.hpp"
#include "Marta.hpp"

#include <vector>

struct result{
  float score, dx, dy, time;
};

class Robot : public VRepClass {
	simxFloat _initialPosition[3];
	simxFloat _initialOrientation[3];
	simxFloat _initialPositionAccelerometer[3];
	simxFloat _initialOrientationAccelerometer[3];
	simxFloat _orientationAccelerometer[3];
	simxInt _handleAccelerometer;
	void initJoints();
	public:
		int countA;
		int _numJoints;
		int timeSim=0;
		float hipYawvalue[HIP_INT_WINDOW];
		float hipPitchvalue[HIP_INT_WINDOW];
		float hipRollvalue[HIP_INT_WINDOW];
		std::vector<JointInterface *> _joints;
		std::vector<Shape> _shapes;
		std::vector<std::string> allelesNames;
		Marta *_marta;
		Robot(int clientID, const char* name);
		void reset();
		void update();
		void setGenome( const std::vector<float> &genome );
		void printPosition(simxFloat* position);
		result runExperiment( const std::vector<float> &genome, const float time_s, const std::string label);
		std::vector< std::pair<float, float> > getAleles();
		std::ofstream joints_csv;
		std::ofstream gen_csv;
		std::ofstream gen_best;
		std::ofstream pid_csv;
		std::ofstream accel;
		
};

#endif
