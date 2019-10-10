#include "joint.hpp"

Joint::Joint(int clientID, const char *jointName) : VRepClass(clientID, jointName), _currentAngle(0.0), _neutralAngle(0.0), _initPhase(0.0) {
	simxGetJointPosition(_clientID, _handle, &_initAngle, simx_opmode_oneshot_wait);
	this->jointName = jointName;

    // if(jointName == "RightKneePitch" || jointName == "LeftKneePitch"){
    //   _superiorLimit = -24.973;
    // }

    //std::cout << _initAngle << std::endl;
}

void Joint::setJointStats(float posAmp, float negAmp, float neutralAngle, float phase, float T_ms) {
	_posAmp = posAmp;
	_negAmp = negAmp;
	_initPhase = phase;
	_neutralAngle = neutralAngle;
	_tDelta = (step_ms)/T_ms;

	if(phase < 0.0)
		std::cout << _name << " Joint::setJointStats -> negative: " << phase << std::endl;

	//#ifdef DEBUG
	std::cout<< _name <<std::endl;
	std::cout<< std::setprecision(2) << _posAmp << ", ";
	std::cout<< std::setprecision(2) <<  _negAmp << ", ";
	std::cout<< std::setprecision(2) << _neutralAngle << ", ";
	std::cout<< std::setprecision(2) << _initPhase << std::endl;
//	#endif
}

std::vector<float> Joint::update() {
	std::vector<float> r;

	if (!_enabled) return r;

	float amplitude = (0.0 < _t && _t < 0.5) ? _posAmp : _negAmp;
	float newAngle = _neutralAngle + _amplFactor * amplitude * sin(2 * PI * _t);
		//	std::cout << "Joint " << this->jointName << " value " <<  newAngle << " with amplitude: " << amplitude << " with t: " << _t << std::endl;
  //float newAngle = _neutralAngle + _amplFactor * amplitude * sin(2 * PI * _t);
	_t += _tDelta;

  	if (_t >= 1.0) {
    	_t = 0.0;

    	if (_amplFactor < 1.0)
      	  _amplFactor += 0.25;
  	}
	
	this->setJointTargetPosition(newAngle);
	// Comentário Esther
	if (LOCAL_DEBUG_JOINT)
		std::cout << "Joint " << this->jointName << " has value " <<  newAngle << " with t: " << _t << std::endl;

	r.push_back(newAngle);
	if (LOCAL_DEBUG_JOINT)
		std::cout << "Vector size of joint " << r.size() << std::endl;
	
	return r;
}

void Joint::increaseTime() {
	_t += _tDelta;

  	if (_t >= 1.0) {
    	_t = 0.0;

    	if (_amplFactor < 1.0)
      	  _amplFactor += 0.25;
  	}
}

void Joint::reset() {
	_t = _initPhase;
	if(_t < 0.0)
		std::cout << "Joint::Reset -> negative: " << _t << std::endl;
	if (LOCAL_DEBUG_JOINT)
		std::cout << "Reseting t with value " << _t << std::endl; 
	_amplFactor = 0.0;
	this->setJointTargetPosition(_initAngle);
}

const char * Joint::getName() {
	return this->jointName;
}

float Joint::setJointTargetPosition(float targetAngle) {
	int ret = simxSetJointTargetPosition(_clientID, _handle, targetAngle, simx_opmode_streaming);
	_currentAngle = targetAngle;

	if (LOCAL_DEBUG_JOINT)
		std::cout << this->_name << " angle --> "<< std::setprecision(5) << _currentAngle <<std::endl;
	
	return targetAngle;

	#ifdef DEBUG
	if (ret) {
		log_response(ret);
	}
	#endif
}

float Joint::getJointTargetPosition() {
	float angle;
	int ret = simxGetJointPosition(_clientID, _handle, &angle, simx_opmode_streaming);
//	if (LOCAL_DEBUG_JOINT)
//		std::cout << this->_name << " angle --> "<< std::setprecision(5) << _currentAngle <<std::endl;
	
	return angle;

}
