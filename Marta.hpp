#ifndef MARTA_H
#define MARTA_H

#define FIXED 	0	//Joint values are fixed in their initial value
#define LEARN  	1	//Joint values are learned by the GA
#define MANUAL  2	//Joint values will be assigned manually 

// Warning: At least one of the DOFs must be LEARN
// test only PID 
/*#define SHOULDER_PITCH 	LEARN
#define HIP_YAW 			MANUAL
#define HIP_PITCH 		MANUAL
#define HIP_ROLL 			MANUAL
#define PELVIS_PITCH 	FIXED
#define PELVIS_ROLL		FIXED
#define KNEE_PITCH 		FIXED
#define ANKLE_YAW 		FIXED
#define ANKLE_PITCH 	FIXED
#define ANKLE_ROLL 		FIXED
#define FINGER_PITCH	FIXED
*/


#define SHOULDER_PITCH 	LEARN
#define HIP_YAW 			MANUAL
#define HIP_PITCH 		MANUAL
#define HIP_ROLL 			MANUAL
#define PELVIS_PITCH 	LEARN
#define PELVIS_ROLL		LEARN
#define KNEE_PITCH 		LEARN
#define ANKLE_YAW 		FIXED
#define ANKLE_PITCH 	MANUAL
#define ANKLE_ROLL 		MANUAL
#define FINGER_PITCH	FIXED

/*
#define SHOULDER_PITCH 	LEARN
#define HIP_YAW 		MANUAL
#define HIP_PITCH 		MANUAL
#define HIP_ROLL 		MANUAL
#define PELVIS_PITCH 	LEARN
#define PELVIS_ROLL		LEARN
#define KNEE_PITCH 		LEARN
#define ANKLE_YAW 		FIXED
#define ANKLE_PITCH 	MANUAL
#define ANKLE_ROLL 		LEARN
*/

#define HIP_INT_WINDOW 10	//Size of the integral window of PID controller

#include <vector>
#include "joint.hpp"
#include "jointPair.hpp"

class Marta {
public:
  int _clientID;
  #if ((SHOULDER_PITCH==LEARN) || (SHOULDER_PITCH==MANUAL))
  	JointPair *_shoulderPitch;
  #endif
  #if ((HIP_YAW==LEARN) || (HIP_YAW==MANUAL))
    Joint *_hipYaw;
  #endif
  #if ((HIP_PITCH==LEARN) || (HIP_PITCH==MANUAL))
  	Joint *_hipPitch;
  #endif
  #if ((HIP_ROLL==LEARN) || (HIP_ROLL==MANUAL))
    Joint *_hipRoll;
  #endif
  #if ((PELVIS_PITCH==LEARN) || (PELVIS_PITCH==MANUAL))
    JointPair *_pelvisPitch;
  #endif
  #if ((PELVIS_ROLL==LEARN) || (PELVIS_ROLL==MANUAL))
  	JointPair *_pelvisRoll;
  #endif
  #if ((KNEE_PITCH==LEARN) || (KNEE_PITCH==MANUAL))
  	JointPair *_kneePitch;
  #endif
  #if ((ANKLE_YAW==LEARN) || (ANKLE_YAW==MANUAL))
  	JointPair *_ankleYaw;
  #endif
  #if ((ANKLE_PITCH==LEARN) || (ANKLE_PITCH==MANUAL))
  	JointPair *_anklePitch;
  #endif
  #if ((ANKLE_ROLL==LEARN) || (ANKLE_ROLL==MANUAL))
  	JointPair *_ankleRoll;
  #endif
	#if ((FINGER_PITCH==LEARN) || (FINGER_PITCH==MANUAL))
  	JointPair *_fingerPitch;
  #endif
  Marta(int clientID);
  void getMartaJoints(std::vector<JointInterface *> &jointVector);
};

#endif
