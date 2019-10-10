#include "Marta.hpp"

Marta::Marta(int clientID) : _clientID(clientID) {
	#if ((SHOULDER_PITCH==LEARN) || (SHOULDER_PITCH==MANUAL))
    	_shoulderPitch = new JointPair(_clientID, "RightShoulderPitch", "LeftShoulderPitch"); 
	#endif
	#if ((HIP_YAW==LEARN) || (HIP_YAW==MANUAL))
		_hipYaw = new Joint(_clientID, "HipYaw");
	#endif	
	#if ((HIP_PITCH==LEARN) || (HIP_PITCH==MANUAL))
    	_hipPitch = new Joint(_clientID, "HipPitch");
    #endif
	#if ((HIP_ROLL==LEARN) || (HIP_ROLL==MANUAL))
    	_hipRoll = new Joint(_clientID, "HipRoll");
	#endif
	#if ((PELVIS_PITCH==LEARN) || (PELVIS_PITCH==MANUAL))
    	_pelvisPitch = new JointPair(_clientID, "RightPelvisPitch", "LeftPelvisPitch"); 
	#endif
	#if ((PELVIS_ROLL==LEARN) || (PELVIS_ROLL==MANUAL))
    	_pelvisRoll = new JointPair(_clientID, "RightPelvisRoll", "LeftPelvisRoll");
	#endif
	#if ((KNEE_PITCH==LEARN) || (KNEE_PITCH==MANUAL))
    	_kneePitch =  new JointPair(_clientID, "RightKneePitch", "LeftKneePitch");
    #endif
    #if ((ANKLE_YAW==LEARN) || (ANKLE_YAW==MANUAL))
    	_ankleYaw = new JointPair(_clientID, "RightAnkleYaw", "LeftAnkleYaw"); 
	#endif
	#if ((ANKLE_PITCH==LEARN) || (ANKLE_PITCH==MANUAL))
    	_anklePitch = new JointPair(_clientID, "RightAnklePitch", "LeftAnklePitch");
	#endif
  #if ((ANKLE_ROLL==LEARN) || (ANKLE_ROLL==MANUAL))
    	_ankleRoll = new JointPair(_clientID, "RightAnkleRoll", "LeftAnkleRoll"); 
	#endif
  #if ((FINGER_PITCH==LEARN) || (FINGER_PITCH==MANUAL))
    	_fingerPitch = new JointPair(_clientID, "RightFingersPitch", "LeftFingersPitch"); 
	#endif
}

void Marta::getMartaJoints(std::vector<JointInterface *> &jointVector) {
	#if ((SHOULDER_PITCH==LEARN) || (SHOULDER_PITCH==MANUAL))
    	jointVector.push_back(_shoulderPitch);
	#endif
 	#if ((HIP_YAW==LEARN) || (HIP_YAW==MANUAL))
		jointVector.push_back(_hipYaw);
	#endif	
	#if ((HIP_PITCH==LEARN) || (HIP_PITCH==MANUAL))
    	jointVector.push_back(_hipPitch);
	#endif
 	#if ((HIP_ROLL==LEARN) || (HIP_ROLL==MANUAL))
		jointVector.push_back(_hipRoll);
	#endif
    #if ((PELVIS_PITCH==LEARN) || (PELVIS_PITCH==MANUAL))
		jointVector.push_back(_pelvisPitch);
	#endif
	#if ((PELVIS_ROLL==LEARN) || (PELVIS_ROLL==MANUAL))
    	jointVector.push_back(_pelvisRoll);
	#endif
	#if ((KNEE_PITCH==LEARN) || (KNEE_PITCH==MANUAL))
    	jointVector.push_back(_kneePitch);
	#endif
    #if ((ANKLE_YAW==LEARN) || (ANKLE_YAW==MANUAL))
		jointVector.push_back(_ankleYaw);
	#endif
	#if ((ANKLE_PITCH==LEARN) || (ANKLE_PITCH==MANUAL))
    	jointVector.push_back(_anklePitch);
	#endif
  #if ((ANKLE_ROLL==LEARN) || (ANKLE_ROLL==MANUAL))
		jointVector.push_back(_ankleRoll);
	#endif
  #if ((FINGER_PITCH==LEARN) || (FINGER_PITCH==MANUAL))
		jointVector.push_back(_fingerPitch);
	#endif
}
