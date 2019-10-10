#include "joint_csv.hpp"
#include "robot.hpp"
#include <iostream>
#include <cstring>
#include <fstream>
#include <chrono>
#include <thread>
#include <iomanip>
#include <cmath>
#include <string>
#include <unistd.h>
#include <sstream>

#include "helpers.hpp"
#include "Marta.hpp"

Robot::Robot(int clientID, const char* name) : 
VRepClass(clientID, name) {
	
  	int count = 0;
	countA = 0;
  	simxInt *shapeHandles;

	for (int i=0; i<HIP_INT_WINDOW; i++){
		hipYawvalue[i] = 0;
		hipPitchvalue[i] = 0;
		hipRollvalue[i] = 0;
	}
	
	// Arquivo com a posicao angular das juntas a cada iteracao
	joints_csv.open("bin/joints_record.csv", std::ofstream::out);
	// Arquivo com os dados do melhor genoma aprendido
	gen_best.open("bin/genome_best.csv", std::ofstream::out);
	pid_csv.open("bin/joints_pid.csv", std::ofstream::out);

  simxGetObjects(clientID, sim_object_shape_type, &count, &shapeHandles, simx_opmode_blocking);
	simxGetObjectHandle(_clientID, (const simxChar*) "Martabot", &_handle, simx_opmode_oneshot_wait);
	simxGetObjectHandle(_clientID, (const simxChar*) "ChestAccelerometer", &_handleAccelerometer, simx_opmode_oneshot_wait);

  	for (int i = 0; i < count; i++) {
    	_shapes.push_back( Shape( clientID, shapeHandles[i]) );
  	}

  	_marta = new Marta(clientID);
  	_marta->getMartaJoints(_joints);
  	_numJoints = _joints.size();

	// Juntas a serem gravadas - valores ajustados por aprendizado ou manualmente (PID e outros)
	joints_csv << "Time";
 
	if (_numJoints > 0) {
		for (auto &joint : _joints) {
			joints_csv << "," << joint->getName();
		}
		joints_csv << std::endl;		
	}
	
	pid_csv << "HipPitch_CurrentPos,\tHipPitch_FuturePos,\tHipPitch_Accel,\tHipPitch_kp,\t";
	pid_csv << "HipYaw___CurrentPos,\tHipYaw___FuturePos,\tHipYaw___Accel,\tHipYaw___kp,\t";
	pid_csv << "HipRoll__CurrentPos,\tHipRoll__FuturePos,\tHipRoll__Accel,\tHipRoll__kp,\n";

  	simxGetObjectPosition(_clientID, _handle, -1, _initialPosition, simx_opmode_blocking);
  	simxGetObjectOrientation(_clientID, _handle, -1, _initialOrientation, simx_opmode_blocking);

	simxGetObjectPosition(_clientID, _handleAccelerometer, -1, _initialPositionAccelerometer, simx_opmode_blocking);
	simxGetObjectOrientation(_clientID, _handleAccelerometer, -1, _initialOrientationAccelerometer, simx_opmode_blocking);
	if (DEBUG_ROBOT) {		
		std::cout << "Accelerometer handle  " << _handleAccelerometer << " initial position (x,y,z): "  << std::setprecision(8) << _initialPositionAccelerometer[0] << "," << std::setprecision(8) << _initialPositionAccelerometer[1] << "," << std::setprecision(8) << _initialPositionAccelerometer[2] << std::endl;
	}

  	simxSetIntegerSignal(_clientID, "cycle_sync", 1, simx_opmode_blocking);
  	simxSynchronous(clientID, true);
}

void Robot::update() {
	simxPauseCommunication(_clientID, 1);
	int i = 0;
	float leftAnkleAngle, rightAnkleAngle;
	float leftPelvisAngle, rightPelvisAngle;
	float old_hipPitch, old_hipYaw, old_hipRoll;
	float kp, kd, ki;
	float newPitch, newYaw, newRoll; 
	float int_error, der_error;	
				
	joints_csv << timeSim++;	
	// Joints that are update acording to the TF equation, are called here
	std::vector<float> v;
	for (auto &joint : _joints) {
		if (( (std::strcmp(joint->getName(), "RightShoulderPitch,LeftShoulderPitch") == 0) && (SHOULDER_PITCH==LEARN)) ||
			( (std::strcmp(joint->getName(), "HipYaw") == 0) && (HIP_YAW==LEARN)) ||
			( (std::strcmp(joint->getName(), "HipPitch") == 0) && (HIP_PITCH==LEARN)) ||
			( (std::strcmp(joint->getName(), "HipRoll") == 0) && (HIP_ROLL==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightPelvisPitch,LeftPelvisPitch") == 0) && (PELVIS_PITCH==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightPelvisRoll,LeftPelvisRoll") == 0) && (PELVIS_ROLL==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightKneePitch,LeftKneePitch") == 0) && (KNEE_PITCH==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightAnkleYaw,LeftAnkleYaw") == 0) && (ANKLE_YAW==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightAnklePitch,LeftAnklePitch") == 0) && (ANKLE_PITCH==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightAnkleRoll,LeftAnkleRoll") == 0) && (ANKLE_ROLL==LEARN)) ||
			( (std::strcmp(joint->getName(), "RightFingersPitch,LeftFingersPitch") == 0) && (FINGER_PITCH==LEARN)) ) {
			v = joint->update();
			if (DEBUG_ROBOT) std::cout << "Robot updating joint  " << joint->getName() << std::endl;		
			for(int j = 0; j < v.size(); j++) {
				joints_csv << "," << std::setprecision(8) << v[j];
				i++;
			}
			joints_csv.flush();
		}
		// Joints that are update acording to the TF equation, are called here	
		#if (ANKLE_PITCH == MANUAL)
		if (( (std::strcmp(joint->getName(), "RightAnklePitch,LeftAnklePitch") == 0) && (ANKLE_PITCH==MANUAL))) {
			  rightAnkleAngle =  -1*(_marta->_pelvisPitch->_rightJoint->_currentAngle + _marta->_kneePitch->_rightJoint->_currentAngle);
	  		leftAnkleAngle =  -1*(_marta->_pelvisPitch->_leftJoint->_currentAngle + _marta->_kneePitch->_leftJoint->_currentAngle);
			_marta->_anklePitch->_rightJoint->setJointTargetPosition(rightAnkleAngle);
			_marta->_anklePitch->_leftJoint->setJointTargetPosition(leftAnkleAngle);
			joints_csv << "," << std::setprecision(8) << rightAnkleAngle;
			joints_csv << "," << std::setprecision(8) << leftAnkleAngle;
		}
		#endif


		/**************** START TO PID ****************************/
		#if (HIP_PITCH == MANUAL)
		if ( (std::strcmp(joint->getName(), "HipPitch") == 0)){
			std::cout << "HIP_PITCH " << std::endl; 
			// Slide integral error window
			int_error = 0;
			for (int i=HIP_INT_WINDOW-1; i>0; i--){
				hipPitchvalue[i] = hipPitchvalue[i-1];
				//std::cout << "hipPitchvalue[" << i <<"] = " << hipPitchvalue[i] << std::endl;
				int_error = int_error + hipPitchvalue[i];
			}
			
			old_hipPitch = _marta->_hipPitch->getJointTargetPosition(); //Get the current position of the Joint
			hipPitchvalue[0] = old_hipPitch;
			int_error = int_error + hipPitchvalue[0];
			der_error = hipPitchvalue[0] - hipPitchvalue[1];
			
			//std::cout << "Int_error: " << int_error << std::endl;
			
			//3 0.1 0.5
			// Procedimento:
			// 1. Zerar Kd e Ki. Sintonizar Kp perto da oscilação (Kpcr), e observar o período de oscilação (Pcr)
			// 2. Kp = 0,6 Kcr
			// 3. Ki = Kp/0.5*Pcr
			// 4. Kd = KP*(0.125*Pcr)
			//3.75 Kp=2 (6s), Kp=3 (~9s), Kp=3,5 (~9,5s), Kp=3,75 (~10s), Kp=4 (~9,5s), Kp=5 (~8s)

			//float Pcr = 0.1;
			//float Kcr = 2;
			//float Ti, Td;
			//kp=(0.6*Kcr); 
			//Ti=0.5*Pcr;
			//Td=0.125*Pcr;
			//kp = 5;
			//orientationAccelerometer[1] -> obtain the y position of the accelerometer (located at the waist)
			//newPitch = old_hipPitch - (kp*_orientationAccelerometer[1]) - (ki*int_error) - (kd*der_error);
			kp = 3.5;
			//newPitch = old_hipPitch - ((kp*_orientationAccelerometer[1]) + ((kp/Ti)*int_error) + (kd*Td*der_error));
			newPitch = old_hipPitch - (kp*_orientationAccelerometer[1]);  
			//newYaw = old_hipYaw - (kp*_orientationAccelerometer[0]); 
			//newRoll = old_hipRoll - (kp*_orientationAccelerometer[2]); 

			//std::cout <<  "Old Pitch:  "<< std::setprecision(5) << old_hipPitch << std::endl;

		  	_marta->_hipPitch->setJointTargetPosition(newPitch);
			joints_csv << "," << std::setprecision(8) << newPitch;
			std::cout << "CurrentPosition: " << std::setprecision(5) << old_hipPitch << std::endl;
			std::cout << "FuturePosition:  " << std::setprecision(5) << newPitch << std::endl;
			std::cout << "Accel: " << std::setprecision(5) << _orientationAccelerometer[1] << std::endl;
			std::cout << "kp: " <<  std::setprecision(5) << kp << std::endl;
			pid_csv << std::setprecision(5) << old_hipPitch <<"\t" << newPitch << "\t" << _orientationAccelerometer[1] << "\t";
			pid_csv << std::setprecision(5) << kp << "\t";
		}		
		#endif
		
		#if (HIP_YAW == MANUAL)
		if ( (std::strcmp(joint->getName(), "HipYaw") == 0)){
			std::cout << "HIP_YAW" << std::endl;
			old_hipYaw = _marta->_hipYaw->getJointTargetPosition(); //Get the current position of the Joint
			
			kp=0.5;   //Kp=0.2 (~11s), Kp=0.5 (~10s), Kp=1 (~9s)
			//orientationAccelerometer[2] -> obtain the z position of the accelerometer (located at the waist)
			newYaw = old_hipYaw - (kp*_orientationAccelerometer[2]); 

			//std::cout <<  "Old Yaw:  "<< std::setprecision(5) << old_hipYaw << std::endl;
			//std::cout <<  "Accelerometer:  "<< std::setprecision(5) << _orientationAccelerometer[2] << std::endl;
				
			 _marta->_hipYaw->setJointTargetPosition(newYaw);
			joints_csv << "," << std::setprecision(8) << newYaw;
			std::cout << "CurrentPosition: " << std::setprecision(5) << old_hipYaw << std::endl;
			std::cout << "FuturePosition:  " << std::setprecision(5) << newYaw << std::endl;
			std::cout << "Accel: " << std::setprecision(5) << _orientationAccelerometer[2] << std::endl;
			std::cout << "kp: " <<  std::setprecision(5) << kp << std::endl;
			pid_csv << std::setprecision(5) << old_hipYaw <<"\t" << newYaw << "\t" << _orientationAccelerometer[2] << "\t";
			pid_csv << std::setprecision(5) << kp << "\t";
				//std::cout <<  "Yaw:  "<< std::setprecision(5) << newYaw << std::endl;
		}		
		#endif		

		#if (HIP_ROLL == MANUAL)
		if ( (std::strcmp(joint->getName(), "HipRoll") == 0)){
			std::cout << "HIP_ROLL" << std::endl;
			// Slide integral error window
			int_error = 0;
			for (int i=HIP_INT_WINDOW-1; i>0; i--){
				hipRollvalue[i] = hipRollvalue[i-1];
				//std::cout << "hipRollvalue[" << i <<"] = " << hipRollvalue[i] << std::endl;
				int_error = int_error + hipRollvalue[i];
			}
			
			old_hipRoll = _marta->_hipRoll->getJointTargetPosition(); //Get the current position of the Joint
			hipRollvalue[0] = old_hipRoll;
			int_error = int_error + hipRollvalue[0];
			
			//std::cout << "Int_error: " << int_error << std::endl;
	
			kp=0.3;
			//newRoll = old_hipRoll + (kp*_orientationAccelerometer[0]) + (ki*int_error); 
			//orientationAccelerometer[0] -> obtain the x position of the accelerometer (located at the waist)
			newRoll = old_hipRoll + (kp*_orientationAccelerometer[0]); 
			//std::cout <<  "Old Roll:  "<< std::setprecision(5) << old_hipRoll << std::endl;
			//std::cout <<  "Accelerometer:  "<< std::setprecision(5) << _orientationAccelerometer[0] << std::endl;
				
			_marta->_hipRoll->setJointTargetPosition(newRoll);
			joints_csv << "," << std::setprecision(8) << newRoll;
			std::cout << "CurrentPosition: " << std::setprecision(5) << old_hipRoll << std::endl;
			std::cout << "FuturePosition:  " << std::setprecision(5) << newRoll << std::endl;
			std::cout << "Accel: " << std::setprecision(5) << _orientationAccelerometer[0] << std::endl;
			std::cout << "kp: " <<  std::setprecision(5) << kp << std::endl;
			pid_csv << std::setprecision(5) << old_hipRoll <<"\t" << newRoll << "\t" << _orientationAccelerometer[0] << "\t";
			pid_csv << std::setprecision(5) << kp << std::endl;
		}		
		#endif		
		
		#if (ANKLE_ROLL == MANUAL)
		if (( (std::strcmp(joint->getName(), "RightAnkleRoll,LeftAnkleRoll") == 0) && (ANKLE_ROLL==MANUAL))) {
				rightAnkleAngle = -1*_marta->_pelvisRoll->_rightJoint->_currentAngle;
	  		leftAnkleAngle= -1*_marta->_pelvisRoll->_leftJoint->_currentAngle;
			_marta->_ankleRoll->_rightJoint->setJointTargetPosition(rightAnkleAngle);
			_marta->_ankleRoll->_leftJoint->setJointTargetPosition(leftAnkleAngle);
			joints_csv << "," << std::setprecision(8) << rightAnkleAngle;
			joints_csv << "," << std::setprecision(8) << leftAnkleAngle;
		}
		#endif

				
	}
	joints_csv << std::endl;

	if (DEBUG_ROBOT)
		std::cout << "Robot update " << std::endl;

  	simxPauseCommunication(_clientID, 0);
  	simxSynchronousTrigger(_clientID);
}

void Robot::reset() {
    std::cout << "Reset!" << std::endl;
    bool not_stopped = true;
    simxInt e;
    simxPauseCommunication(_clientID, 1);

	for (int i=0; i<HIP_INT_WINDOW; i++){
		hipYawvalue[i] = 0;
		hipPitchvalue[i] = 0;
		hipRollvalue[i] = 0;
	}

	for (auto &joint : _joints) {
		joint->reset();
	}
	
    simxPauseCommunication(_clientID, 0);

    simxStopSimulation(_clientID,  simx_opmode_oneshot);

    while(not_stopped) {
      simxGetIntegerSignal(_clientID, "cycle_sync", &e, simx_opmode_streaming);
      simxGetInMessageInfo(_clientID, simx_headeroffset_server_state, &e);
      not_stopped = e & 1;
    }
    simxSynchronous(_clientID, true);
    simxStartSimulation(_clientID,  simx_opmode_oneshot);
}


result Robot::runExperiment( const std::vector<float> &genome, const float time_s, const std::string label) {
	int tecla, i = 0;
  	float num_ticks = time_s*1000/step_ms;
	simxInt time_;

	this->setGenome(genome);
  	this->reset();
	simxFloat position[3] = {0.0, 0.0, 0.0};
	simxFloat positionAccelerometer[3] = {0.0, 0.0, 0.0};
	simxGetObjectPosition(_clientID, _handle, -1, position, simx_opmode_streaming);
	simxGetObjectPosition(_clientID, _handleAccelerometer, -1, positionAccelerometer, simx_opmode_blocking);
	simxGetPingTime(_clientID, &time_);
	
	
	std::cout << std::endl <<  "TIME: " << time_ << std::endl;

  	simxFloat maxZ = position[2];

  	for(i = 0; i < num_ticks; i++) {
			this->update();
		
		  simxGetObjectPosition(_clientID, _handle, -1, position, simx_opmode_streaming);
			simxGetObjectPosition(_clientID, _handleAccelerometer, -1, positionAccelerometer, simx_opmode_blocking);
			simxGetObjectOrientation(_clientID, _handleAccelerometer, -1, _orientationAccelerometer, simx_opmode_blocking);
			if (DEBUG_ROBOT) {		
				accel <<  std::setprecision(8) << _orientationAccelerometer[0] << "," << std::setprecision(8) << _orientationAccelerometer[1] << "," << std::setprecision(8) << _orientationAccelerometer[2] << std::endl;
				std::cout << "**Accelerometer orientation  " << std::setprecision(8) << _orientationAccelerometer[0] << "," << std::setprecision(8) << _orientationAccelerometer[1] << "," << std::setprecision(8) << _orientationAccelerometer[2] << std::endl;
			}

		  	if (i%500==0 && position[0]>0){
		  	}
		  	if (position[2] > maxZ) {
		     		maxZ = position[2];
			}else if (position[2] < maxZ - 0.2) {
		     		std::cout<< std::endl << "Robot Fell!! " << std::endl;
		     		break;
		  	}
			}
			// routefile.close();

			// Verificar se eh para sincronia
			for (int j = 0; j < 5; j++) {
		  	simxSynchronousTrigger(_clientID);
			}

			float dx = position[0] - _initialPosition[0];
			float dy = position[1] - _initialPosition[1];
			float dist = sqrt(pow(dx, 2) + pow(dy, 2));

			float score = 1.0 + 15.0*i/num_ticks + 10.0*dist + 20.0*fmax(dx, 0.0f);

			struct result r = {score, dx, dy, i*step_ms/1000.0f};

			if(score > 25) {
			std::cout<< "THE BEST GENOME " << std::endl;
			for(int index = 0; index < genome.size()-1; index++) {
				gen_best << genome[index] << ", ";
				std::cout << std::setprecision(3) << genome[index] << ", ";
			}
			gen_best << genome[genome.size()-1] << std::endl;
			std::cout << std::setprecision(3) << genome[genome.size()-1] << std::endl;
	}

	return r;
}
 

std::vector< std::pair<float, float> > Robot::getAleles() {
	std::vector<std::pair<float, float> > alleles;

  	// Linha para otimizacao de T
  	// alleles.push_back( std::make_pair( 0.2, 1.0) ); // T(ms)
	// allelesNames.push_back("T");

	#if (SHOULDER_PITCH==LEARN)
	if ((_marta->_shoulderPitch->_enabled) && (SHOULDER_PITCH==LEARN)) {
    	alleles.push_back( std::make_pair( -0.5, 0.5) ); //D+: pos amp
		allelesNames.push_back("D+_ShoulderPicth");
    	alleles.push_back( std::make_pair( -0.5, 0.5) ); //D-: neg amp
		allelesNames.push_back("D-_ShoulderPicth");
  	}
	#endif

	#if (HIP_YAW==LEARN)
	if ((_marta->_hipYaw->_enabled) && (HIP_YAW==LEARN)) {
    	alleles.push_back( std::make_pair( -0.05, 0.05) ); // E: Pos amp
		allelesNames.push_back("E_HipYaw");
  	}
	#endif

	#if (HIP_PITCH==LEARN)
  	if ((_marta->_hipPitch->_enabled) && (HIP_PITCH==LEARN)) {
    	alleles.push_back( std::make_pair(  -0.5, 0.5 ) ); //ChipP: Pos Amplitude
		allelesNames.push_back("ChipP_HipPicth");
    	alleles.push_back( std::make_pair( -0.5, 0.5 ) ); //OhipP: Neutral Angle
		allelesNames.push_back("OhipP_HipPicth");
		alleles.push_back( std::make_pair(  0.0, 1.0 ) ); //thipP: phase
		allelesNames.push_back("thipP_HipPicth");
  	}
	#endif

	#if (HIP_ROLL==LEARN)
	if ((_marta->_hipRoll->_enabled) && (HIP_ROLL==LEARN)) {
    	alleles.push_back( std::make_pair( -0.05, 0.05) ); // E: Pos amp
		allelesNames.push_back("E_HipRoll");
  	}
	#endif

	#if (PELVIS_PITCH==LEARN)
  	if ((_marta->_pelvisPitch->_enabled) && (PELVIS_PITCH==LEARN)) {
    	alleles.push_back( std::make_pair( -0.71, 0.78 ) ); //AplvP: Pos Amplitude
		allelesNames.push_back("A_pelvisPitch");
    	alleles.push_back( std::make_pair( -0.71, 0.78 ) ); //BplvP: Neg Amplitude
		allelesNames.push_back("B_pelvisPitch");
		alleles.push_back( std::make_pair( -0.71, 0.78 ) ); //OplvP: Neutral Angle
		allelesNames.push_back("O_pelvisPitch");
  	}
	#endif

	#if (PELVIS_ROLL==LEARN)
  	if ((_marta->_pelvisRoll->_enabled) && (PELVIS_ROLL==LEARN)) {
    	alleles.push_back( std::make_pair(-0.27, 0.52) ); // A: Pos amp
		allelesNames.push_back("A_ankleRoll");
    	alleles.push_back( std::make_pair(-0.27, 0.52) ); // B: Neg amp
		allelesNames.push_back("B_ankleRoll");
    	alleles.push_back( std::make_pair(-0.27, 0.52) ); // O: neutral angle
		allelesNames.push_back("O_ankleRoll");
  	}
	#endif

	#if (KNEE_PITCH==LEARN)
  	if ((_marta->_kneePitch->_enabled) && (KNEE_PITCH==LEARN))  {
    	alleles.push_back( std::make_pair( -1.6, -0.43) ); //CknP: pos amp
		allelesNames.push_back("C_kneePitch");
		alleles.push_back( std::make_pair( -1.6, -0.43) ); //OknP: Neutral Angle
		allelesNames.push_back("O_kneePitch");
    	alleles.push_back( std::make_pair(-1.0, 1.0 ) ); //tknP: phase
		allelesNames.push_back("t_kneePitch");
  	}
	#endif

	#if (ANKLE_YAW==LEARN)
	if ((_marta->_ankleYaw->_enabled) && (ANKLE_YAW==LEARN)){
    	alleles.push_back( std::make_pair( 0.0, 0.5) ); // E: Pos amp
		allelesNames.push_back("E_ankleYaw");
  	}
	#endif

	#if (ANKLE_PITCH==LEARN)
  	if ((_marta->_anklePitch->_enabled) && (ANKLE_PITCH==LEARN)) {
    	alleles.push_back( std::make_pair( 0.0, 1.0) ); //C: pos amp
		allelesNames.push_back("C_anklePitch");
    	alleles.push_back( std::make_pair( 0.0, 1.0) ); //Oj: neutral angle
		allelesNames.push_back("O_anklePitch");
    	alleles.push_back( std::make_pair( 0.0, 1.0 ) ); //t: phase
		allelesNames.push_back("t_anklePitch");
	}
	#endif

	#if (ANKLE_ROLL==LEARN)
	if ((_marta->_ankleRoll->_enabled) && (ANKLE_ROLL==LEARN)){
    	alleles.push_back( std::make_pair(-0.64, 0.54) ); // A: Pos amp
		allelesNames.push_back("A_ankleRoll");
    	alleles.push_back( std::make_pair(-0.64, 0.54) ); // B: Neg amp
		allelesNames.push_back("B_ankleRoll");
    	alleles.push_back( std::make_pair(-0.64, 0.54) ); // O: neutral angle
		allelesNames.push_back("O_ankleRoll");
  	}
	#endif

	#if (FINGER_PITCH==LEARN)
	if ((_marta->_fingerPitch->_enabled) && (FINGER_PITCH==LEARN)){
    	alleles.push_back( std::make_pair(-0.45, 0.45) ); // A: Pos amp
		allelesNames.push_back("A_ankleRoll");
    	alleles.push_back( std::make_pair(-0.45, 0.45) ); // B: Neg amp
		allelesNames.push_back("B_ankleRoll");
    	alleles.push_back( std::make_pair(-0.45, 0.45) ); // O: neutral angle
		allelesNames.push_back("O_ankleRoll");
  	}
	#endif
	return alleles;
}

void Robot::setGenome(const std::vector<float> &genome) {
	int i = 0;
	float T = 2000;
	//float T = int(genome[i]* 1000);

	//setJointStats(float posAmp, float negAmp, float neutralAngle, float phase, float T_ms) 

	#if (SHOULDER_PITCH==LEARN)
	if ((_marta->_shoulderPitch->_enabled) && (SHOULDER_PITCH==LEARN)) {
			i+= 2;
    	_marta->_shoulderPitch->_leftJoint->setJointStats(  genome[i-2],    genome[i-1], 0.0, 0.0, T);
    	_marta->_shoulderPitch->_rightJoint->setJointStats( genome[i-1],    genome[i-2], 0.0, 0.0, T);
	}
	#endif
	
	#if (HIP_YAW==LEARN)
  if ((_marta->_hipYaw->_enabled) && (HIP_YAW==LEARN)){
		i += 1;
    _marta->_hipYaw->setJointStats( genome[i-1], 0.0, 0.0, 0.0, T);
  }
	#endif
	
	#if (HIP_PITCH==LEARN)
	if ((_marta->_hipPitch->_enabled) && (HIP_PITCH==LEARN)){
		i += 3;
    _marta->_hipPitch->setJointStats( genome[i-3], 0.0, genome[i-2], genome[i-1], T);
  }
	#endif
	
	#if (HIP_ROLL==LEARN)
  if ((_marta->_hipRoll->_enabled) && (HIP_ROLL==LEARN)){
		i += 1;
    _marta->_hipRoll->setJointStats( genome[i-1], 0.0, 0.0, 0.0, T);
  }
	#endif
	
	#if (PELVIS_PITCH==LEARN)
	if ((_marta->_pelvisPitch->_enabled) && (PELVIS_PITCH==LEARN)){
			i += 3;
    	_marta->_pelvisPitch->_leftJoint->setJointStats(    genome[i-3],    genome[i-2], genome[i-1], 0.0, T);
    	_marta->_pelvisPitch->_rightJoint->setJointStats(-1*genome[i-2], -1*genome[i-3], genome[i-1], 0.0, T);
  	}
	#endif
	
	#if (PELVIS_ROLL==LEARN)
 	if ((_marta->_pelvisRoll->_enabled) && (PELVIS_ROLL==LEARN)){
			i += 1;
    	_marta->_pelvisRoll->_leftJoint->setJointStats(    genome[i-3],    genome[i-2], genome[i-1], 0.0, T);
    	_marta->_pelvisRoll->_rightJoint->setJointStats(-1*genome[i-2], -1*genome[i-3], genome[i-1], 0.0, T);
  	}
	#endif
	
	#if (KNEE_PITCH==LEARN)
  if ((_marta->_kneePitch->_enabled) && (KNEE_PITCH==LEARN)) {	
		i += 3;	
		_marta->_kneePitch->_leftJoint->setJointStats( genome[i-3], 				    0.0, genome[i-2],	genome[i-1], T);
    _marta->_kneePitch->_rightJoint->setJointStats(  				0.0, -1*genome[i-3], genome[i-2], genome[i-1], T);
	}
	#endif
	
	#if (ANKLE_YAW==LEARN)
  if ((_marta->_ankleYaw->_enabled) && (ANKLE_YAW==LEARN)) {
		i += 3;
    _marta->_ankleYaw->_leftJoint->setJointStats( genome[i-3],            0.0, genome[i-2], genome[i-1], T);
    _marta->_ankleYaw->_rightJoint->setJointStats(        0.0, -1*genome[i-3], genome[i-2], genome[i-1], T);
  }
	#endif
	
	#if (ANKLE_PITCH==LEARN)
 	if ((_marta->_anklePitch->_enabled) && (ANKLE_PITCH==LEARN)) {
		i += 3;
    _marta->_anklePitch->_leftJoint->setJointStats( genome[i-3],            0.0, genome[i-2], genome[i-1], T);
    _marta->_anklePitch->_rightJoint->setJointStats(      0.0  , -1*genome[i-3], genome[i-2], genome[i-1], T);
  }
	#endif
	
	#if (ANKLE_ROLL==LEARN)
	if ((_marta->_ankleRoll->_enabled) && (ANKLE_ROLL==LEARN)) {
		i += 3;
    _marta->_ankleRoll->_leftJoint->setJointStats(    genome[i-3],    genome[i-2], genome[i-1], 0.0, T);
    _marta->_ankleRoll->_rightJoint->setJointStats(-1*genome[i-2], -1*genome[i-3], genome[i-1], 0.0, T);
	}
	#endif

	#if (FINGER_PITCH==LEARN)
	if ((_marta->_fingerPitch->_enabled) && (FINGER_PITCH==LEARN)) {
		i += 3;
    _marta->_fingerPitch->_leftJoint->setJointStats(    genome[i-3],    genome[i-2], genome[i-1], 0.0, T);
    _marta->_fingerPitch->_rightJoint->setJointStats(-1*genome[i-2], -1*genome[i-3], genome[i-1], 0.0, T);
	}
	#endif

	gen_csv<< int(T) << ", ";
	for(int i = 0; i < genome.size()-1; i++)
	{
	  gen_csv<< genome[i] << ", ";
	}
	gen_csv << genome[genome.size()-1] << std::endl;

}

void Robot::printPosition(simxFloat* position) {
	simxGetObjectPosition(_clientID, _handle, -1, position, simx_opmode_streaming);
	std::cout << "[" << position[0] << ", " << position[1] << ", " << position[2] << "]" << std::endl;
}
