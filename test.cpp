#include <iostream>
#include <fstream>
#include <iomanip>
#include <string>

extern "C" {
  #include "extApi.h"
}

#include "robot.hpp"

const int portNumber = 19997;
Robot* r = 0;

int main(int argc, const char** argv) {
  const char *address = argc >= 2 ? argv[1] : "127.0.0.1";
  int clientID = simxStart(address, portNumber, true, true, 2000, 5);

  if (clientID == -1) {
    std::cout << "Failed to Connect" << std::endl;
    return -1;
  }

  r = new Robot(clientID, "Martabot");

  //std::vector<float> params {236, -0.745, -0.237, -0.2, 1.62, 0.649, 0.12, 0.528, 0.336, -0.0941}; // RAMPA
  // std::vector<float> params {297, -0.830, -0.259, -0.203, 2.88, 0.508, 0.1430, 0.3750, 0.677, -0.0491}; // PLANO
 	// std::vector<float> params {295, -0.872,-0.117,-0.211,3.29,0.622,0.171,0.357,0.307,-0.0128};
 	// std::vector<float> params {295, -0.15,-0.35,1.2,0.69,0.0093,0.78,0.03,0.46,0.37};
	
 	//													"T,  D+shP,D-shP,hip, EpelvR,ApelvP,BpelvP,Opelv,CkneeP,OkneeP,t2KneeP"
	//												"D+shP,D-shP,ApelvP,BpelvP,OpelvP,CkneP,OkneP,t2KneP,AankleR,BankleR,OankleR"
 	std::vector<float> params {0.60, -0.60, 0.01, 0.02, 0.00, -0.5, -0.436, 0.00, 0.06, 0.07, 0.00};

	std::cout << "D+shP:  " << 0.60 << "\tD-shP: " << -0.60 << std::endl;
	std::cout << "AplvP:  " << 0.01 << "\tBplvP:  " << 0.02 << "\tOplvP:  " << 0.03 << std::endl;
	std::cout << "CkneP:  " << 0.04 << "\tOkneP: " << -0.436 << "\tt2KnP: " << 0.05 << std::endl;	
	std::cout << "AnklR:  " << 0.06 << "\tBnklR:  " << 0.07 << "\tOnklR:  " << 0.00 << std::endl; 

	std::ofstream ofs;
	ofs.open("TESTV_4.txt", std::ofstream::out | std::ofstream::trunc);
	ofs << "Genome: " << "1.80, -0.64, -0.04, 0.39, -0.25, -0.58, -0.70, 0.00, -0.42, 0.43, 0.17" << std::endl;
	ofs << "iter, tempo, dx, dy, score "  << std::endl;


	for (int i = 0; i < 10; i++) {
    std::string label = "teste_" + std::to_string(i);
    result res = r->runExperiment(params, 60*15.0, label);
    ofs << i  << "," << res.time << "," << res.dx << "," << res.dy << "," << res.score << std::endl;
		std::cout << "iter: " << i  << ", tempo: " << res.time << ", dx: " << res.dx << ", dy: " << res.dy << ", score: " << res.score << std::endl;
		
  }

	ofs.close();

  simxStopSimulation(clientID, simx_opmode_oneshot);
  return 0;
}
