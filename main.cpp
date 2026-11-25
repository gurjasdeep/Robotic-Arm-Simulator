#include <iostream>
#include <math.h>
#include <algorithm> // max and min

#include <iomanip> // set precision for cout

const double PI = 3.14159265359; 

double toRad(double angleDegrees);
double toDeg(double angleRadians);

bool inverseKinematics(double linkLength1, double linkLength2, double x, double y, double &theta1a, double &theta2a, double &theta1b, double &theta2b);
void forwardKinematics(double linkLength1, double linkLength2, double &x, double &y, double theta1, double theta2);

void forwardDebugOutput();
void inverseDebugOutput();

const double EPSILON = 1e-9;




int main() {
	std::cout << std::fixed << std::setprecision(3);
	char option = '\0';

	while (option != 'q'){
		std::cout << "\n\nWelcome to Robot Arm Simulator version alpha\n1. Forward Kinematics\n2. Inverse Kinematics\nq - quit.\n>>" ;
		std::cin >> option;
		switch (option){
			case '1':
				forwardDebugOutput();
				break;
			case '2':
				inverseDebugOutput();
		}
	}

}

void inverseDebugOutput(){
	double angle1a = 0, angle2a = 0, angle1b = 0, angle2b = 0,linkLength1 = 0, linkLength2 = 0, x = 0, y = 0;

	std::cout << "target X Coordinate:";
	std::cin >> x;


	std::cout << "target Y Coordinate:";
	std::cin >> y;

	std::cout << "Length of Link 1 (in meters):";
	std::cin >> linkLength1;

	std::cout << "Length of Link 2 (in meters):";
	std::cin >> linkLength2;
	

	if(inverseKinematics(linkLength1, linkLength2, x, y, angle1a, angle2a, angle1b, angle2b)){
		std::cout << "Arm angles are " << toDeg(angle1a) << ", " << toDeg(angle2a) << "\n";
		std::cout << "Arm angles are " << toDeg(angle1b) << ", " << toDeg(angle2b) << "\n";
	} else {
		std::cout << "Not Possible Apparantly\n";
	}
}


void forwardDebugOutput(){
	double angle1 = 0, angle2 = 0, linkLength1 = 0, linkLength2 = 0;

	std::cout << "Angle of Link 1:";
	std::cin >> angle1;


	std::cout << "Angle of Link 2:";
	std::cin >> angle2;

	std::cout << "Length of Link 1 (in meters):";
	std::cin >> linkLength1;

	std::cout << "Length of Link 2 (in meters):";
	std::cin >> linkLength2;

	double x, y;

	angle1 = toRad(angle1);
	angle2 = toRad(angle2);
	forwardKinematics(linkLength1, linkLength2, x, y, angle1, angle2);


	std::cout << "Arm is at (" << x << ", " << y << ")";
}


double toDeg(double angleRadians){
	return (angleRadians/(2*PI))*360;
}

double toRad(double angleDegrees){
	return (angleDegrees/360)*2*PI;
}

void forwardKinematics(double linkLength1, double linkLength2, double &x, double &y, double theta1, double theta2){
	x = linkLength1 * cos(theta1) + linkLength2 * cos(theta1 + theta2);
	y = linkLength1 * sin(theta1) + linkLength2 * sin(theta1 + theta2);
}

bool inverseKinematics(double linkLength1, double linkLength2, double x, double y, double &theta1a, double &theta2a, double &theta1b, double &theta2b){
	// Reachability Check:
	// |L1 - L2| <= r <= L1 + L2
	// where r is the distance from base to target pos
	
	double r = sqrt((x * x) + (y * y));
	std::cout << "R was calculated to be " << r << "\n";
	std::cout << "abs difference = " << abs(linkLength1 - linkLength2) << "\n";
	std::cout << "sum = " << linkLength1 + linkLength2 << "\n";
	if (
		abs(linkLength1 - linkLength2) <= r &&
		linkLength1 + linkLength2 >= r
	){
		double cosTheta2 = (x * x + y * y - linkLength1 * linkLength1 - linkLength2 * linkLength2) / (2 * linkLength1 * linkLength2);
		cosTheta2 = std::max(-1.0, std::min(1.0, cosTheta2));
		theta2a = atan2(sqrt(1 - cosTheta2 * cosTheta2), cosTheta2);
		theta2b = atan2(-sqrt(1 - cosTheta2 * cosTheta2), cosTheta2);
		theta1a = atan2(y, x) - atan2(linkLength2 * sin(theta2a), linkLength1 + linkLength2 * cos(theta2a));
		theta1b = atan2(y, x) - atan2(linkLength2 * sin(theta2b), linkLength1 + linkLength2 * cos(theta2b));
		return true;

	} else {
		return false;
	}
}

	


