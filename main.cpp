#include <iostream>
#include <math.h>
#include <iomanip> // set precision for cout

const float PI = 3.14159;

float toRad(float angleDegrees);
float toDeg(float angleRadians);

const double EPSILON = 1e-9;


int main() {
	float angle1 = 0, angle2 = 0, linkLength1 = 0, linkLength2 = 0;

	std::cout << std::fixed << std::setprecision(3);

	std::cout << "Angle of Link 1:";
	std::cin >> angle1;


	std::cout << "Angle of Link 2:";
	std::cin >> angle2;

	std::cout << "Length of Link 1 (in meters):";
	std::cin >> linkLength1;

	std::cout << "Length of Link 2 (in meters):";
	std::cin >> linkLength2;

	float x, y;

	x = linkLength1 * cosf(toRad(angle1)) + linkLength2 * cosf(toRad(angle1 + angle2));
	y = linkLength1 * sinf(toRad(angle1)) + linkLength2 * sinf(toRad(angle1 + angle2));


	std::cout << "Arm is at (" << x << ", " << y << ")";


}



float toDeg(float angleRadians){
	return (angleRadians/(2*PI))*360;
}

float toRad(float angleDegrees){
	return (angleDegrees/360)*2*PI;
}

