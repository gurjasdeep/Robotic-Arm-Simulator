#include <iostream>
#include <vector>
#include <math.h> // trigno functions
#include <algorithm> // max and min
#include <stdexcept> // throw errors
#include <variant> // use variant in parameter
#include <iomanip> // set precision for cout

enum class InterpolateMode {
	FIXED_COUNT,
	FIXED_STEP
};

double toRad(double angleDegrees);
double toDeg(double angleRadians);

bool inverseKinematics(double linkLength1, double linkLength2, double x, double y, double &theta1a, double &theta2a, double &theta1b, double &theta2b);
void forwardKinematics(double linkLength1, double linkLength2, double &x, double &y, double theta1, double theta2);

void linearTrajectory(double startX, double startY, double endX, double endY, double L1, double L2);

double calcDistance(const std::vector<double>& start, const std::vector<double>& end);

std::vector<std::vector<double>> interpolate(const std::vector<double>& start, const std::vector<double>& end, InterpolateMode mode, std::variant<int, double> parameter);

void forwardDebugOutput();
void inverseDebugOutput();
void interpolateDebugOutput(InterpolateMode mode); 

const double EPSILON = 1e-9;
const double PI = 3.14159265359; 



int main() {
	std::cout << std::fixed << std::setprecision(3);
	char option = '\0';

	while (option != 'q'){
		std::cout << "\n\nWelcome to Robot Arm Simulator version alpha\n1. Forward Kinematics\n2. Inverse Kinematics\n3. Fixed Count Interpolate\n4. Fixed Step Interpolate\nq - quit.\n>>" ;
		std::cin >> option;
		switch (option){
			case '1':
				forwardDebugOutput();
				break;
			case '2':
				inverseDebugOutput();
				break;
			case '3':
				interpolateDebugOutput(InterpolateMode::FIXED_COUNT);
				break;
			case '4':
				interpolateDebugOutput(InterpolateMode::FIXED_STEP);
				break;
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

void linearTrajectory(double startX, double startY, double endX, double endY, double L1, double L2){
	// Generate points between start and end,
	std::vector<std::vector<double>> points;
	// Calculate IK for every point
	// choose elbow config closest to prev join config
	// store points in array/vector
	// detect if any point is unreachable
	// print generated traj.
	
}

std::vector<std::vector<double>> interpolate(const std::vector<double>& start, const std::vector<double>& end, InterpolateMode mode, std::variant<int, double> parameter){
	if (start.size() != end.size()){
		throw std::invalid_argument("start and end vectors are of different dimensions!");

	}
	int segment_size = 0;

	if (mode==InterpolateMode::FIXED_STEP){
		std::cout << "getting stepsize from parameter\n";
		double* step_size = std::get_if<double>(&parameter);
		if (step_size == nullptr){
			throw std::invalid_argument("Expected double step size");
		}
		std::cout << "Step size is not null pointer\n";
		if (*step_size <= 0){
			throw std::invalid_argument("Step size should be more than 0");
		}
		std::cout << "Step size is " << *step_size << "\n";


		double distance = calcDistance(start, end);
		
		std::cout << "calcuated distance " << distance << "\n";
		
		segment_size = distance / *step_size;

		std::cout << "Calculated Segment size " << segment_size << " With ste p size set as " << *step_size << "\n";
	} else if (mode==InterpolateMode::FIXED_COUNT){
		int *segment_size_ptr;
		segment_size_ptr = std::get_if<int>(&parameter);
		if (segment_size_ptr == nullptr){
			throw std::invalid_argument("Expected int segment size");
		}
		segment_size = *segment_size_ptr;
	}
	else {
		throw std::invalid_argument("invalid Interpolate Mode");
	}

	


	uint8_t dimension_count = start.size();
	std::vector<std::vector<double>> points(segment_size+1, std::vector<double>(start.size()));
	double t = 0.0;

	for (int i = 0; i <= segment_size;i++){
		
		t = static_cast<double>(i) / segment_size;

		for (int d = 0; d < dimension_count; d++){

			points[i][d] = start[d] + t*(end[d] - start[d]);

		}

		
	}
	return points;
}

void interpolateDebugOutput(InterpolateMode mode){
	size_t dimensions = 0;
	std::cout << "How many dimensions? - ";
	std::cin >> dimensions;

	std::cout << "Ok " << dimensions << " Dimensions\n";

	std::vector<double> start;
	std::vector<double> end;
	
	double coord;
	for (int i = 0; i < dimensions; i++){
		std::cout << "Dimension " << i+1 << " Start Coordinate:";
		std::cin >> coord;
		start.push_back(coord);
	}
	for (int i = 0; i < dimensions; i++ ){
		std::cout << "Dimension " << i+1 << " End Coordinate:";
		std::cin >> coord;
		end.push_back(coord);
	}
	
	int segment_size;
	double step_size;
	std::vector<std::vector<double>> points;
	if (mode == InterpolateMode::FIXED_COUNT){
		std::cout << "Segment Size? - ";
		std::cin >> segment_size;

	points = interpolate(start, end, InterpolateMode::FIXED_COUNT, segment_size);
	}
	else if (mode == InterpolateMode::FIXED_STEP){
		std::cout << "Step Size? - ";
		std::cin >> step_size;

		points = interpolate(start, end, InterpolateMode::FIXED_STEP, step_size);
	}
	for (int point = 0; point < points.size(); point++){
		std::cout << "Point " << point+1 << ": { ";
		for (int d = 0; d < dimensions; d++){
			std::cout << points[point][d] << " ";
		}
		std::cout << "}\n";
	}
}

double calcDistance(const std::vector<double>& start, const std::vector<double>& end){

	if (start.size() != end.size()){
		throw std::invalid_argument("Start and end are not of the same size!");
	}

	size_t d = start.size();
	double distanceSq = 0;

	for (int i = 0; i < d; i++){
		distanceSq += (end[i] - start[i]) * (end[i] - start[i]);
	}

	return sqrt(distanceSq);

}

