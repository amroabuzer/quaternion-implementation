#include "quaternion.h"
#include <iostream>
#include <numbers>
#include <cmath>

int main(){
    std::array<float, 4> quat_1_vals = {0.0, 1.0, 0.0, 0.0};
    std::array<float, 4> quat_2_vals = {0.0, 0.0, 1.0, 0.0};
    Quaternion quat_1 = Quaternion(quat_1_vals);
    Quaternion quat_2 = Quaternion(quat_2_vals);
    auto quat_3 = quat_1 + quat_2;
    std::cout << quat_3 << std::endl;
    auto quat_4 = quat_1 * quat_2;
    std::cout << quat_4 << std::endl;
    auto quat_5 = quat_1.conjugate();
    std::cout << quat_5 << std::endl;
    auto quat_6 = quat_1.invert();
    std::cout << quat_6 << std::endl;

    std::cout << "-------" << std::endl;
    float pi = 3.14159265358979323846;
    std::array<float, 3> axis_of_rotation{0.0, 1.0, 0.0};
    Quaternion rotated_q = Quaternion::rotateQuaternion(quat_1, pi, axis_of_rotation);
    std::cout << rotated_q << std::endl;
}