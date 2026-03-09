#include "quaternion.h"
#include<Eigen/Dense>
#include<vector>
#include<cmath>

Quaternion::Quaternion(float& q_0, float& q_1, float& q_2, float& q_3)
    : q{q_0, q_1, q_2, q_3} {}

Quaternion::Quaternion(const std::vector<float>& q)
    : q{q[0], q[1], q[2], q[3]} {}

Quaternion::Quaternion(const std::array<float, 4>& q)
    : q{q[0], q[1], q[2], q[3]} {
        if (!this->isValidQuaternion()){
            std::cout << "not a valid quaternion for rotation" << std::endl; 
        }
        else {
            std::cout << "valid quaternion for rotation" << std::endl; 
        }
    }

Quaternion::Quaternion(const std::tuple<float, float, float, float>& q)
    : q{std::get<0>(q), std::get<1>(q), std::get<2>(q), std::get<3>(q)} {}

const std::array<float, 4>& Quaternion::getQuaternion() const{
    return this->q;
}

void Quaternion::printQuaternion(){
    for(auto& q_i: this->q){
        std::cout << q_i << std::endl;
    }
}

const Quaternion Quaternion::operator+(const Quaternion& q_2) const{
    std::array<float, 4> q_2_values = q_2.getQuaternion();
    std::array<float, 4> q_3_values;
    for(int i=0; i<4; i++){
        q_3_values[i] = q_2_values[i] + this->q[i];
    }
    return Quaternion(q_3_values);
}

const Quaternion Quaternion::operator*(const Quaternion& q_2) const{
    std::array<float, 4> q_2_values = q_2.getQuaternion();
    std::array<float, 4> q_3_values;
    q_3_values[0] =   this->q[0] * q_2_values[0] \
                    - this->q[1] * q_2_values[1] \
                    - this->q[2] * q_2_values[2] \
                    - this->q[3] * q_2_values[3];

    q_3_values[1] =   this->q[0] * q_2_values[1] \
                    + this->q[1] * q_2_values[0] \
                    + this->q[2] * q_2_values[3] \
                    - this->q[3] * q_2_values[2];

    q_3_values[2] =   this->q[0] * q_2_values[2] \
                    - this->q[1] * q_2_values[3] \
                    + this->q[2] * q_2_values[0] \
                    + this->q[3] * q_2_values[1];

    q_3_values[3] =   this->q[0] * q_2_values[3] \
                    + this->q[1] * q_2_values[2] \
                    - this->q[2] * q_2_values[1] \
                    + this->q[3] * q_2_values[0];
    return Quaternion(q_3_values);    
}

const Quaternion Quaternion::invert(){
    const Quaternion conjugate = this->conjugate();
    float norm_squared = std::pow(this->norm(), 2);
    std::array<float, 4> conjugate_values = conjugate.getQuaternion(); 
    std::array<float, 4> inverse_values;
    for (int i=0; i<4; i++){
        inverse_values[i] = conjugate_values[i] / norm_squared;
    }
    return Quaternion(inverse_values);
}

const Quaternion Quaternion::conjugate() const{
    std::array<float, 4> q_conjugate = this->q;
    q_conjugate[1] = -q_conjugate[1];
    q_conjugate[2] = -q_conjugate[2];
    q_conjugate[3] = -q_conjugate[3];
    return Quaternion(q_conjugate);
}

float Quaternion::norm() const{
    float norm = 0.0f;
    for(auto& q_i: this->q){
        norm += q_i * q_i;
    }
    return std::pow(norm, 0.5);
}

std::ostream& operator<<(std::ostream& os, const Quaternion& q){
    os << "(" << q.q[0] << ", " << q.q[1] << ", " << q.q[2] << ", " << q.q[3] << ")";
    return os;
}

bool Quaternion::isValidQuaternion() const{
    std::array<float,4> q_temp = this->q;
    Eigen::Map<Eigen::Vector4f> eigen_q(q_temp.data());
    float check = eigen_q.transpose() * eigen_q;
    if (check==1.0f){return true;}
    return false;
}

Quaternion Quaternion::vectorToQuaternion(std::array<float, 3> vector){
    std::array<float, 4> q = {0.0f, vector[0], vector[1], vector[2]};
    return Quaternion(q);
}

Quaternion Quaternion::rotateQuaternion(const Quaternion& q, float theta, std::array<float, 3> axis_of_rotation){
    Eigen::Map<Eigen::Vector3f> axis_of_rotation_eigen(axis_of_rotation.data());
    float norm = axis_of_rotation_eigen.norm();
    if (norm != 1.0f){axis_of_rotation_eigen = axis_of_rotation_eigen / norm;}
    std::array<float, 3> normalized_axis = {axis_of_rotation_eigen[0], axis_of_rotation_eigen[1], axis_of_rotation_eigen[2]}; 
    std::array<float, 4> rotation_around_axis = {std::cos(theta/2), std::sin(theta/2) * axis_of_rotation_eigen[0], std::sin(theta/2) * axis_of_rotation_eigen[1], std::sin(theta/2) * axis_of_rotation_eigen[2]};
    Quaternion quaternion_rotation_around_axis = Quaternion(rotation_around_axis);
    return (quaternion_rotation_around_axis * q * quaternion_rotation_around_axis.conjugate());
}