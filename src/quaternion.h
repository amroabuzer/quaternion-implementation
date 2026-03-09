#ifndef QUATERNION_H
#define QUATERNION_H

#include<iostream>
#include<vector>
#include<array>
#include<tuple>

class Quaternion{
    public:
        Quaternion(float& q_0, float& q_1, float& q_2, float& q_3);
        Quaternion(const std::vector<float>& q);
        Quaternion(const std::array<float, 4>& q);
        Quaternion(const std::tuple<float, float, float, float>& q);
        const std::array<float, 4>& getQuaternion() const;
        void printQuaternion();
        const Quaternion operator+(const Quaternion& q_2) const;
        const Quaternion operator*(const Quaternion& q_2) const;
        friend std::ostream& operator<<(std::ostream& os, const Quaternion& q);
        const Quaternion conjugate() const;
        const Quaternion invert();
        float norm() const;
        static Quaternion vectorToQuaternion(std::array<float, 3> vector);
        static Quaternion rotateQuaternion(const Quaternion& q, float theta, std::array<float, 3> axis_of_rotation);
        const Quaternion rotateQuaternion(std::array<float, 3> vector, float theta, std::array<float, 3> axis_of_rotation);
    private:
        bool isValidQuaternion() const;
        const std::array<float, 4> q;
};

#endif