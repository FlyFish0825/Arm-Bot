
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>

using namespace Eigen;
using namespace std;

// 六自由度机械臂
constexpr int DOF = 6;

// 类型定义
using Vec3 = Vector3d;
using Mat3 = Matrix3d;
using Vec6 = Matrix<double, 6, 1>;
using Mat6 = Matrix<double, 6, 6>;

int main()
{
    // 1. 关节状态
    Vec6 q = Vec6::Zero();
    Vec6 dq = Vec6::Zero();
    Vec6 ddq = Vec6::Zero();

    // 2. 旋转矩阵
    Mat3 R = Mat3::Identity();

    // 3. 齐次变换
    Matrix4d T = Matrix4d::Identity();

    T.block<3,3>(0,0) = R;
    T.block<3,1>(0,3) = Vec3(0.1, 0.2, 0.3);

    // 4. 位置和姿态
    Vec3 position = T.block<3,1>(0,3);
    Mat3 rotation = T.block<3,3>(0,0);

    // 5. 向量运算
    Vec3 a(1, 2, 3);
    Vec3 b(4, 5, 6);

    double dot = a.dot(b);
    Vec3 cross = a.cross(b);

    // 6. 矩阵求解
    Mat6 M = Mat6::Identity();
    Vec6 tau = Vec6::Ones();

    Vec6 acceleration = M.ldlt().solve(tau);

    // 7. 输出
    cout << "Position:\n" << position << endl;
    cout << "Cross:\n" << cross << endl;
    cout << "Acceleration:\n" << acceleration << endl;

    return 0;
}
