#ifndef ATTITUDE_MATH_H
#define ATTITUDE_MATH_H

#define _USE_MATH_DEFINES
#include <Eigen/Dense>
#include <stdexcept>
#include <cmath>
#include "IMUData.h"

class Function {
public:
    // 定义矩阵和向量类型（使用Eigen）
    using Matrix3d = Eigen::Matrix3d;
    using Vector3d = Eigen::Vector3d;

    struct Parameters {
        double D2R;  // 度转弧度
        double R2D;  // 弧度转度
        double wie;  // 地球自转角速度(rad/s)
        double e_e2;  // 地球扁率的平方
        double e_a;   // 地球长半轴(米)

        Parameters();
    };


    /**
     * 将方向余弦矩阵(DCM)转换为欧拉角(roll, pitch, heading)
     * 遵循3-2-1旋转顺序(Z-Y-X)，适用于NED坐标系
     * @param dcm 3x3方向余弦矩阵
     * @return 欧拉角向量 [roll, pitch, heading] (单位:弧度)
     */
    static Vector3d DCM2Euler(const Matrix3d& dcm);

    /**
     * 将欧拉角(phi, theta, psi)转换为方向余弦矩阵(DCM)
     * 遵循3-2-1旋转顺序(Z-Y-X)，适用于NED坐标系
     * @param euler 欧拉角向量 [phi, theta, psi] (单位:弧度)
     * @return 3x3方向余弦矩阵
     */
    static Matrix3d Euler2DCM(const Vector3d& euler);

    /**
     * 欧拉角转四元数
     * @param euler 欧拉角向量 [roll, pitch, yaw] (单位:度)
     * @return 四元数 [qw, qx, qy, qz]
     */
    static Eigen::Vector4d Euler2Quaternion(const Eigen::Vector3d& euler);

    /**
     * 计算重力加速度(基于WGS-84模型)
     * @param B 纬度(弧度)
     * @param H 高度(米)
     * @return 重力加速度(m/s²)
     */
    static double getGravity(double B, double H);

    /**
     * 计算子午圈曲率半径
     * @param phi 纬度(弧度)
     * @return 子午圈曲率半径(米)
     */
    static double getRm(double phi);

    /**
     * 计算卯酉圈曲率半径
     * @param phi 纬度(弧度)
     * @return 卯酉圈曲率半径(米)
     */
    static double getRn(double phi);

    /**
     * IMU数据插值函数，利用上一历元和下一历元的IMU数据，来插值出GNSS数据时间下的IMU数据
     * @param lastimu 上一时刻IMU数据 [时间戳; 角速度(3); 加速度(3)]
     * @param thisimu 当前时刻IMU数据 [时间戳; 角速度(3); 加速度(3)]
     * @param intertime 插值时间点
     * @return 插值结果 [firstimu, secondimu]
     */
    static std::pair<IMUData, IMUData>interpolate(const IMUData& lastimu, const IMUData& thisimu, double intertime);

    /**
     * 四元数转方向余弦矩阵(DCM)
     * @param q 四元数 [qw, qx, qy, qz]
     * @return 3x3方向余弦矩阵
     */
    static Eigen::Matrix3d Quaternion2DCM(const Eigen::Vector4d& q);

    /**
     * 四元数乘法 p⊗q
     * @param p 四元数 [qw, qx, qy, qz]
     * @param q 四元数 [qw, qx, qy, qz]
     * @return 相乘结果四元数
     */
    static Eigen::Vector4d QuaternionMultiply(const Eigen::Vector4d& p, const Eigen::Vector4d& q);

    /**
     * 旋转向量转四元数
     * @param vec 旋转向量 [x, y, z]（模长为旋转角度，方向为旋转轴）
     * @return 四元数 [qw, qx, qy, qz]
     */
    static Eigen::Vector4d Rotvec2Quat(const Eigen::Vector3d& vec);

    /**
     * 向量转反对称矩阵
     * @param vector31 三维向量
     * @return 3x3反对称矩阵
     */
    static Eigen::Matrix3d skew(const Eigen::Vector3d& vector31);
};

#endif // ATTITUDE_MATH_H