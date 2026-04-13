#ifndef IMU_UPDATE_H
#define IMU_UPDATE_H

#include <Eigen/Dense>
#include <vector>
#include "IMUData.h"

class SpeedUpdater {
public:
    // 速度更新函数
    Eigen::Vector3d Speedupdate(
        const Eigen::Matrix3d& cbn_k_1,    // 前一时刻姿态矩阵 [n系到b系的转换矩阵]
        const Eigen::Vector3d& v_k_2n,     // k-2时刻速度（n系）
        const Eigen::Vector3d& v_k_1n,     // k-1时刻速度（n系）
        const Eigen::Vector3d& position_k_2, // k-2时刻位置 [纬度, 经度, 高程]（单位：rad, rad, m）
        const Eigen::Vector3d& position_k_1, // k-1时刻位置
        const IMUData& data_k_1,    // k-1时刻IMU数据
        const IMUData& data_k,      // k时刻IMU数据
        bool correct = true         // 修正标志（保留参数兼容原逻辑）
    );

private:
    // 辅助计算函数
    Eigen::Vector2d rmnGet(double phi) const;
    Eigen::Vector3d wienGet(double phi) const;
    Eigen::Vector3d wennGet(const Eigen::Vector3d& v, double RM, double RN, double h, double phi) const;
    Eigen::Matrix3d skewMatrix(const Eigen::Vector3d& v) const;
    double gpnGet(double phi, double h) const;
};

#endif // IMU_UPDATE_H    