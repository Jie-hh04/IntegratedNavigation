#ifndef ATTITUDE_UPDATER_H
#define ATTITUDE_UPDATER_H

#include <Eigen/Dense>
#include <vector>
#include "IMUData.h"
class AttitudeUpdater {
public:
    // 姿态更新函数
    // 获取更新后的姿态矩阵
    Eigen::Matrix3d postureUpdate(
        const Eigen::Matrix3d& cbn_k_1,
        const Eigen::Vector3d& v_k_1n,
        const Eigen::Vector3d& position_k_1,
        const IMUData& data_k_1,
        const IMUData& data_k);

private:
    // 计算b系姿态变化对应的等效旋转矢量
    Eigen::Vector3d equRVbGet(const Eigen::Vector3d& dTheta_k, const Eigen::Vector3d& dTheta_k_1);

    // 计算n系姿态变化对应的等效旋转矢量
    Eigen::Vector3d equRVnGet(double phi_k_1, double h_k_1, const Eigen::Vector3d& v_k_1n);

    // 向量转反对称矩阵
    Eigen::Matrix3d skewMatrix(const Eigen::Vector3d& v);

    // 由等效旋转矢量得到姿态变换矩阵
    Eigen::Matrix3d equRVtoC(const Eigen::Vector3d& EquPV, char type);

    // 获得某个纬度处的子午圈半径和卯酉圈半径
    Eigen::Vector2d rmnGet(double phi);

    // 获得地球自转角速度在n系下的投影
    Eigen::Vector3d wienGet(double phi);

    // 获得载体相对地球角速度在n系下的投影
    Eigen::Vector3d wennGet(const Eigen::Vector3d& v, const Eigen::Vector2d& R, double h, double phi);

    // 地球自转速率
    const double we = 7.292115E-5;
    // 采样时间间隔
    const double detat = (1.0 / 125.0);
    // WGS84椭球体长半轴
    const double a = 6378137.0;
    // WGS84椭球体扁率
    const double e = 0.08181919104;
};

#endif // ATTITUDE_UPDATE_H    