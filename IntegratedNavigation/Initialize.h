#ifndef INITIALIZE_H
#define INITIALIZE_H

#include <Eigen/Dense>
#include <utility>
#include "config.h"
#include "function.h"
#include "IMUData.h"

struct KalmanFilter {
    //卡尔曼滤波状态参数
    int RANK;
    int NOISE_RANK;
    Eigen::MatrixXd P;        // 状态协方差矩阵
    Eigen::MatrixXd Qc;       // 连续噪声协方差矩阵
    Eigen::VectorXd x;        // 状态向量
};

struct NavState {
    //惯导状态参数
    double time;
    Eigen::Vector3d pos;      // 位置 [纬度, 经度, 高度]
    Eigen::Vector3d vel;      // 速度 [东向, 北向, 天向]
    Eigen::Vector3d att;      // 姿态 [横滚, 俯仰, 偏航]
    Eigen::Matrix3d Cbn;      // 机体到导航的方向余弦矩阵
    Eigen::Quaterniond qbn;   // 机体到导航的四元数
    Eigen::Vector3d gyrbias;  // 陀螺仪偏置
    Eigen::Vector3d accbias;  // 加速度计偏置
    Eigen::Vector3d gyrscale; // 陀螺仪刻度因子
    Eigen::Vector3d accscale; // 加速度计刻度因子
    double Rm;                // 子午圈曲率半径
    double Rn;                // 卯酉圈曲率半径
    double gravity;           // 重力向量
};


class NavStateAndKf {
public:
    // 初始化卡尔曼滤波器和导航状态
    std::pair<KalmanFilter, NavState> Initialize(const Config& cfg);

    // 消除惯导数据中的系统误差（需要读取配置文件中的惯导标定结果）
    IMUData compensateIMUerror(const IMUData& thisimu, const NavState& navstate, double imudt);

    // 卡尔曼滤波的误差反馈
    // 将卡尔曼滤波器估计出的 “误差状态（kf.x）” 反馈到真实的导航状态（navstate）中，修正导航误差；同时重置滤波器的误差状态，完成一次完整的滤波闭环。
    static std::pair<KalmanFilter, NavState> ErrorFeedback(const KalmanFilter& kf, const NavState& navstate);

    // 导航状态递推，更新卡尔曼滤波 计算状态转移矩阵和过程噪声
    static KalmanFilter InsPropagate(const NavState& navstate, const IMUData& thisimu, double dt, KalmanFilter kf, double corrtime);

};

#endif // INITIALIZE_H