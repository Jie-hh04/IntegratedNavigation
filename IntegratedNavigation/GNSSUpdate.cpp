#include "GNSSUpdate.h"
#include <iostream>
#include <string>
#include "function.h"


KalmanFilter GNSSUpdate::gnssUpdate(NavState& navstate, const GnssData& gnssdata, KalmanFilter& kf,
    const std::vector<double>& antlever, bool usegnssvel,
    const IMUData& thisimu, double dt) {

    Function::Parameters param;

    Eigen::Vector3d antLeverEigen(antlever[0], antlever[1], antlever[2]);

    // GNSS position update
    Eigen::Vector3d gnssposstd(gnssdata.EastStd, gnssdata.NorthStd, gnssdata.UpStd);
    if (gnssposstd(0) > 5 || gnssposstd(1) > 5 || gnssposstd(2) > 5) {
        std::cout << "WARNING: Abandon gnss position measurement at: " << gnssdata.timestamp << std::endl;
    }
    else {
        // 构建位置观测向量（纬度、经度、高度）
        Eigen::Vector3d gnssPos(gnssdata.Lat,
            gnssdata.Lon,
            gnssdata.EllipHgt);

        // measurement innovation
        double Rm_plus_h = navstate.Rm + navstate.pos(2);
        double Rn_plus_h = navstate.Rn + navstate.pos(2);
        Eigen::Matrix3d DR;//地球曲率修正矩阵
        DR << Rm_plus_h, 0, 0,
            0, Rn_plus_h* cos(navstate.pos(0)), 0,
            0, 0, -1;
        Eigen::Vector3d Z = DR * (navstate.pos - gnssPos) + navstate.Cbn * antLeverEigen;//观测残差：惯性导航位置 - GNSS位置（含曲率+杆臂修正）

        // measurement matrix and noise matrix
        Eigen::Matrix3d R = gnssposstd.array().square().matrix().asDiagonal();//gnss观测噪声矩阵
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kf.RANK);
        H.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity();
        H.block(0, 6, 3, 3) = Function::skew(navstate.Cbn * antLeverEigen);

        // update covariance and state vector
        Eigen::MatrixXd K = kf.P * H.transpose() * (H * kf.P * H.transpose() + R).inverse();// 1. 计算卡尔曼增益K：权衡“IMU预测的可靠性”和“GNSS观测的可靠性”
        kf.x += K * (Z - H * kf.x);// 2. 修正误差状态kf.x：用增益K乘以残差，抵消IMU递推的位置误差
        kf.P = (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H) * kf.P *
            (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H).transpose() + K * R * K.transpose();
        // 3. 修正协方差矩阵kf.P：降低误差的不确定性（修正后P会变小）
    }

    // GNSS velocity update
    if (usegnssvel) {
        Eigen::Vector3d gnssvelstd(gnssdata.EastVelStd, gnssdata.NorthVelStd, gnssdata.UpVelStd);
        if (gnssvelstd(0) > 1 || gnssvelstd(1) > 1 || gnssvelstd(2) > 1) {
            std::cout << "WARNING: Abandon gnss velocity measurement at: " << gnssdata.timestamp << std::endl;
        }
        else {
            // 计算地球自转角速度在导航系下的分量
            Eigen::Vector3d wie_n;
            wie_n << param.wie * cos(navstate.pos(0)), 0, -param.wie * sin(navstate.pos(0));

            // 计算导航系相对地球的角速度
            Eigen::Vector3d wen_n;
            wen_n << navstate.vel(1) / (navstate.Rn + navstate.pos(2)),
                -navstate.vel(0) / (navstate.Rm + navstate.pos(2)),
                -navstate.vel(1) * tan(navstate.pos(0)) / (navstate.Rn + navstate.pos(2));

            Eigen::Vector3d win_n = wie_n + wen_n;

            // 计算 IMU 角速度（转换为 rad/s）
            Eigen::Vector3d wib_b(thisimu.gyro_x, thisimu.gyro_y, thisimu.gyro_z);

            // 计算天线位置处的速度（考虑杆臂效应）
            Eigen::Vector3d vel_ant = navstate.vel - Function::skew(win_n) * navstate.Cbn * antLeverEigen -
                navstate.Cbn * Function::skew(antLeverEigen) * wib_b;

            // 构建速度观测向量
            Eigen::Vector3d gnssVel(gnssdata.LocalVE, gnssdata.LocalVN, gnssdata.LocalVU);

            // measurement innovation
            Eigen::Vector3d Z = vel_ant - gnssVel;
            Eigen::Matrix3d R = gnssvelstd.array().square().matrix().asDiagonal();
            Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kf.RANK);
            H.block(0, 3, 3, 3) = Eigen::Matrix3d::Identity();
            H.block(0, 6, 3, 3) = -Function::skew(win_n) * Function::skew(navstate.Cbn * antLeverEigen) -
                Function::skew(navstate.Cbn * Function::skew(antLeverEigen) * wib_b);
            H.block(0, 9, 3, 3) = -navstate.Cbn * Function::skew(antLeverEigen);
            H.block(0, 15, 3, 3) = -navstate.Cbn * Function::skew(antLeverEigen) * wib_b.asDiagonal();

            // update covariance and state vector
            Eigen::MatrixXd K = kf.P * H.transpose() * (H * kf.P * H.transpose() + R).inverse();
            kf.x += K * (Z - H * kf.x);
            kf.P = (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H) * kf.P *
                (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H).transpose() + K * R * K.transpose();
        }
    }

    return kf;
}