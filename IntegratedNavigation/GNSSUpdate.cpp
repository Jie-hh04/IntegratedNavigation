#include "GNSSUpdate.h"
#include <iostream>
#include <string>
#include "function.h"


KalmanFilter GNSSUpdate::gnssUpdate(NavState& navstate, const GnssData& gnssdata, KalmanFilter& kf,
    const std::vector<double>& antlever, bool usegnssvel,
    const IMUData& thisimu, double dt)
{
    Function::Parameters param;

    if (dt <= 0.0) {
        std::cerr << "Invalid dt in gnssUpdate: " << dt << std::endl;
        return kf;
    }

    Eigen::Vector3d antLeverEigen(antlever[0], antlever[1], antlever[2]);

    // ---------- GNSS position update ----------
    // 残差 Z 的顺序是 [North, East, Down]
    Eigen::Vector3d gnssposstd(gnssdata.NorthStd, gnssdata.EastStd, gnssdata.UpStd);

    if (gnssposstd(0) > 5 || gnssposstd(1) > 5 || gnssposstd(2) > 5) {
        std::cout << "WARNING: Abandon gnss position measurement at: " << gnssdata.timestamp << std::endl;
    }
    else {
        Eigen::Vector3d gnssPos(gnssdata.Lat, gnssdata.Lon, gnssdata.EllipHgt);

        double Rm_plus_h = navstate.Rm + navstate.pos(2);
        double Rn_plus_h = navstate.Rn + navstate.pos(2);

        Eigen::Matrix3d DR;
        DR << Rm_plus_h, 0, 0,
            0, Rn_plus_h* cos(navstate.pos(0)), 0,
            0, 0, -1;

        Eigen::Vector3d Z = DR * (navstate.pos - gnssPos) + navstate.Cbn * antLeverEigen;

        Eigen::Matrix3d R = gnssposstd.array().square().matrix().asDiagonal();
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kf.RANK);
        H.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity();
        H.block(0, 6, 3, 3) = Function::skew(navstate.Cbn * antLeverEigen);

        Eigen::MatrixXd K = kf.P * H.transpose() * (H * kf.P * H.transpose() + R).inverse();
        kf.x += K * (Z - H * kf.x);
        kf.P = (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H) * kf.P *
            (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H).transpose() + K * R * K.transpose();
    }

    // ---------- GNSS velocity update ----------
    if (usegnssvel) {
        // 残差 Z 的顺序应与 navstate.vel 一致，为 [North, East, Down]
        Eigen::Vector3d gnssvelstd(gnssdata.NorthVelStd, gnssdata.EastVelStd, gnssdata.UpVelStd);

        if (gnssvelstd(0) > 1 || gnssvelstd(1) > 1 || gnssvelstd(2) > 1) {
            std::cout << "WARNING: Abandon gnss velocity measurement at: " << gnssdata.timestamp << std::endl;
        }
        else {
            Eigen::Vector3d wie_n;
            wie_n << param.wie * cos(navstate.pos(0)), 0, -param.wie * sin(navstate.pos(0));

            Eigen::Vector3d wen_n;
            wen_n << navstate.vel(1) / (navstate.Rn + navstate.pos(2)),
                -navstate.vel(0) / (navstate.Rm + navstate.pos(2)),
                -navstate.vel(1) * tan(navstate.pos(0)) / (navstate.Rn + navstate.pos(2));

            Eigen::Vector3d win_n = wie_n + wen_n;

            // 这里的 thisimu 应传“补偿后且与GNSS时刻一致”的 IMU 增量
            Eigen::Vector3d wib_b(thisimu.gyro_x / dt, thisimu.gyro_y / dt, thisimu.gyro_z / dt);

            Eigen::Vector3d vel_ant = navstate.vel
                - Function::skew(win_n) * navstate.Cbn * antLeverEigen
                - navstate.Cbn * Function::skew(antLeverEigen) * wib_b;

            // 将 GNSS ENU 速度转成 NED 顺序
            Eigen::Vector3d gnssVel(gnssdata.LocalVN, gnssdata.LocalVE, -gnssdata.LocalVU);

            Eigen::Vector3d Z = vel_ant - gnssVel;
            Eigen::Matrix3d R = gnssvelstd.array().square().matrix().asDiagonal();

            Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kf.RANK);
            H.block(0, 3, 3, 3) = Eigen::Matrix3d::Identity();
            H.block(0, 6, 3, 3) = -Function::skew(win_n) * Function::skew(navstate.Cbn * antLeverEigen) -
                Function::skew(navstate.Cbn * Function::skew(antLeverEigen) * wib_b);
            H.block(0, 9, 3, 3) = -navstate.Cbn * Function::skew(antLeverEigen);
            H.block(0, 15, 3, 3) = -navstate.Cbn * Function::skew(antLeverEigen) * wib_b.asDiagonal();

            Eigen::MatrixXd K = kf.P * H.transpose() * (H * kf.P * H.transpose() + R).inverse();
            kf.x += K * (Z - H * kf.x);
            kf.P = (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H) * kf.P *
                (Eigen::MatrixXd::Identity(kf.RANK, kf.RANK) - K * H).transpose() + K * R * K.transpose();
        }
    }

    return kf;
}