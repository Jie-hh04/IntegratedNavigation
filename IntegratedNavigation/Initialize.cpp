#include "Initialize.h"
#include <cmath>
#include "function.h"

using namespace Eigen;

std::pair<KalmanFilter, NavState> NavStateAndKf::Initialize(const Config& cfg) {

    if (cfg.corrTime <= 0.0) {
        throw std::runtime_error("cfg.corrTime must be positive.");
    }

    // 卡尔曼滤波器参数初始化
    KalmanFilter kf;
    kf.RANK = 21;
    kf.NOISE_RANK = 18;
    kf.P = MatrixXd::Zero(kf.RANK, kf.RANK);//误差状态的协方差矩阵
    kf.Qc = MatrixXd::Zero(kf.NOISE_RANK, kf.NOISE_RANK);
    kf.x = VectorXd::Zero(kf.RANK);

    // 初始化连续噪声协方差矩阵 Qc
    kf.Qc.block(0, 0, 3, 3) = pow(cfg.accVRW, 2) * Matrix3d::Identity();
    kf.Qc.block(3, 3, 3, 3) = pow(cfg.gyrARW, 2) * Matrix3d::Identity();
    kf.Qc.block(6, 6, 3, 3) = 2 * pow(cfg.gyrBiasStd, 2) / cfg.corrTime * Matrix3d::Identity();
    kf.Qc.block(9, 9, 3, 3) = 2 * pow(cfg.accBiasStd, 2) / cfg.corrTime * Matrix3d::Identity();
    kf.Qc.block(12, 12, 3, 3) = 2 * pow(cfg.gyrScaleStd, 2) / cfg.corrTime * Matrix3d::Identity();
    kf.Qc.block(15, 15, 3, 3) = 2 * pow(cfg.accScaleStd, 2) / cfg.corrTime * Matrix3d::Identity();

    // 初始化状态协方差矩阵 P0
    kf.P.block(0, 0, 3, 3) = Matrix3d::Zero();
    kf.P(0, 0) = pow(cfg.initPosStd[0], 2);
    kf.P(1, 1) = pow(cfg.initPosStd[1], 2);
    kf.P(2, 2) = pow(cfg.initPosStd[2], 2);

    kf.P.block(3, 3, 3, 3) = Matrix3d::Zero();
    kf.P(3, 3) = pow(cfg.initVelStd[0], 2);
    kf.P(4, 4) = pow(cfg.initVelStd[1], 2);
    kf.P(5, 5) = pow(cfg.initVelStd[2], 2);

    kf.P.block(6, 6, 3, 3) = Matrix3d::Zero();
    kf.P(6, 6) = pow(cfg.initAttStd[0], 2);
    kf.P(7, 7) = pow(cfg.initAttStd[1], 2);
    kf.P(8, 8) = pow(cfg.initAttStd[2], 2);

    kf.P.block(9, 9, 3, 3) = Matrix3d::Zero();
    kf.P(9, 9) = pow(cfg.initGyrBiasStd[0], 2);
    kf.P(10, 10) = pow(cfg.initGyrBiasStd[1], 2);
    kf.P(11, 11) = pow(cfg.initGyrBiasStd[2], 2);

    kf.P.block(12, 12, 3, 3) = Matrix3d::Zero();
    kf.P(12, 12) = pow(cfg.initAccBiasStd[0], 2);
    kf.P(13, 13) = pow(cfg.initAccBiasStd[1], 2);
    kf.P(14, 14) = pow(cfg.initAccBiasStd[2], 2);

    kf.P.block(15, 15, 3, 3) = Matrix3d::Zero();
    kf.P(15, 15) = pow(cfg.initGyrScaleStd[0], 2);
    kf.P(16, 16) = pow(cfg.initGyrScaleStd[1], 2);
    kf.P(17, 17) = pow(cfg.initGyrScaleStd[2], 2);

    kf.P.block(18, 18, 3, 3) = Matrix3d::Zero();
    kf.P(18, 18) = pow(cfg.initAccScaleStd[0], 2);
    kf.P(19, 19) = pow(cfg.initAccScaleStd[1], 2);
    kf.P(20, 20) = pow(cfg.initAccScaleStd[2], 2);

    // 导航状态初始化
    NavState navstate;
    navstate.time = cfg.startTime;

    // 从vector<double>转换到Eigen::Vector3d
    navstate.pos << cfg.initPos[0], cfg.initPos[1], cfg.initPos[2];
    navstate.vel << cfg.initVel[0], cfg.initVel[1], cfg.initVel[2];
    navstate.att << cfg.initAtt[0], cfg.initAtt[1], cfg.initAtt[2];
    navstate.gyrbias << cfg.initGyrBias[0], cfg.initGyrBias[1], cfg.initGyrBias[2];
    navstate.accbias << cfg.initAccBias[0], cfg.initAccBias[1], cfg.initAccBias[2];
    navstate.gyrscale << cfg.initGyrScale[0], cfg.initGyrScale[1], cfg.initGyrScale[2];
    navstate.accscale << cfg.initAccScale[0], cfg.initAccScale[1], cfg.initAccScale[2];

    navstate.Cbn = Function::Euler2DCM(navstate.att);
    navstate.qbn = Function::Euler2Quaternion(navstate.att);
    navstate.Rm = Function::getRm(navstate.pos(0));  // 使用纬度计算Rm
    navstate.Rn = Function::getRn(navstate.pos(0));  // 使用纬度计算Rn
    navstate.gravity = Function::getGravity(navstate.pos(0), navstate.pos(2));  // 纬度和高度

    return std::make_pair(kf, navstate);
}


IMUData NavStateAndKf::compensateIMUerror(const IMUData& thisimu, const NavState& navstate, double imudt) {

    // 先完整复制，保留时间戳和其他字段
    IMUData newImuData = thisimu;

    // 构建陀螺仪和加速度计测量向量
    Eigen::Vector3d gyro(thisimu.gyro_x, thisimu.gyro_y, thisimu.gyro_z);
    Eigen::Vector3d acc(thisimu.acc_x, thisimu.acc_y, thisimu.acc_z);

    // 比例因子补偿分母
    Eigen::Vector3d gyroScaleDen = Eigen::Vector3d::Ones() + navstate.gyrscale;
    Eigen::Vector3d accScaleDen = Eigen::Vector3d::Ones() + navstate.accscale;

    // 这里默认假设 IMUData 存的是“增量”
    gyro = (gyro - imudt * navstate.gyrbias).cwiseQuotient(gyroScaleDen);
    acc = (acc - imudt * navstate.accbias).cwiseQuotient(accScaleDen);

    // 回写补偿后的 IMU 数据
    newImuData.gyro_x = gyro(0);
    newImuData.gyro_y = gyro(1);
    newImuData.gyro_z = gyro(2);
    newImuData.acc_x = acc(0);
    newImuData.acc_y = acc(1);
    newImuData.acc_z = acc(2);

    return newImuData;

}

//将卡尔曼滤波器估计出的 “误差状态（kf.x）” 反馈到真实的导航状态（navstate）中，修正导航误差；同时重置滤波器的误差状态，完成一次完整的滤波闭环。
std::pair<KalmanFilter, NavState> NavStateAndKf::ErrorFeedback(const KalmanFilter& kf_in, const NavState& navstate_in) {
    // 复制输入参数
    KalmanFilter kf = kf_in;
    NavState navstate = navstate_in;

    // 位置和速度更新
    Eigen::Matrix3d DR = Eigen::Matrix3d::Zero();
    DR(0, 0) = navstate.Rm + navstate.pos(2);
    DR(1, 1) = (navstate.Rn + navstate.pos(2)) * cos(navstate.pos(0));
    DR(2, 2) = -1.0;

    Eigen::Matrix3d DR_inv = DR.inverse();
    navstate.pos -= DR_inv * kf.x.segment(0, 3);
    navstate.vel -= kf.x.segment(3, 3);

    // 姿态更新
    Eigen::Vector4d qpn = Function::Rotvec2Quat(kf.x.segment(6, 3));
    Eigen::Vector4d qbn_vec(navstate.qbn.w(), navstate.qbn.x(), navstate.qbn.y(), navstate.qbn.z());
    Eigen::Vector4d new_qbn_vec = Function::QuaternionMultiply(qpn, qbn_vec);

    // 转换为Eigen四元数格式
    navstate.qbn = Eigen::Quaterniond(new_qbn_vec(0), new_qbn_vec(1), new_qbn_vec(2), new_qbn_vec(3));
    navstate.qbn.normalize(); // 确保四元数规范化

    // 更新方向余弦矩阵和欧拉角
    navstate.Cbn = Function::Quaternion2DCM(new_qbn_vec);
    navstate.att = Function::DCM2Euler(navstate.Cbn);

    // IMU误差更新
    navstate.gyrbias += kf.x.segment(9, 3);
    navstate.accbias += kf.x.segment(12, 3);
    navstate.gyrscale += kf.x.segment(15, 3);
    navstate.accscale += kf.x.segment(18, 3);

    // 更新参数
    navstate.Rm = Function::getRm(navstate.pos(0));
    navstate.Rn = Function::getRn(navstate.pos(0));
    navstate.gravity = Function::getGravity(navstate.pos(0), navstate.pos(2));

    // 重置状态向量
    kf.x.setZero();

    // 返回结果对
    return std::make_pair(kf, navstate);
}


KalmanFilter NavStateAndKf::InsPropagate(const NavState& navstate, const IMUData& thisimu,
    double dt, KalmanFilter kf, double corrtime) {

    // 获取系统参数
    Function::Parameters param;
    double e_omega = param.wie;

    // 提取导航状态参数
    Eigen::Vector3d pos = navstate.pos;
    Eigen::Vector3d vel = navstate.vel;
    Eigen::Matrix3d Cbn = navstate.Cbn;
    double Rm = navstate.Rm;
    double Rn = navstate.Rn;
    double gravity = navstate.gravity;

    // 提取IMU数据并计算角速度和加速度
    Eigen::Vector3d omega_ib(thisimu.gyro_x, thisimu.gyro_y, thisimu.gyro_z);
    Eigen::Vector3d acce_ib(thisimu.acc_x, thisimu.acc_y, thisimu.acc_z);
    // 再进行除法运算，将向量的每个元素都除以 dt
    omega_ib /= dt;
    acce_ib /= dt;

    // 计算地球自转角速度在导航坐标系中的分量
    Eigen::Vector3d wie_n(e_omega * cos(pos(0)), 0, -e_omega * sin(pos(0)));

    // 计算导航坐标系相对于地球的旋转角速度
    Eigen::Vector3d wen_n(
        vel(1) / (Rn + pos(2)),
        -vel(0) / (Rm + pos(2)),
        -vel(1) * tan(pos(0)) / (Rn + pos(2))
    );

    // 计算导航坐标系相对于惯性坐标系的旋转角速度
    Eigen::Vector3d win_n = wie_n + wen_n;

    // 初始化状态转移矩阵和噪声增益矩阵
    int rank = kf.RANK;// 误差状态向量的维度（21维：位置3+速度3+姿态3+陀螺零偏3+加计零偏3+陀螺刻度3+加计刻度3）
    Eigen::MatrixXd F = Eigen::MatrixXd::Zero(rank, rank);// 状态转移矩阵的微分形式（F矩阵）
    Eigen::MatrixXd PHI = Eigen::MatrixXd::Identity(rank, rank);// 状态转移矩阵（PHI），最终用于协方差递推
    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(rank, kf.NOISE_RANK);// 噪声增益矩阵（连接噪声和误差状态）

    // // 中间雅可比矩阵（描述“某一误差”对“另一误差”的影响）
    Eigen::Matrix3d fvr = Eigen::Matrix3d::Zero(); // 速度误差 对 位置误差 的雅可比
    Eigen::Matrix3d fvv = Eigen::Matrix3d::Zero();// 速度误差 对 速度误差 的雅可比
    Eigen::Matrix3d fphir = Eigen::Matrix3d::Zero();// 姿态误差 对 位置误差 的雅可比
    Eigen::Matrix3d fphiv = Eigen::Matrix3d::Zero();// 姿态误差 对 速度误差 的雅可比
    Eigen::Matrix3d frr = Eigen::Matrix3d::Zero();// 位置误差 对 位置误差 的雅可比

    // 填充位置相关的雅可比矩阵
    frr(0, 0) = -vel(2) / (Rm + pos(2));
    frr(0, 2) = vel(0) / (Rm + pos(2));
    frr(1, 0) = vel(1) * tan(pos(0)) / (Rn + pos(2));
    frr(1, 1) = -(vel(2) + vel(0) * tan(pos(0))) / (Rn + pos(2));
    frr(1, 2) = vel(1) / (Rn + pos(2));

    // 填充速度相关的雅可比矩阵
    fvr(0, 0) = -2 * vel(1) * e_omega * cos(pos(0)) / (Rm + pos(2)) -
        pow(vel(1), 2) / (pow(Rn + pos(2), 2) * pow(cos(pos(0)), 2));
    fvr(0, 2) = vel(0) * vel(2) / pow(Rm + pos(2), 2) -
        pow(vel(1), 2) * tan(pos(0)) / pow(Rn + pos(2), 2);
    fvr(1, 0) = 2 * e_omega * (vel(0) * cos(pos(0)) - vel(2) * sin(pos(0))) / (Rm + pos(2)) +
        vel(0) * vel(1) / (pow(Rn + pos(2), 2) * pow(cos(pos(0)), 2));
    fvr(1, 2) = vel(1) * vel(2) / pow(Rn + pos(2), 2) +
        vel(0) * vel(1) * tan(pos(0)) / pow(Rn + pos(2), 2);
    fvr(2, 0) = 2 * vel(1) * e_omega * sin(pos(0)) / (Rm + pos(2));
    fvr(2, 2) = -pow(vel(1), 2) / pow(Rn + pos(2), 2) -
        pow(vel(0), 2) / pow(Rm + pos(2), 2) +
        2 * gravity / (sqrt(Rm * Rn) + pos(2));

    // 填充速度对速度的雅可比矩阵
    fvv(0, 0) = vel(2) / (Rm + pos(2));
    fvv(0, 1) = -2 * e_omega * sin(pos(0)) - 2 * vel(1) * tan(pos(0)) / (Rn + pos(2));
    fvv(0, 2) = vel(0) / (Rm + pos(2));
    fvv(1, 0) = 2 * e_omega * sin(pos(0)) + vel(1) * tan(pos(0)) / (Rn + pos(2));
    fvv(1, 1) = (vel(2) + vel(0) * tan(pos(0))) / (Rn + pos(2));
    fvv(1, 2) = 2 * e_omega * cos(pos(0)) + vel(1) / (Rn + pos(2));
    fvv(2, 0) = -2 * vel(0) / (Rm + pos(2));
    fvv(2, 1) = -2 * e_omega * cos(pos(0)) - 2 * vel(1) / (Rn + pos(2));

    // 填充姿态对位置的雅可比矩阵
    fphir(0, 0) = -e_omega * sin(pos(0)) / (Rm + pos(2));
    fphir(0, 2) = vel(1) / pow(Rn + pos(2), 2);
    fphir(1, 2) = -vel(0) / pow(Rm + pos(2), 2);
    fphir(2, 0) = -e_omega * cos(pos(0)) / (Rm + pos(2)) -
        vel(1) / (pow(Rn + pos(2), 2) * pow(cos(pos(0)), 2));
    fphir(2, 2) = -vel(1) * tan(pos(0)) / pow(Rn + pos(2), 2);

    // 填充姿态对速度的雅可比矩阵
    fphiv(0, 1) = 1.0 / (Rn + pos(2));
    fphiv(1, 0) = -1.0 / (Rm + pos(2));
    fphiv(2, 1) = -tan(pos(0)) / (Rn + pos(2));

    // 组装状态转移矩阵F 按误差状态的维度分块填充
    F.block(0, 0, 3, 3) = frr;
    F.block(3, 0, 3, 3) = fvr;
    F.block(3, 3, 3, 3) = fvv;
    F.block(6, 0, 3, 3) = fphir;
    F.block(6, 3, 3, 3) = fphiv;
    F.block(0, 3, 3, 3) = Eigen::Matrix3d::Identity();

    // 填充其他部分的状态转移矩阵
    F.block(3, 6, 3, 3) = Function::skew(Cbn * acce_ib);
    F.block(6, 6, 3, 3) = -Function::skew(win_n);
    F.block(6, 9, 3, 3) = -Cbn;
    F.block(3, 12, 3, 3) = Cbn;
    F.block(6, 15, 3, 3) = -Cbn * Eigen::DiagonalMatrix<double, 3>(omega_ib);
    F.block(3, 18, 3, 3) = Cbn * Eigen::DiagonalMatrix<double, 3>(acce_ib);

    // 填充误差状态的一阶马尔可夫过程部分
    Eigen::Matrix3d eye3 = Eigen::Matrix3d::Identity();
    F.block(9, 9, 3, 3) = -eye3 / corrtime;
    F.block(12, 12, 3, 3) = -eye3 / corrtime;
    F.block(15, 15, 3, 3) = -eye3 / corrtime;
    F.block(18, 18, 3, 3) = -eye3 / corrtime;

    // 计算状态转移矩阵PHI  把 “连续的误差变化率” 转化为 “离散的帧间误差转移” 物理含义是：上一时刻的误差状态如何转换为下一时刻的误差状态
    PHI = PHI + F * dt;

    // 构建噪声增益矩阵G 噪声增益矩阵G：描述“IMU过程噪声”如何映射到“误差状态” 物理含义：当前帧 IMU 递推过程中，新引入的不确定性
    G.block(3, 0, 3, 3) = Cbn;
    G.block(6, 3, 3, 3) = Cbn;
    G.block(9, 6, 3, 3) = eye3;
    G.block(12, 9, 3, 3) = eye3;
    G.block(15, 12, 3, 3) = eye3;
    G.block(18, 15, 3, 3) = eye3;

    // 计算过程噪声Q
    Eigen::MatrixXd Q = G * kf.Qc * G.transpose() * dt;

    // 传播协方差矩阵=状态转移矩阵*上个状态+过程噪声
    kf.P = PHI * kf.P * PHI.transpose() + Q;

    return kf;
}
