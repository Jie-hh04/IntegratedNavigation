#include "INSUpdate.h"
#include <cmath>

NavState InsUpdate::InsMech(const NavState& laststate, const IMUData& lastimu, const IMUData& thisimu) {
    // 获取系统参数
    Function::Parameters param;

    // 时间间隔
    double interval = thisimu.timestamp - lastimu.timestamp;

    // 提取IMU数据（注意MATLAB中陀螺仪为前3个元素，加速度为后3个元素）
    Eigen::Vector3d deltatheta_k_1(lastimu.gyro_x, lastimu.gyro_y, lastimu.gyro_z);
    Eigen::Vector3d Delta_thetak(thisimu.gyro_x, thisimu.gyro_y, thisimu.gyro_z);
    Eigen::Vector3d deltav_k_1(lastimu.acc_x, lastimu.acc_y, lastimu.acc_z);
    Eigen::Vector3d Delta_vk(thisimu.acc_x, thisimu.acc_y, thisimu.acc_z);

    // 提取导航状态
    double e_omega = param.wie;
    Eigen::Vector3d r_half = laststate.pos;
    Eigen::Vector3d v_half = laststate.vel;
    double Rm_half = laststate.Rm;
    double Rn_half = laststate.Rn;
    Eigen::Quaterniond q_b_n_k_1 = laststate.qbn;
    Eigen::Vector3d rk_1 = laststate.pos;
    Eigen::Vector3d vk_1 = laststate.vel;
    double gravity = laststate.gravity;

    // 姿态更新（修改叉积系数为1/12，与MATLAB一致）
    Eigen::Vector3d phi_k = Delta_thetak + deltatheta_k_1.cross(Delta_thetak) / 12.0;
    double phi_k_norm = phi_k.norm();
    Eigen::Vector4d qbb;
    if (phi_k_norm < 1e-10) {
        qbb << 1.0, 0.5 * phi_k;
    } else {
        qbb << cos(0.5 * phi_k_norm), (sin(0.5 * phi_k_norm) / (0.5 * phi_k_norm)) * 0.5 * phi_k;
    }

    // 地球旋转和导航坐标系旋转角速度
    Eigen::Vector3d omega_ie_n_half(e_omega * cos(r_half(0)), 0, -e_omega * sin(r_half(0)));
    Eigen::Vector3d omega_en_n_half(
        v_half(1) / (Rn_half + r_half(2)),
        -v_half(0) / (Rm_half + r_half(2)),
        -v_half(1) * tan(r_half(0)) / (Rn_half + r_half(2))
    );
    Eigen::Vector3d zeta_k = (omega_ie_n_half + omega_en_n_half) * interval;

    // 导航坐标系旋转四元数
    double zeta_k_norm = zeta_k.norm();
    Eigen::Vector4d qnn;
    if (zeta_k_norm < 1e-10) {
        qnn << 1.0, -0.5 * zeta_k;
    } else {
        qnn << cos(0.5 * zeta_k_norm), -(sin(0.5 * zeta_k_norm) / (0.5 * zeta_k_norm)) * 0.5 * zeta_k;
    }

    // 转换为Eigen四元数格式
    Eigen::Quaterniond qbb_eigen(qbb(0), qbb(1), qbb(2), qbb(3));
    Eigen::Quaterniond qnn_eigen(qnn(0), qnn(1), qnn(2), qnn(3));

    // 更新姿态四元数
    Eigen::Quaterniond q_b_n_k = (qnn_eigen * q_b_n_k_1) * qbb_eigen;
    q_b_n_k.normalize();

    // 速度更新（与MATLAB逻辑一致）
    Eigen::Vector3d gl_n_half(0, 0, gravity);
    Eigen::Vector3d deltav_fk_bk_1 = Delta_vk + 0.5 * Delta_thetak.cross(Delta_vk) +
        (deltatheta_k_1.cross(Delta_vk) + deltav_k_1.cross(Delta_thetak)) / 12.0;

    Eigen::Vector3d ksaik_1_k = (omega_en_n_half + omega_ie_n_half) * interval;
    Eigen::Matrix3d Cb_n_tk_1 = Function::Quaternion2DCM(
        Eigen::Vector4d(q_b_n_k_1.w(), q_b_n_k_1.x(), q_b_n_k_1.y(), q_b_n_k_1.z()));

    Eigen::Matrix3d skew_ksaik_1_k = Function::skew(ksaik_1_k);
    Eigen::Vector3d deltav_fk_n = (Eigen::Matrix3d::Identity() - 0.5 * skew_ksaik_1_k) *
        Cb_n_tk_1 * deltav_fk_bk_1;

    Eigen::Vector3d deltavg_cor_k = (gl_n_half - (2 * omega_ie_n_half + omega_en_n_half).cross(v_half)) * interval;
    Eigen::Vector3d vk = vk_1 + deltav_fk_n + deltavg_cor_k;

    // 位置更新
    Eigen::Vector3d rk = rk_1;
    rk(2) = rk_1(2) - 0.5 * (vk(2) + vk_1(2)) * interval; // 更新高度（索引2对应MATLAB的索引3，假设C++使用[N,E,U]顺序）

    double mean_h = (rk(2) + rk_1(2)) / 2.0;
    rk(0) = rk_1(0) + 0.5 * (vk_1(0) + vk(0)) / (Function::getRm(rk_1(0)) + mean_h) * interval; // 更新纬度

    double mean_phi = (rk(0) + rk_1(0)) / 2.0;
    rk(1) = rk_1(1) + 0.5 * (vk(1) + vk_1(1)) / ((Function::getRn(mean_phi) + mean_h) * cos(mean_phi)) * interval; // 更新经度

    // 构建新的导航状态
    NavState navstate;
    navstate.time = thisimu.timestamp;
    navstate.pos = rk;
    navstate.vel = vk;
    navstate.qbn = q_b_n_k;

    // 更新方向余弦矩阵和欧拉角
    Eigen::Vector4d qbn_vec(q_b_n_k.w(), q_b_n_k.x(), q_b_n_k.y(), q_b_n_k.z());
    navstate.Cbn = Function::Quaternion2DCM(qbn_vec);
    navstate.att = Function::DCM2Euler(navstate.Cbn);

    // 复制IMU误差参数
    navstate.gyrbias = laststate.gyrbias;
    navstate.accbias = laststate.accbias;
    navstate.gyrscale = laststate.gyrscale;
    navstate.accscale = laststate.accscale;

    // 更新地球曲率半径和重力
    navstate.Rm = Function::getRm(navstate.pos(0));
    navstate.Rn = Function::getRn(navstate.pos(0));
    navstate.gravity = Function::getGravity(navstate.pos(0), navstate.pos(2));

    return navstate;
}