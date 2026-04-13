#include "LocationUpdate.h"
#include <cmath>

// 位置更新函数实现
Eigen::Vector3d LocationUpdater::locationUpdate(const Eigen::Vector3d& v_k_1n,
    const Eigen::Vector3d& v_kn,
    const Eigen::Vector3d& position_k_1) {
    // 变量初始化
    double phi_k_1 = position_k_1.x();
    double lambda_k_1 = position_k_1.y();
    double h_k_1 = position_k_1.z();
    double vN_k_1n = v_k_1n.x();
    double vE_k_1n = v_k_1n.y();
    double vD_k_1n = v_k_1n.z();
    double vN_kn = v_kn.x();
    double vE_kn = v_kn.y();
    double vD_kn = v_kn.z();

    // 时间步长
    double detat = (1.0 / 125.0);

    // 高程更新
    double h_k = h_k_1 - 0.5 * (vD_k_1n + vD_kn) * detat;

    // 纬度更新
    double h_bar = 0.5 * (h_k + h_k_1);
    Eigen::Vector2d R_k_1 = rmnGet(phi_k_1);
    double RM_k_1 = R_k_1.x();
    double phi_k = phi_k_1 + 0.5 * detat * (vN_kn + vN_k_1n) / (RM_k_1 + h_bar);

    // 经度更新
    h_bar = 0.5 * (h_k + h_k_1);
    double phi_bar = 0.5 * (phi_k + phi_k_1);
    Eigen::Vector2d R_k_1_2 = rmnGet(phi_bar);
    double R_N_k_1_2 = R_k_1_2.y();
    double lambda_k = lambda_k_1 + 0.5 * detat * (vE_kn + vE_k_1n) / ((R_N_k_1_2 + h_bar) * cos(phi_bar));

    return { phi_k, lambda_k, h_k };
}

//计算站心坐标
Eigen::Vector3d LocationUpdater::NE_compute(const Eigen::Vector3d& position_k)
{
    double phi = position_k.x();
    double lam = position_k.y();
    double h = position_k.z();

    double phi0 = 30.53639 * 3.1415926535 / 180;
    double lam0 = 114.35528 * 3.1415926535 / 180;

    Eigen::Vector2d R = rmnGet(phi);
    double N = (phi - phi0) * (R.x() + h);
    double E = (lam - lam0) * (R.y() + h) * cos(phi);


    return { N, E, h };
}


// 计算子午圈半径和卯酉圈半径
Eigen::Vector2d LocationUpdater::rmnGet(double phi) const {
    double a = 6378137.0;
    double e = 0.08181919104;
    double sinPhi = sin(phi);
    double RM = (a * (1 - e * e)) / pow(1 - e * e * sinPhi * sinPhi, 1.5);
    double RN = a / sqrt(1 - e * e * sinPhi * sinPhi);
    return { RM, RN };
}