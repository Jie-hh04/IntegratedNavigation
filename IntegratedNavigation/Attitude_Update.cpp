#include "Attitude_Update.h"
#include <cmath>

Eigen::Matrix3d AttitudeUpdater::postureUpdate(
    const Eigen::Matrix3d& cbn_k_1,
    const Eigen::Vector3d& v_k_1n,
    const Eigen::Vector3d& position_k_1,
    const IMUData& data_k_1,
    const IMUData& data_k) {

    // 变量初始化
    double phi_k_1 = position_k_1.x();
    double h_k_1 = position_k_1.z();
    Eigen::Vector3d dTheta_k_1(data_k_1.gyro_x, data_k_1.gyro_y, data_k_1.gyro_z);
    Eigen::Vector3d dTheta_k(data_k.gyro_x, data_k.gyro_y, data_k.gyro_z);

    // 姿态更新
    Eigen::Vector3d Phik = equRVbGet(dTheta_k, dTheta_k_1);
    Eigen::Vector3d Zetak = equRVnGet(phi_k_1, h_k_1, v_k_1n);
    Eigen::Matrix3d cbb = equRVtoC(Phik, 'b');
    Eigen::Matrix3d cnn = equRVtoC(Zetak, 'n');

    return cnn * cbn_k_1 * cbb;
}

Eigen::Vector3d AttitudeUpdater::equRVbGet(const Eigen::Vector3d& dTheta_k, const Eigen::Vector3d& dTheta_k_1) {
    // 双子样假设计算b系姿态变化对应的等效旋转矢量
    return dTheta_k + (1.0 / 12.0) * dTheta_k_1.cross(dTheta_k);
}

Eigen::Vector3d AttitudeUpdater::equRVnGet(double phi_k_1, double h_k_1, const Eigen::Vector3d& v_k_1n) {
    // 计算n系姿态变化对应的等效旋转矢量
    Eigen::Vector3d wien = wienGet(phi_k_1);
    Eigen::Vector2d R = rmnGet(phi_k_1);
    Eigen::Vector3d wenn = wennGet(v_k_1n, R, h_k_1, phi_k_1);
    return (wien + wenn) * detat;
}

Eigen::Matrix3d AttitudeUpdater::skewMatrix(const Eigen::Vector3d& v) {
    // 得到向量对应的反对称矩阵
    Eigen::Matrix3d A;
    A << 0, -v.z(), v.y(),
        v.z(), 0, -v.x(),
        -v.y(), v.x(), 0;
    return A;
}

Eigen::Matrix3d AttitudeUpdater::equRVtoC(const Eigen::Vector3d& EquPV, char type) {
    // 由等效旋转矢量得到姿态变换矩阵
    double module = EquPV.norm();
    Eigen::Matrix3d skewM = skewMatrix(EquPV);
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    int m = (type == 'b') ? 1 : -1;

    if (module < 1e-10) {
        // 小角度近似，避免除以零
        return I + m * skewM;
    }
    else {
        return I + m * (sin(module) * skewM) / module + ((1 - cos(module)) * skewM * skewM) / (module * module);
    }
}

Eigen::Vector2d AttitudeUpdater::rmnGet(double phi) {
    // 获得某个纬度处的子午圈半径：RM、卯酉圈半径：RN
    double RM = (a * (1 - e * e)) / pow(1 - e * e * pow(sin(phi), 2), 1.5);
    double RN = a / sqrt(1 - e * e * pow(sin(phi), 2));
    return Eigen::Vector2d(RM, RN);
}

Eigen::Vector3d AttitudeUpdater::wienGet(double phi) {
    // 获得地球自转角速度在n系下的投影
    return Eigen::Vector3d(we * cos(phi), 0, -we * sin(phi));
}

Eigen::Vector3d AttitudeUpdater::wennGet(const Eigen::Vector3d& v, const Eigen::Vector2d& R, double h, double phi) {
    // 获得载体相对地球角速度在n系下的投影
    double RM = R.x();
    double RN = R.y();
    double vN = v.x();
    double vE = v.y();

    return Eigen::Vector3d(vE / (RN + h), -vN / (RM + h), -vE * tan(phi) / (RN + h));
}