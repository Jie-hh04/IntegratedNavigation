#include "SpeedUpdate.h"
#include <cmath>

using namespace Eigen;
using namespace std;

Vector3d SpeedUpdater::Speedupdate(
const Matrix3d& cbn_k_1,
const Vector3d& v_k_2n,
const Vector3d& v_k_1n,
const Vector3d& position_k_2,
const Vector3d& position_k_1,
const IMUData& data_k_1,
const IMUData& data_k,
bool correct
) {
    // 提取位置参数
    double phi_k_1 = position_k_1.x();   // 纬度
    double h_k_1n = position_k_1.z();    // 高程
    double phi_k_2 = position_k_2.x();
    double h_k_2n = position_k_2.z();

    // 提取速度增量和角增量
    Vector3d dv_k_1(data_k_1.acc_x, data_k_1.acc_y, data_k_1.acc_z);
    Vector3d dv_k(data_k.acc_x, data_k.acc_y, data_k.acc_z);
    Vector3d dTheta_k_1(data_k_1.gyro_x, data_k_1.gyro_y, data_k_1.gyro_z);
    Vector3d dTheta_k(data_k.gyro_x, data_k.gyro_y, data_k.gyro_z);

    // 外推步骤
    Vector3d v_k_1_2n = 1.5 * v_k_1n - 0.5 * v_k_2n;
    double phi_k_1_2 = 1.5 * phi_k_1 - 0.5 * phi_k_2;
    double h_k_1_2n = 1.5 * h_k_1n - 0.5 * h_k_2n;

    // 计算地球自转角速度
    Vector3d wien = wienGet(phi_k_1_2);

    // 计算子午圈/卯酉圈半径
    Vector2d R = rmnGet(phi_k_1_2);
    double RM = R.x(), RN = R.y();

    // 计算载体相对地球角速度
    Vector3d wenn = wennGet(v_k_1_2n, RM, RN, h_k_1_2n, phi_k_1_2);

    // 计算重力向量
    double gpn = gpnGet(phi_k_1_2, h_k_1_2n);
    Vector3d gpn_vec(0, 0, gpn);

    double detat = (1.0/125.0); // 采样间隔（假设固定为5ms）

    // 重力和哥氏积分项
    Vector3d delta_v_gcorkn = (gpn_vec - (2 * wien + wenn).cross(v_k_1_2n)) * detat;

    // 比力积分项计算
    Vector3d delta_v_fkbk_1 = dv_k + 0.5 * dTheta_k.cross(dv_k) +
        (1.0 / 12.0) * (dTheta_k_1.cross(dv_k) + dv_k_1.cross(dTheta_k));

    // 姿态变化率积分
    Vector3d Zeta_nk_1nk = (wien + wenn) * detat;
    Matrix3d skew_Zeta = skewMatrix(Zeta_nk_1nk);
    Matrix3d I = Matrix3d::Identity();

    // 坐标转换
    Vector3d delta_v_fkn = (I - 0.5 * skew_Zeta) * cbn_k_1 * delta_v_fkbk_1;

    // 速度更新
    Vector3d v_kn = v_k_1n + delta_v_fkn + delta_v_gcorkn;
    return v_kn;
}

Vector2d SpeedUpdater::rmnGet(double phi) const {
    const double a = 6378137.0;       // 地球长半轴
    const double e = 0.08181919104;   // 第一偏心率
    double sin_phi = sin(phi);
    double sin2_phi = sin_phi * sin_phi;
    double denom = sqrt(1 - e * e * sin2_phi);
    double RM = (a * (1 - e * e)) / pow(denom, 3);  // 子午圈半径
    double RN = a / denom;                        // 卯酉圈半径
    return Vector2d(RM, RN);
}

Vector3d SpeedUpdater::wienGet(double phi) const {
    const double we = 7.292115e-5;  // rad/s

    return Vector3d(we * cos(phi), 0, -we * sin(phi));
}

Vector3d SpeedUpdater::wennGet(const Vector3d& v, double RM, double RN, double h, double phi) const {
    double vN = v.x();  // 北向速度
    double vE = v.y();  // 东向速度

    return Vector3d(
        vE / (RN + h),                // 东向分量
        -vN / (RM + h),               // 北向分量
        -vE * tan(phi) / (RN + h)     // 天向分量
    );
}

Matrix3d SpeedUpdater::skewMatrix(const Vector3d& v) const {
    Matrix3d m;
    m << 0, -v.z(), v.y(),
        v.z(), 0, -v.x(),
        -v.y(), v.x(), 0;
    return m;
}

double SpeedUpdater::gpnGet(double phi, double h) const {
    double sin_phi = sin(phi);
    double sin2_phi = sin_phi * sin_phi;
    double sin4_phi = sin2_phi * sin2_phi;

    double g0 = 9.7803267715 * (1 + 0.0052790414 * sin2_phi + 0.0000232718 * sin4_phi);
    double gphih = g0 - (3.087691089e-6 - 4.397731e-9 * sin2_phi) * h + 0.721e-12 * h * h;
    return gphih;
}