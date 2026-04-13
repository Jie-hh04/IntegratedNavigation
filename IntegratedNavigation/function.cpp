#include "function.h"


Function::Parameters::Parameters() :
    D2R(M_PI / 180.0),
    R2D(180.0 / M_PI),
    wie(15.0 * D2R / 3600.0),
    e_e2(0.00669437999013),
    e_a(6.3781370e6) {}

Eigen::Vector3d Function::DCM2Euler(const Matrix3d& dcm) {
    Vector3d euler; // [roll, pitch, heading]

    // 计算pitch角（注意：atan2的参数顺序为(y, x)）
    double divisor = std::sqrt(dcm(2, 1) * dcm(2, 1) + dcm(2, 2) * dcm(2, 2));
    euler(1) = std::atan2(-dcm(2, 0), divisor); // pitch

    // 处理奇异情况（gimbal lock）
    if (dcm(2, 0) <= -0.999) {
        // 奇异情况1: pitch接近-90度
        euler(0) = NAN; // roll无定义
        euler(2) = std::atan2(dcm(1, 2) - dcm(0, 1), dcm(0, 2) + dcm(1, 1)); // heading
    }
    else if (dcm(2, 0) >= 0.999) {
        // 奇异情况2: pitch接近90度
        euler(0) = NAN; // roll无定义
        euler(2) = M_PI + std::atan2(dcm(1, 2) + dcm(0, 1), dcm(0, 2) - dcm(1, 1)); // heading
    }
    else {
        // 正常情况
        euler(0) = std::atan2(dcm(2, 1), dcm(2, 2)); // roll
        euler(2) = std::atan2(dcm(1, 0), dcm(0, 0)); // heading
    }

    return euler;
}

Eigen::Matrix3d Function::Euler2DCM(const Vector3d& euler) {
    double phi = euler(0);    // roll (绕X轴)
    double theta = euler(1);  // pitch (绕Y轴)
    double psi = euler(2);    // heading (绕Z轴)

    double c_phi = std::cos(phi);
    double s_phi = std::sin(phi);
    double c_theta = std::cos(theta);
    double s_theta = std::sin(theta);
    double c_psi = std::cos(psi);
    double s_psi = std::sin(psi);

    Matrix3d dcm;

    // 按照3-2-1旋转顺序（Z-Y-X）构建DCM矩阵
    dcm(0, 0) = c_theta * c_psi;
    dcm(0, 1) = -c_phi * s_psi + s_phi * s_theta * c_psi;
    dcm(0, 2) = s_phi * s_psi + c_phi * s_theta * c_psi;

    dcm(1, 0) = c_theta * s_psi;
    dcm(1, 1) = c_phi * c_psi + s_phi * s_theta * s_psi;
    dcm(1, 2) = -s_phi * c_psi + c_phi * s_theta * s_psi;

    dcm(2, 0) = -s_theta;
    dcm(2, 1) = s_phi * c_theta;
    dcm(2, 2) = c_phi * c_theta;

    return dcm;
}


Eigen::Vector4d Function::Euler2Quaternion(const Eigen::Vector3d& euler) {
    Parameters params;
    double roll = euler(0) * params.D2R / 2.0;
    double pitch = euler(1) * params.D2R / 2.0;
    double yaw = euler(2) * params.D2R / 2.0;

    double cr = std::cos(roll);
    double sr = std::sin(roll);
    double cp = std::cos(pitch);
    double sp = std::sin(pitch);
    double cy = std::cos(yaw);
    double sy = std::sin(yaw);

    Eigen::Vector4d q;
    q(0) = cr * cp * cy + sr * sp * sy;  // qw
    q(1) = sr * cp * cy - cr * sp * sy;  // qx
    q(2) = cr * sp * cy + sr * cp * sy;  // qy
    q(3) = cr * cp * sy - sr * sp * cy;  // qz

    return q.normalized();
}


double Function::getGravity(double B, double H) {
    // WGS-84重力模型系数
    Eigen::VectorXd grav(6);
    grav << 9.7803267715, 0.0052790414, 0.0000232718,
        -0.000003087691089, 0.000000004397731, 0.000000000000721;

    double sinB = std::sin(B);
    double sinB2 = sinB * sinB;
    double sinB4 = sinB2 * sinB2;

    return grav(0) * (1 + grav(1) * sinB2 + grav(2) * sinB4) +
        (grav(3) + grav(4) * sinB2) * H + grav(5) * H * H;
}


double Function::getRm(double phi) {
    Parameters params;
    double sin_phi = std::sin(phi);
    return params.e_a * (1 - params.e_e2) / std::pow(1 - params.e_e2 * sin_phi * sin_phi, 1.5);
}
double Function::getRn(double phi) {
    Parameters params;
    double sin_phi = std::sin(phi);
    return params.e_a / std::sqrt(1 - params.e_e2 * sin_phi * sin_phi);
}



std::pair<IMUData, IMUData> Function::interpolate(const IMUData& lastimu, const IMUData& thisimu, double intertime) {
    IMUData firstimu;
    IMUData secondimu;

    if (intertime >= lastimu.timestamp && intertime <= thisimu.timestamp) {
        double lambda = (intertime - lastimu.timestamp) / (thisimu.timestamp - lastimu.timestamp);

        // 时间戳设置
        firstimu.timestamp = intertime;
        secondimu.timestamp = thisimu.timestamp;

        // 加速度插值
        firstimu.acc_z = thisimu.acc_z * lambda;
        firstimu.acc_y = thisimu.acc_y * lambda;
        firstimu.acc_x = thisimu.acc_x * lambda;

        secondimu.acc_z = thisimu.acc_z * (1 - lambda);
        secondimu.acc_y = thisimu.acc_y * (1 - lambda);
        secondimu.acc_x = thisimu.acc_x * (1 - lambda);

        // 陀螺仪插值
        firstimu.gyro_z = thisimu.gyro_z * lambda;
        firstimu.gyro_y = thisimu.gyro_y * lambda;
        firstimu.gyro_x = thisimu.gyro_x * lambda;

        secondimu.gyro_z = thisimu.gyro_z * (1 - lambda);
        secondimu.gyro_y = thisimu.gyro_y * (1 - lambda);
        secondimu.gyro_x = thisimu.gyro_x * (1 - lambda);
    }

    return { firstimu, secondimu };
}

Eigen::Matrix3d Function::Quaternion2DCM(const Eigen::Vector4d& q) {
    double q0 = q(0);
    double q1 = q(1);
    double q2 = q(2);
    double q3 = q(3);

    Eigen::Matrix3d C;
    C << q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2),
        2 * (q1 * q2 + q0 * q3), q0* q0 - q1 * q1 + q2 * q2 - q3 * q3, 2 * (q2 * q3 - q0 * q1),
        2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), q0* q0 - q1 * q1 - q2 * q2 + q3 * q3;

    return C;
}

Eigen::Vector4d Function::QuaternionMultiply(const Eigen::Vector4d& p, const Eigen::Vector4d& q) {
    Eigen::Matrix4d p_mat;
    p_mat << p(0), -p(1), -p(2), -p(3),
        p(1), p(0), -p(3), p(2),
        p(2), p(3), p(0), -p(1),
        p(3), -p(2), p(1), p(0);

    return p_mat * q;
}

Eigen::Vector4d Function::Rotvec2Quat(const Eigen::Vector3d& vec) {
    double angle = vec.norm();
    double index;

    if (angle < 0.000005) {
        index = 0.5;
    }
    else {
        index = std::sin(0.5 * angle) / angle;
    }

    Eigen::Vector4d quat;
    quat(0) = std::cos(0.5 * angle);
    quat(1) = index * vec(0);
    quat(2) = index * vec(1);
    quat(3) = index * vec(2);

    return quat;
}

Eigen::Matrix3d Function::skew(const Eigen::Vector3d& vector31) {
    Eigen::Matrix3d matrix33;
    matrix33 << 0, -vector31(2), vector31(1),
        vector31(2), 0, -vector31(0),
        -vector31(1), vector31(0), 0;

    return matrix33;
}