#include <fstream>
#include <iostream>
#include <iomanip>
#include <Eigen/Dense>
#include "data_output.h"
#include "function.h"

// 将IMU解算结果输出到文件的函数
void outputIMUResultsToFile(const std::string& filename,
    const Eigen::Matrix3d& cbn_k,
    const Eigen::Vector3d& v_kn,
    const Eigen::Vector3d& position_k,
    const Eigen::Vector3d& NEH,
    double timeStamp,
    bool append) {
    try {
        // 打开文件 (追加模式或覆盖模式)
        std::ofstream file;
        if (append) {
            file.open(filename, std::ios::app);
        }
        else {
            file.open(filename, std::ios::out);
        }

        // 检查文件是否成功打开
        if (!file.is_open()) {
            std::cerr << "Error: Could not open file " << filename << std::endl;
            return;
        }

        // 设置输出格式
        file << std::fixed << std::setprecision(6);

        static bool isFirstCall = true;  // 静态变量，程序运行期间只初始化一次
        // 如果是新文件，写入标题行
        if (isFirstCall) {
            file << "Time(s),pitch,roll,yaw,Vx(m/s),Vy(m/s),Vz(m/s),Lon(deg),Lat(deg),Alt(m),North(m),East(m),Height(m)\n";
            isFirstCall = false;
        }

        // 姿态矩阵转换为姿态角
        double pitch = atan2(-cbn_k(2, 0), sqrt(pow(cbn_k(2, 1), 2) + pow(cbn_k(2, 2), 2)));
        double roll = atan2(cbn_k(2, 1), cbn_k(2, 2));
        double yaw = atan2(cbn_k(1, 0), cbn_k(0, 0));

        // 写入数据
        file << timeStamp << ","
            << pitch << "," << roll << "," << yaw << ","
            << v_kn[0] << "," << v_kn[1] << "," << v_kn[2] << ","
            << position_k[0] * 180 / M_PI << "," << position_k[1] * 180 / M_PI << "," << position_k[2] << ","
            << NEH[0] << "," << NEH[1] << "," << NEH[2] << "\n";

        // 关闭文件
        file.close();

    }
    catch (const std::exception& e) {
        std::cerr << "Error writing to file: " << e.what() << std::endl;
    }
}


ResultPaths createResultFiles(const Config& cfg) {
    ResultPaths paths;
    paths.navPath = cfg.outputFolder + "/NavResult";
    if (cfg.useGnssVel) paths.navPath += "_GNSSVEL";
    paths.navPath += ".nav";

    paths.imuErrPath = cfg.outputFolder + "/ImuError.nav";
    paths.stdPath = cfg.outputFolder + "/NavSTD.nav";

    // 预先创建空文件（可选）
    std::ofstream(paths.navPath).close();
    std::ofstream(paths.imuErrPath).close();
    std::ofstream(paths.stdPath).close();

    return paths;
}
void saveNavigationData(const NavState& navstate,
    const KalmanFilter& kf,
    std::ofstream& navfp,
    std::ofstream& imuerrfp,
    std::ofstream& stdfp) {
    Function::Parameters param;

    // 基本检查
    if (!navfp.is_open() || !imuerrfp.is_open() || !stdfp.is_open()) {
        throw std::runtime_error("One or more output file streams are not open.");
    }

    if (kf.P.rows() < 21 || kf.P.cols() < 21) {
        throw std::runtime_error("Kalman filter covariance matrix P must be at least 21x21.");
    }

    // 设置统一输出格式
    auto setupStream = [](std::ofstream& stream) {
        stream.setf(std::ios::fixed);
        };
    setupStream(navfp);
    setupStream(imuerrfp);
    setupStream(stdfp);

    // 仅在文件为空时写入表头
    auto writeHeaderIfNeeded = [](std::ofstream& stream, const std::string& header) {
        std::streampos pos = stream.tellp();
        if (pos == std::streampos(0)) {
            stream << header << "\n";
        }
        };

    writeHeaderIfNeeded(
        navfp,
        "time_s,lat_deg,lon_deg,height_m,"
        "vel_n_mps,vel_e_mps,vel_d_mps,"
        "roll_deg,pitch_deg,yaw_deg"
    );

    writeHeaderIfNeeded(
        imuerrfp,
        "time_s,"
        "gyr_bias_x_degph,gyr_bias_y_degph,gyr_bias_z_degph,"
        "acc_bias_x_mGal,acc_bias_y_mGal,acc_bias_z_mGal,"
        "gyr_scale_x_ppm,gyr_scale_y_ppm,gyr_scale_z_ppm,"
        "acc_scale_x_ppm,acc_scale_y_ppm,acc_scale_z_ppm"
    );

    writeHeaderIfNeeded(
        stdfp,
        "time_s,"
        "pos_std_x_m,pos_std_y_m,pos_std_z_m,"
        "vel_std_x_mps,vel_std_y_mps,vel_std_z_mps,"
        "att_std_x_deg,att_std_y_deg,att_std_z_deg,"
        "gyr_bias_std_x_degph,gyr_bias_std_y_degph,gyr_bias_std_z_degph,"
        "acc_bias_std_x_mGal,acc_bias_std_y_mGal,acc_bias_std_z_mGal,"
        "gyr_scale_std_x_ppm,gyr_scale_std_y_ppm,gyr_scale_std_z_ppm,"
        "acc_scale_std_x_ppm,acc_scale_std_y_ppm,acc_scale_std_z_ppm"
    );

    // -----------------------------
    // 1) 导航结果
    // -----------------------------
    const double time_s = navstate.time;
    const double lat_deg = navstate.pos(0) * param.R2D;
    const double lon_deg = navstate.pos(1) * param.R2D;
    const double h_m = navstate.pos(2);

    const double vel_n = navstate.vel(0);
    const double vel_e = navstate.vel(1);
    const double vel_d = navstate.vel(2);

    const double roll_deg = navstate.att(0) * param.R2D;
    const double pitch_deg = navstate.att(1) * param.R2D;
    const double yaw_deg = navstate.att(2) * param.R2D;

    navfp << std::setprecision(6) << time_s << ","
        << std::setprecision(10) << lat_deg << ","
        << std::setprecision(10) << lon_deg << ","
        << std::setprecision(4) << h_m << ","
        << std::setprecision(6) << vel_n << ","
        << std::setprecision(6) << vel_e << ","
        << std::setprecision(6) << vel_d << ","
        << std::setprecision(6) << roll_deg << ","
        << std::setprecision(6) << pitch_deg << ","
        << std::setprecision(6) << yaw_deg
        << "\n";

    // -----------------------------
    // 2) IMU误差
    // navstate内部一般是:
    // gyrbias  : rad/s
    // accbias  : m/s^2
    // gyrscale : 纯比例量
    // accscale : 纯比例量
    // 输出时转成:
    // deg/h, mGal, ppm
    // -----------------------------
    const double gyr_bias_x_degph = navstate.gyrbias(0) * param.R2D * 3600.0;
    const double gyr_bias_y_degph = navstate.gyrbias(1) * param.R2D * 3600.0;
    const double gyr_bias_z_degph = navstate.gyrbias(2) * param.R2D * 3600.0;

    const double acc_bias_x_mGal = navstate.accbias(0) * 1e5;
    const double acc_bias_y_mGal = navstate.accbias(1) * 1e5;
    const double acc_bias_z_mGal = navstate.accbias(2) * 1e5;

    const double gyr_scale_x_ppm = navstate.gyrscale(0) * 1e6;
    const double gyr_scale_y_ppm = navstate.gyrscale(1) * 1e6;
    const double gyr_scale_z_ppm = navstate.gyrscale(2) * 1e6;

    const double acc_scale_x_ppm = navstate.accscale(0) * 1e6;
    const double acc_scale_y_ppm = navstate.accscale(1) * 1e6;
    const double acc_scale_z_ppm = navstate.accscale(2) * 1e6;

    imuerrfp << std::setprecision(6) << time_s << ","
        << std::setprecision(6) << gyr_bias_x_degph << ","
        << std::setprecision(6) << gyr_bias_y_degph << ","
        << std::setprecision(6) << gyr_bias_z_degph << ","
        << std::setprecision(6) << acc_bias_x_mGal << ","
        << std::setprecision(6) << acc_bias_y_mGal << ","
        << std::setprecision(6) << acc_bias_z_mGal << ","
        << std::setprecision(6) << gyr_scale_x_ppm << ","
        << std::setprecision(6) << gyr_scale_y_ppm << ","
        << std::setprecision(6) << gyr_scale_z_ppm << ","
        << std::setprecision(6) << acc_scale_x_ppm << ","
        << std::setprecision(6) << acc_scale_y_ppm << ","
        << std::setprecision(6) << acc_scale_z_ppm
        << "\n";

    // -----------------------------
    // 3) 状态标准差 sqrt(diag(P))
    // 状态顺序默认:
    // [0:2]   pos error
    // [3:5]   vel error
    // [6:8]   att error
    // [9:11]  gyr bias error
    // [12:14] acc bias error
    // [15:17] gyr scale error
    // [18:20] acc scale error
    // -----------------------------
    double std_dev[21];
    for (int i = 0; i < 21; ++i) {
        double pii = kf.P(i, i);
        if (pii < 0.0) {
            // 避免数值误差导致 sqrt(负数)
            pii = 0.0;
        }
        std_dev[i] = std::sqrt(pii);
    }

    // 单位转换
    // pos: m
    // vel: m/s
    // att: rad -> deg
    std_dev[6] *= param.R2D;
    std_dev[7] *= param.R2D;
    std_dev[8] *= param.R2D;

    // gyr bias: rad/s -> deg/h
    std_dev[9] *= param.R2D * 3600.0;
    std_dev[10] *= param.R2D * 3600.0;
    std_dev[11] *= param.R2D * 3600.0;

    // acc bias: m/s^2 -> mGal
    std_dev[12] *= 1e5;
    std_dev[13] *= 1e5;
    std_dev[14] *= 1e5;

    // scale: -> ppm
    std_dev[15] *= 1e6;
    std_dev[16] *= 1e6;
    std_dev[17] *= 1e6;
    std_dev[18] *= 1e6;
    std_dev[19] *= 1e6;
    std_dev[20] *= 1e6;

    stdfp << std::setprecision(6) << time_s;
    for (int i = 0; i < 21; ++i) {
        stdfp << "," << std::setprecision(6) << std_dev[i];
    }
    stdfp << "\n";
}