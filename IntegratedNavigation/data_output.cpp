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
void saveNavigationData(const NavState& navstate, const KalmanFilter& kf,
    std::ofstream& navfp, std::ofstream& imuerrfp, std::ofstream& stdfp) {

    Function::Parameters param;

    // 设置输出精度
    auto setupStream = [](std::ofstream& stream) {
        stream << std::fixed;
        };
    setupStream(navfp);
    setupStream(imuerrfp);
    setupStream(stdfp);

    // 写入导航结果
    Eigen::Matrix<double, 11, 1> nav = Eigen::Matrix<double, 11, 1>::Zero();
    nav(1) = navstate.time;
    nav.segment(2, 3) << navstate.pos(0) * param.R2D,
        navstate.pos(1)* param.R2D,
        navstate.pos(2);
    nav.segment(5, 3) = navstate.vel;
    nav.segment(8, 3) = navstate.att * param.R2D;

    navfp << std::setw(2) << 1 << " "
        << std::setw(12) << std::setprecision(6) << nav(1) << " "
        << std::setw(12) << std::setprecision(8) << nav(2) << " "
        << std::setw(12) << nav(3) << " "
        << std::setw(8) << std::setprecision(4) << nav(4) << " "
        << std::setw(8) << nav(5) << " "
        << std::setw(8) << nav(6) << " "
        << std::setw(8) << nav(7) << " "
        << std::setw(8) << nav(8) << " "
        << std::setw(8) << nav(9) << " "
        << std::setw(8) << nav(10) << "\n";

    // 写入IMU误差
    Eigen::Matrix<double, 13, 1> imuerror = Eigen::Matrix<double, 13, 1>::Zero();
    imuerror(0) = navstate.time;
    imuerror.segment(1, 3) = navstate.gyrbias * param.R2D * 3600;
    imuerror.segment(4, 3) = navstate.accbias * 1e5;
    imuerror.segment(7, 3) = navstate.gyrscale * 1e6;
    imuerror.segment(10, 3) = navstate.accscale * 1e6;

    for (int i = 0; i < 13; ++i) {
        imuerrfp << (i == 0 ? std::setprecision(6) : std::setprecision(4))
            << std::setw(i == 0 ? 12 : 8) << imuerror(i);
    }
    imuerrfp << "\n";

    // 写入状态标准差
    Eigen::Matrix<double, 1, 22> std_dev;
    std_dev(0) = navstate.time;
    for (int idx = 0; idx < 21; ++idx) {
        std_dev(idx + 1) = sqrt(kf.P(idx, idx));
    }
    std_dev.segment(7, 3) *= param.R2D;
    std_dev.segment(10, 3) *= param.R2D * 3600;
    std_dev.segment(13, 3) *= 1e5;
    std_dev.segment(16, 6) *= 1e6;

    for (int i = 0; i < 22; ++i) {
        stdfp << (i == 0 ? std::setprecision(6) : std::setprecision(6))
            << std::setw(i == 0 ? 12 : 8) << std_dev(i);
    }
    stdfp << "\n";
}