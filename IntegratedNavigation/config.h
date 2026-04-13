#ifndef CONFIG_H
#define CONFIG_H

#include <string>
#include <vector>
#include <cmath>

struct Config {
    // 文件路径配置
    std::string staicImuFilePath = "E:\\综合实习\\floatData\\static-17.ASC";
    std::string allanVarianceFilePath = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data\\static_imu_allan_variance.csv";
    std::string initialAlignmentFilePath = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data\\initial_alignment_EulerAngle.csv";
    std::string imuFilePath = "E:\\综合实习\\floatData\\dynamic-17.ASC";
    std::string gnssFilePath = "E:\\综合实习\\POSMind\\posmind_software(setup)\\工程文件\\gnss结果\\Export\\gnss-17.ASC";
    std::string refFilePath = "dataset/REF_NAV.nav";
    std::string outputFolder = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data";
    std::string calRes = "dataset/NavResult.nav";


    // 功能启用配置
    bool useGnssVel = true;
    bool useGnss = true;
    double pauseDuration = 0;
    int between2Pause = 300;
    bool useZaru = false;
    bool useZupt = false;
    int zeroUpdateTimes = 1;
    int sampleRate = 125;

    // 初始信息配置
    double startTime = 0.0;
    double endTime = INFINITY;

    // 位置、速度、姿态初始值 [纬度, 经度, 高度]
    std::vector<double> initPos = { 30.5366070787 , 114.3554488095 , 13.432 }; // [deg, deg, m]
    std::vector<double> initVel = { 0.00, 0.00, 0.00 }; // [m/s]
    std::vector<double> initAtt = { 0,0,0 }; // [deg]

    //0.033787, 0.108279, 33.000381

    // 传感器偏差和比例因子初始值
    std::vector<double> initGyrBias = { 1400, -6000, 1200 }; // [deg/h]
    std::vector<double> initAccBias = { 1200, 7900, -2200 }; // [mGal]
    std::vector<double> initGyrScale = { 0, 0, -0 }; // [ppm]
    std::vector<double> initAccScale = { 0, 0, 0 }; // [ppm]

    // 初始方差
    std::vector<double> initPosStd = { 0.011, 0.014, 0.033 }; // [m]
    std::vector<double> initVelStd = { 0.052, 0.068, 0.153 }; // [m/s]
    std::vector<double> initAttStd = { 0.1, 0.1, 0.5 }; // [deg]
    std::vector<double> initGyrBiasStd = { 50, 50, 50 }; // [deg/h]
    std::vector<double> initAccBiasStd = { 250, 250, 250 }; // [mGal]
    std::vector<double> initGyrScaleStd = { 1000, 1000, 1000 }; // [deg/h]
    std::vector<double> initAccScaleStd = { 1000, 1000, 1000 }; // [deg/h]

    // 过程噪声
    double gyrARW = 0.24; // [deg/s/sqrt(h)]
    double accVRW = 0.24; // [m/s/sqrt(h)]
    double gyrBiasStd = 50; // [deg/h]
    double accBiasStd = 250; // [mGal]
    double gyrScaleStd = 600; // [ppm]
    double accScaleStd = 1000; // [ppm]
    double corrTime = 1; // [h]

    // 安装参数
    std::vector<double> antLever = { 0.08, -0.1, -1.2 }; // [m]
    std::vector<double> installAngle = { 0.0, 0.36, 1.37 }; // [deg]

    // 构造函数进行单位转换
    Config() {
        // 常量定义
        const double D2R = 3.14159265358979323846 / 180.0;

        // 单位转换
        initPos[0] = initPos[0] * D2R;
        initPos[1] = initPos[1] * D2R;

        for (auto& att : initAtt) att = att * D2R;
        for (auto& attStd : initAttStd) attStd = attStd * D2R;

        for (auto& gyrBias : initGyrBias) gyrBias = gyrBias * D2R / 3600;
        for (auto& accBias : initAccBias) accBias = accBias * 1e-5;
        for (auto& gyrScale : initGyrScale) gyrScale = gyrScale * 1e-6;
        for (auto& accScale : initAccScale) accScale = accScale * 1e-6;

        for (auto& gyrBiasStd : initGyrBiasStd) gyrBiasStd = gyrBiasStd * D2R / 3600;
        for (auto& accBiasStd : initAccBiasStd) accBiasStd = accBiasStd * 1e-5;
        for (auto& gyrScaleStd : initGyrScaleStd) gyrScaleStd = gyrScaleStd * 1e-6;
        for (auto& accScaleStd : initAccScaleStd) accScaleStd = accScaleStd * 1e-6;

        gyrARW = gyrARW * D2R / 60;
        accVRW = accVRW / 60;
        gyrBiasStd = gyrBiasStd * D2R / 3600;
        accBiasStd = accBiasStd * 1e-5;
        gyrScaleStd = gyrScaleStd * 1e-6;
        accScaleStd = accScaleStd * 1e-6;
        corrTime = corrTime * 3600;

        for (auto& angle : installAngle) angle = angle * D2R;
    }
};

#endif // CONFIG_H    