#ifndef CONFIG_H
#define CONFIG_H

#include <string>
#include <vector>
#include <cmath>

struct Config {
    // 文件路径配置
    //std::string staicImuFilePath = "E:\\综合实习\\floatData\\static-17.ASC";
    //std::string initialAlignmentFilePath = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data\\initial_alignment_EulerAngle.csv";
    std::string imuFilePath = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\IntegratedNavigation\\imudataTrans\\ROVE_20250321_02_K40_01_trans.csv";
    std::string gnssFilePath = "C:\\Users\\DELL\\Desktop\\gnssDataTrans\\data\\after\\k40.ASC";
    std::string refFilePath = "dataset/REF_NAV.nav";
    std::string outputFolder = "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data";
    std::string calRes = "dataset/NavResult.nav";


    // 功能启用配置
    bool useGnssVel = true;
    bool useGnss = true;
    double pauseDuration = 0;
    int between2Pause = 300;
    double pauseTriggerWindow = 10;
    bool useZaru = false;
    bool useZupt = false;
    int zeroUpdateTimes = 1;
    int sampleRate = 200;

    // 初始信息配置
    double startTime = 0.0;
    double endTime = INFINITY;
    double eps = 1e-6;

    // 位置、速度、姿态初始值 [纬度, 经度, 高度]
    std::vector<double> initPos = { 30.4048644334, 114.1570347503 , 11.678 }; // [deg, deg, m]
    std::vector<double> initVel = { 0.00, 0.00, 0.00 }; // [m/s]
    std::vector<double> initAtt = { 0,0,0 }; // [deg]

    //0.033787, 0.108279, 33.000381

    // 传感器偏差和比例因子初始值
    std::vector<double> initGyrBias = { 0,0,0 }; // [deg/h]
    std::vector<double> initAccBias = { 0,0,0 }; // [mGal]
    std::vector<double> initGyrScale = { 0, 0, 0 }; // [ppm]
    std::vector<double> initAccScale = { 0, 0, 0 }; // [ppm]

    // 初始方差（标准差）
    std::vector<double> initPosStd = { 5.0, 5.0, 10.0 };        // [m]
    std::vector<double> initVelStd = { 0.5, 0.5, 1.0 };         // [m/s]
    std::vector<double> initAttStd = { 5.0, 5.0, 10.0 };        // [deg]

    std::vector<double> initGyrBiasStd = { 300, 300, 300 };     // [deg/h]
    std::vector<double> initAccBiasStd = { 5000, 5000, 5000 };  // [mGal]
    std::vector<double> initGyrScaleStd = { 3000, 3000, 3000 }; // [ppm]
    std::vector<double> initAccScaleStd = { 3000, 3000, 3000 }; // [ppm]

    // 过程噪声
    double gyrARW = 1.0;        // [deg/sqrt(h)]
    double accVRW = 0.2;        // [m/s/sqrt(h)]
    double gyrBiasStd = 300;    // [deg/h]
    double accBiasStd = 5000;   // [mGal]
    double gyrScaleStd = 1000;  // [ppm]
    double accScaleStd = 1000;  // [ppm]
    double corrTime = 1.0;      // [h]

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
