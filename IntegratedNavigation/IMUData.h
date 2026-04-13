// IMUData.h
#pragma once
#include <string>
#include <vector>
#include <cmath>
#include "config.h"


//定义 IMU 数据的存储结构和数据集管理方式，实现数据的加载、滤波和访问；
//提供 IMU 数据的文件解析、格式转换能力，适配不同的原始数据格式；
//实现 IMU 精度标定的核心算法（Allan 方差），输出标定结果并支持导出，为 IMU 误差补偿和应用提供基础。

struct IMUData {
    double timestamp;
    double acc_z;
    double acc_y;
    double acc_x;
    double gyro_z;
    double gyro_y;
    double gyro_x;

    //平面速度，不包含高程方向的速度
    double GetSpeed() const {
        return std::sqrt(gyro_x * gyro_x + gyro_y * gyro_y);
    }

    double GetTimeStamp() const {
        return timestamp;
    }
};

//数据集类
class IMUDataset {

private:
    std::vector<IMUData> imuDataset;
    double starttime;
    double endtime;

public:
    //导入数据
    //导入数据格式为角度增量和速度增量
    //后续可以添加角速度提供给对准函数（需要重构对准函数）
    bool loadImuData(const Config& cfg);

    bool filterData(const Config& cfg);

    // 获取数据的方法
    const std::vector<IMUData>& getData() const { return imuDataset; }
    double getStartTime() const { return starttime; }
    double getEndTime() const { return endtime; }
};


struct AllanResult {
    std::vector<double> tau;      // 时间间隔（秒）
    std::vector<double> acc_x_var, acc_y_var, acc_z_var;
    std::vector<double> gyro_x_var, gyro_y_var, gyro_z_var;
};

class IMUDataParser {

public:
    //文件解析
    std::vector<IMUData> ReadFile(const std::string& file_path);

    //数据类型转换
    //原始数据转换为角速度和线加速度
    std::vector<IMUData> OriginalToType1(const std::vector<IMUData> originalData_);
    //原始数据转换为角度变化量和速度
    std::vector<IMUData> OriginalToType2(const std::vector<IMUData> originalData_);

    //计算Allan方差
    void processStaticDataForAllanVariance(const Config& cfg);

private:
    //单行解析
    bool ParseLine(const std::string& raw_line, IMUData& result);

    //Allan方差计算
    AllanResult computeAllanVariance(double sample_rate, std::vector<IMUData> imuBuffer_);

    //输出Allan方差计算结果
    bool exportAllanVarianceToCSV(const AllanResult& result, const std::string& filename);

    //积分函数
    template<typename F>
    std::vector<double> integrateData(const std::vector<IMUData>& data, double dt, F selector);

    // 计算单个轴的Allan方差（重叠式算法）
    double computeAxisVariance(const std::vector<double>& theta, int m);

    // 生成分块长度序列
    std::vector<int> computeClusterSizes(size_t N);
};

