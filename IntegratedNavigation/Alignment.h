#pragma once
#define _USE_MATH_DEFINES
#include <vector>
#include <Eigen/Dense>
#include "IMUData.h"
#include <cmath>

struct EulerAngles {
    double pitch;  // 俯仰角
    double roll;   // 横滚角
    double yaw;    // 航向角
    Eigen::Matrix3d AttitudeMat() const {
        // 计算三角函数值
        double cp = cos(pitch);  // 俯仰角的余弦
        double sp = sin(pitch);  // 俯仰角的正弦
        double cr = cos(roll);   // 横滚角的余弦
        double sr = sin(roll);   // 横滚角的正弦
        double cy = cos(yaw);    // 航向角的余弦
        double sy = sin(yaw);    // 航向角的正弦

        // 构建姿态矩阵（方向余弦矩阵）
        Eigen::Matrix3d mat;
        mat <<
            cy * cp, cy* sp* sr - sy * cr, cy* sp* cr + sy * sr,
            sy* cp, sy* sp* sr + cy * cr, sy* sp* cr - cy * sr,
            -sp, cp* sr, cp* cr;

        return mat;
    }
};

// 初始对准类
class Alignment {

public:
    EulerAngles processDynamicDataForAlignment(const std::string& inputFilePath,
        const std::string& outputFilePath,
        double threshold = 0.1,
        int windowSize = 500,
        int alignmentType = 1,
        bool needHeader = true,
        int precision = 3);

private:

    //获取静态数据
    std::vector<IMUData> getStaticData(const std::vector<IMUData>& dataset, double threshold = 0.1, size_t min_samples = 100);

    //dataste数据为转换后的角速度、线加速度数据
    EulerAngles alignment(const std::vector<IMUData>& dataset, int type);

    //将对准数据获取的姿态角输出到文件中
    bool exportInitialAlignmentEulerAngles(const EulerAngles& anglesData, const std::string& filePath = "", bool degrees = true, int precision = 6);
    bool exportInitialAlignmentEulerAngles(const std::vector<EulerAngles>& anglesData, const std::string& filePath = "", bool degrees = true, int precision = 6);


    // Type 1: 全局平均
    EulerAngles globalAverage(const std::vector<IMUData>& data);

    // Type 2: 分组平均 (每组200个样本)  此处后续可以更改为返回姿态角向量vector
    EulerAngles groupAverage(const std::vector<IMUData>& data);

    // Type 3: 逐点处理  此处后续可以更改为返回姿态角向量vector
    EulerAngles pointwiseProcess(const std::vector<IMUData>& data);

    // 计算姿态角逻辑  此处后续可以更改为返回姿态角向量vector
    EulerAngles calculateAngles(const Eigen::Vector3d& fb,const Eigen::Vector3d& w_ibb);

};