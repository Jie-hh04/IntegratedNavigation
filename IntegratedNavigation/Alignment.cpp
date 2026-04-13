#include "Alignment.h"
#include <iostream>
#include <fstream>
#include <iomanip>

// 地球参数配置
constexpr double g = 9.7936174;//当地重力加速度
constexpr double we = 7.292115e-5;//地球自转角速度
const Eigen::Vector3d gn(0, 0, g);
const double fai = 30.53639 * M_PI / 180;//小车纬度
const double lam= 114.35528 * M_PI / 180;//小车经度
const double h = 37.9961;//小车高程


const double w_ien_1 = we * cos(fai);
const double w_ien_3 = -we * sin(fai);
const Eigen::Vector3d w_ien(w_ien_1, 0, w_ien_3);


// 筛选静态IMU数据的函数
// threshold：静态阈值
// min_samples最小连续静态样本数
std::vector<IMUData> Alignment::getStaticData(const std::vector<IMUData>& dataset,double threshold, size_t min_samples) {
    std::vector<IMUData> static_data;
    if (dataset.empty()) return static_data;

    // 计算加速度模长并判断静态状态
    for (size_t i = 0; i < dataset.size(); ++i) {
        const auto& data = dataset[i];
        // 计算加速度模长（减去重力加速度9.81m/s²）
        double acc_magnitude = std::sqrt(
            std::pow(data.acc_x, 2) +
            std::pow(data.acc_y, 2) +
            std::pow(data.acc_z, 2)
        ) - g;

        // 如果模长小于阈值，认为是静态数据
        if (std::abs(acc_magnitude) < threshold) {
            static_data.push_back(data);
        }
        else {
            // 若已收集足够的静态数据，提前结束
            if (static_data.size() >= min_samples) {
                break;
            }
            else {
                // 否则清空已收集的数据，重新开始
                static_data.clear();
            }
        }
    }

    // 确保收集到足够的静态数据
    if (static_data.size() >= min_samples) {
        return static_data;
    }
    else {
        std::cout << "没有足够的初始静态数据";
        return {};  // 未找到足够的静态数据
    }
}

EulerAngles Alignment::alignment(const std::vector<IMUData>& dataset, int type) {

    switch (type) {
    case 1: return globalAverage(dataset);
    case 2: return groupAverage(dataset);
    case 3: return pointwiseProcess(dataset);
    default: throw std::invalid_argument("Invalid type");
    }
}


//全部数据平均
EulerAngles Alignment::globalAverage(const std::vector<IMUData>& data) {
    Eigen::Vector3d acc_sum(0, 0, 0), gyro_sum(0, 0, 0);

    for (const auto& imu : data) {
        acc_sum += Eigen::Vector3d(imu.acc_x, imu.acc_y, imu.acc_z);
        gyro_sum += Eigen::Vector3d(imu.gyro_x, imu.gyro_y, imu.gyro_z);
    }

    Eigen::Vector3d fb = acc_sum / data.size();
    Eigen::Vector3d w_ibb = gyro_sum / data.size();

    return calculateAngles(fb, w_ibb);
}

//matlab源码时想通过分组计算后绘制对准姿态变化图，此处应该不需要
EulerAngles Alignment::groupAverage(const std::vector<IMUData>& data) {
    const int group_size = 200;
    Eigen::Vector3d avg_acc(0, 0, 0), avg_gyro(0, 0, 0);

    for (size_t i = 0; i < data.size(); i += group_size) {
        Eigen::Vector3d acc_tmp(0, 0, 0), gyro_tmp(0, 0, 0);
        int count = 0;

        for (int j = 0; j < group_size && (i + j) < data.size(); ++j) {
            acc_tmp += Eigen::Vector3d(data[i + j].acc_x, data[i + j].acc_y, data[i + j].acc_z);
            gyro_tmp += Eigen::Vector3d(data[i + j].gyro_x, data[i + j].gyro_y, data[i + j].gyro_z);
            ++count;
        }

        avg_acc += acc_tmp / count;
        avg_gyro += gyro_tmp / count;
    }

    const size_t total_groups = (data.size() + group_size - 1) / group_size;
    return calculateAngles(avg_acc / total_groups, avg_gyro / total_groups);
}


//matlab源码时想通过遍历计算后绘制对准姿态变化图，此处应该不需要
EulerAngles Alignment::pointwiseProcess(const std::vector<IMUData>& data) {
    // 实现滑动窗口平均等更复杂的处理逻辑
    // 此处简化为取最后一个样本
    const auto& last = data.back();
    return calculateAngles(
        Eigen::Vector3d(last.acc_x, last.acc_y, last.acc_z),
        Eigen::Vector3d(last.gyro_x, last.gyro_y, last.gyro_z)
    );
}


//计算姿态角
//返回弧度制姿态角
EulerAngles Alignment::calculateAngles(const Eigen::Vector3d& fb,const Eigen::Vector3d& w_ibb) {
    // 构建导航坐标系基向量
    Eigen::Vector3d vg = gn.normalized();
    Eigen::Vector3d vw = gn.cross(w_ien).normalized();
    Eigen::Vector3d vgw = gn.cross(w_ien).cross(gn).normalized();

    // 构建载体坐标系基向量
    Eigen::Vector3d wg = (-fb).normalized();
    Eigen::Vector3d ww = (-fb).cross(w_ibb).normalized();
    Eigen::Vector3d wgw = (-fb).cross(w_ibb).cross(-fb).normalized();

    // 计算方向余弦矩阵
    Eigen::Matrix3d temp1;
    temp1.col(0) = vg;
    temp1.col(1) = vw;
    temp1.col(2) = vgw;

    Eigen::Matrix3d temp2;
    temp2.col(0) = wg;
    temp2.col(1) = ww;
    temp2.col(2) = wgw;

    Eigen::Matrix3d Cbn = temp1 * temp2.transpose(); // 注意转置

    // 计算欧拉角
    return {
        /* pitch */ atan2(-Cbn(2,0), sqrt(pow(Cbn(2,1),2) + pow(Cbn(2,2),2))),
        /* roll  */ atan2(Cbn(2,1), Cbn(2,2)),
        /* yaw   */ atan2(Cbn(1,0), Cbn(0,0))
    };
}




//输出单个姿态角数据
bool Alignment::exportInitialAlignmentEulerAngles(const EulerAngles& angles,
    const std::string& filePath,
    bool degrees,
    int precision) {
    // 将单个姿态角转换为包含一个元素的向量
    return exportInitialAlignmentEulerAngles(std::vector<EulerAngles>{angles},
        filePath,
        degrees,
        precision);
}

// 欧拉角输出函数
// angles:输入弧度制姿态角
// filePath:输出文件地址
// degrees输出格式：true为角度制，false为弧度制
// precision:输出小数位数
bool Alignment::exportInitialAlignmentEulerAngles(const std::vector<EulerAngles>& anglesData,
    const std::string& filePath,
    bool degrees,
    int precision) {
    try {
        // 打开文件
        std::ofstream file(filePath);
        if (!file.is_open()) {
            std::cerr << "无法打开文件: " << filePath << std::endl;
            return false;
        }

        std::cout << "开始输出姿态角结果!" << std::endl;

        // 设置输出精度
        file << std::fixed << std::setprecision(precision);

        // 根据degrees参数设置文件头和单位
        const std::string unit = degrees ? "(deg)" : "(rad)";
        file << "Pitch" << unit << ",Roll" << unit << ",Yaw" << unit << "\n";

        // 写入数据行
        for (const auto& angles : anglesData) {
            // 根据degrees参数决定是否进行弧度->角度转换
            const double pitch = degrees ? angles.pitch * 180 / M_PI : angles.pitch;
            const double roll = degrees ? angles.roll * 180 / M_PI : angles.roll;
            const double yaw = degrees ? angles.yaw * 180 / M_PI : angles.yaw;

            file << pitch << ","
                << roll << ","
                << yaw << "\n";
        }

        // 关闭文件
        file.close();
        std::cout << "姿态角数据已成功导出到: " << filePath << std::endl;
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "导出 CSV 文件时发生异常: " << e.what() << std::endl;
        return false;
    }
}

EulerAngles Alignment::processDynamicDataForAlignment(const std::string& inputFilePath,
    const std::string& outputFilePath,
    double threshold,
    int windowSize,
    int alignmentType,
    bool needHeader,
    int precision) {

    // 创建IMU数据解析器对象
    IMUDataParser DynamicParser;

    // 读取动态IMU数据文件
    std::vector<IMUData> DynamicDataset = DynamicParser.ReadFile(inputFilePath);

    // 转换数据格式
    std::vector<IMUData> DynamicDatasetToAlignment = DynamicParser.OriginalToType1(DynamicDataset);

    // 创建初始对准对象
    Alignment InitialAlignment;

    // 获取初始静态数据
    std::vector<IMUData> InitialStaticDataset = InitialAlignment.getStaticData(DynamicDatasetToAlignment, threshold, windowSize);

    // 计算初始欧拉角
    EulerAngles InitialEulerAngles = InitialAlignment.alignment(InitialStaticDataset, alignmentType);

    // 导出初始对准欧拉角到CSV文件
    InitialAlignment.exportInitialAlignmentEulerAngles(InitialEulerAngles, outputFilePath, needHeader, precision);

    // 返回计算得到的初始欧拉角
    return InitialEulerAngles;
}