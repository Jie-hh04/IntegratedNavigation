#include "IMUData.h"
#include <sstream>
#include <algorithm>
#include <fstream>
#include <iostream>
#include "function.h"
using namespace std;


//单行数据分隔
vector<string> SplitString(const string& s, char delimiter) {
    vector<string> tokens;
    string token;
    istringstream tokenStream(s);
    while (getline(tokenStream, token, delimiter)) {
        if (!token.empty()) {
            tokens.push_back(token);
        }
    }
    return tokens;
}

bool ValidateFieldCount(const vector<string>& fields) {
    return fields.size() >= 11;
}


//单行数据获取
bool IMUDataParser::ParseLine(const std::string& raw_line, IMUData& result) {
    size_t semicolon_pos = raw_line.find(';');
    if (semicolon_pos == string::npos) return false;

    string data_part = raw_line.substr(semicolon_pos + 1);
    vector<string> fields = SplitString(data_part, ',');
    if (!ValidateFieldCount(fields)) return false;

    try {
        result.timestamp = stod(fields[3]);
        double acc_z = stod(fields[5]);
        double acc_y = stod(fields[6]) * (-1);
        double acc_x = stod(fields[7]);

        double gyro_z = stod(fields[8]);
        double gyro_y = stod(fields[9]) * (-1);
        string gyro_x_str = fields[10];
        size_t star_pos = gyro_x_str.find('*');
        if (star_pos != string::npos) {
            gyro_x_str = gyro_x_str.substr(0, star_pos);
        }
        double gyro_x = stod(gyro_x_str);

        //原始顺序
        //result.acc_x = acc_x;
        //result.acc_y = acc_y;
        //result.acc_z = acc_z;
        //result.gyro_x = gyro_x;
        //result.gyro_y = gyro_y;
        //result.gyro_z = gyro_z;

        //数据坐标转换（为了适应老师的算法）
        result.acc_x = acc_y;
        result.acc_y = acc_x;
        result.acc_z = -1 * acc_z;
        result.gyro_x = gyro_y;
        result.gyro_y = gyro_x;
        result.gyro_z = -1 * gyro_z;

    }
    catch (...) {
        return false;
    }
    return true;
}

//文件数据获取
std::vector<IMUData> IMUDataParser::ReadFile(const std::string& file_path) {
    std::vector<IMUData> dataset;
    std::ifstream input_file(file_path);

    if (!input_file.is_open()) {
        std::cerr << "Failed to open: " << file_path << std::endl;
        return dataset;
    }

    std::cout << "开始读取IMU数据！" << endl;
    // 第一步：统计文件总行数
    size_t total_lines = 0;
    std::string line;
    while (std::getline(input_file, line)) {
        ++total_lines;
    }
    input_file.clear();                  // 清除EOF等错误状态
    input_file.seekg(0, std::ios::beg);  // 回到文件开头

    // 预分配内存
    dataset.reserve(total_lines);        // 根据总行数预留空间,避免频繁扩容带来的性能消耗

    // 第二步：逐行解析
    IMUData data;
    while (std::getline(input_file, line)) {
        if (ParseLine(line, data)) {
            dataset.push_back(data);     // 直接添加，无需扩容
        }
        else {
            std::cerr << "Parse failed: " << line << std::endl;
        }
    }
    input_file.close();

    std::cout << "读取IMU数据成功!" << endl << endl;
    return dataset;
}

//将原始数据转换为角速度和比力度数据
//输入原始数据
std::vector<IMUData> IMUDataParser::OriginalToType1(const std::vector<IMUData> OriginalData)
{
    std::vector<IMUData> dataset;
    dataset.reserve(OriginalData.size()); // 预分配内存以提高性能

    const double multiplierToAcc = 3.74094009399414e-06;
    const double multiplierToGyo = 3.0517578125e-05;


    for (const auto& data : OriginalData) {
        IMUData newData = data; // 复制原始数据

        // 假设IMUData包含需要乘以常数的字段，例如：
        newData.acc_z *= multiplierToAcc; // 加速度乘以常数
        newData.acc_y *= multiplierToAcc;
        newData.acc_x *= multiplierToAcc;

        newData.gyro_z *= multiplierToGyo;    // 陀螺仪数据乘以常数
        newData.gyro_y *= multiplierToGyo;
        newData.gyro_x *= multiplierToGyo;


        dataset.push_back(newData); // 将处理后的数据添加到结果集
    }

    return dataset;
}

//将原始数据转换为角度变化量和线速度变化量数据(单位为弧度、米每秒)
//输入原始数据
std::vector<IMUData> IMUDataParser::OriginalToType2(const std::vector<IMUData> OriginalData)
{
    Function::Parameters param;

    std::vector<IMUData> dataset;
    dataset.reserve(OriginalData.size()); // 预分配内存以提高性能

    const double multiplierToAcc = 2.99275207519531e-8;
    const double multiplierToGyo = 2.44140625e-7;


    for (const auto& data : OriginalData) {
        IMUData newData = data; // 复制原始数据

        // IMUData包含需要乘以常数的字段，例如：
        newData.acc_z *= multiplierToAcc; // 加速度乘以常数
        newData.acc_y *= multiplierToAcc;
        newData.acc_x *= multiplierToAcc;

        newData.gyro_z *= multiplierToGyo * param.D2R;// 陀螺仪数据乘以常数
        newData.gyro_y *= multiplierToGyo * param.D2R;
        newData.gyro_x *= multiplierToGyo * param.D2R;


        dataset.push_back(newData); // 将处理后的数据添加到结果集
    }

    return dataset;
}

bool IMUDataset::loadImuData(const Config& cfg)
{
    // 创建IMU数据解析器对象
    IMUDataParser DynamicParser;

    // 读取静态IMU数据文件
    std::vector<IMUData> OriginalDataset = DynamicParser.ReadFile(cfg.imuFilePath);

    // 转换数据格式
    std::vector<IMUData> DataSet = DynamicParser.OriginalToType2(OriginalDataset);

    // 检查数据集是否为空
    if (DataSet.empty()) {
        std::cerr << "错误: IMU数据集为空" << std::endl;
        return false;
    }

    imuDataset = DataSet;

    starttime = DataSet[0].GetTimeStamp();

    endtime = DataSet.back().GetTimeStamp();

    return true;
}

bool IMUDataset::filterData(const Config& cfg)
{
    // 过滤IMU数据
    std::vector<IMUData> filteredImuData;
    for (const auto& data : imuDataset) {
        if (data.timestamp >= cfg.startTime && data.timestamp <= cfg.endTime) {
            filteredImuData.push_back(data);
        }
    }

    // 替换原始数据为过滤后的数据
    imuDataset = std::move(filteredImuData);

    return true;
}




//sample_rate:采样率
//imuBuffer_ imu数据
AllanResult IMUDataParser::computeAllanVariance(double sample_rate, std::vector<IMUData> imuBuffer_)
{

    std::cout << "开始计算Allan方差!" << endl;
    // 获取各轴数据（获取相对于初始时刻的累积加速度/角度增量）
    std::vector<double> theta_acc_x = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.acc_x; });
    std::vector<double> theta_acc_y = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.acc_y; });
    std::vector<double> theta_acc_z = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.acc_z; });
    std::vector<double> theta_gyro_x = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.gyro_x; });
    std::vector<double> theta_gyro_y = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.gyro_y; });
    std::vector<double> theta_gyro_z = integrateData(imuBuffer_, sample_rate, [](const IMUData& d) { return d.gyro_z; });

    // 计算最大分块数
    const size_t N = imuBuffer_.size();
    std::vector<int> m_values = computeClusterSizes(N);

    AllanResult result;
    // 遍历所有分块长度
    for (int m : m_values) {
        const double tau = m / sample_rate;
        result.tau.push_back(tau);

        // 计算各轴方差
        result.acc_x_var.push_back(computeAxisVariance(theta_acc_x, m));
        result.acc_y_var.push_back(computeAxisVariance(theta_acc_y, m));
        result.acc_z_var.push_back(computeAxisVariance(theta_acc_z, m));
        result.gyro_x_var.push_back(computeAxisVariance(theta_gyro_x, m));
        result.gyro_y_var.push_back(computeAxisVariance(theta_gyro_y, m));
        result.gyro_z_var.push_back(computeAxisVariance(theta_gyro_z, m));
    }

    std::cout << "Allan方差计算完成！" << endl;
    return result;
}

//积分函数
template<typename F>
std::vector<double> IMUDataParser::integrateData(const std::vector<IMUData>& data, double dt, F selector) {
    std::vector<double> theta;
    double sum = 0.0;
    for (const auto& d : data) {
        sum += selector(d) * dt; // 积分得到相对于初始时刻的累积角度/加速度速度增量
        theta.push_back(sum);
    }
    return theta;
}

// 计算单个轴的Allan方差（重叠式算法）
double IMUDataParser::computeAxisVariance(const std::vector<double>& theta, int m)
{
    const size_t N = theta.size();
    if (N < 2 * m) return 0.0;

    double sum = 0.0;
    const size_t count = N - 2 * m;

    for (size_t k = 0; k < count; ++k) {
        double delta = theta[k + 2 * m] - 2 * theta[k + m] + theta[k];
        sum += delta * delta;
    }

    return sum / (2.0 * m * m * count);
}

// 生成分块长度序列
std::vector<int> IMUDataParser::computeClusterSizes(size_t N) {
    std::vector<int> m_values;
    int max_m = static_cast<int>(std::pow(2, std::log2(N / 2)));

    // 生成对数间隔的分块长度
    for (int m = 1; m <= max_m; m = std::ceil(m * 1.5)) {
        m_values.push_back(m);
    }
    return m_values;
}

/**
 * 将Allan方差分析结果导出为CSV文件
 * @param result 包含Allan方差计算结果的结构体
 * @param filename 输出的CSV文件名
 * @return 成功返回true，失败返回false
 */
bool IMUDataParser::exportAllanVarianceToCSV(const AllanResult& result, const std::string& filename) {
    try {
        // 打开文件
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "无法打开文件: " << filename << std::endl;
            return false;
        }

        std::cout << "开始输出Allan方差结果!" << endl;
        // 写入CSV文件头
        file << "Tau(sec),AccX_Var,AccY_Var,AccZ_Var,GyroX_Var,GyroY_Var,GyroZ_Var,"
            "AccX_Sigma,AccY_Sigma,AccZ_Sigma,GyroX_Sigma,GyroY_Sigma,GyroZ_Sigma\n";

        // 获取数据点数量（所有轴的数据点数量应该相同）
        size_t num_points = result.tau.size();

        // 写入数据行
        for (size_t i = 0; i < num_points; ++i) {
            // 计算Allan标准差（平方根方差）
            double acc_x_sigma = std::sqrt(result.acc_x_var[i]);
            double acc_y_sigma = std::sqrt(result.acc_y_var[i]);
            double acc_z_sigma = std::sqrt(result.acc_z_var[i]);
            double gyro_x_sigma = std::sqrt(result.gyro_x_var[i]);
            double gyro_y_sigma = std::sqrt(result.gyro_y_var[i]);
            double gyro_z_sigma = std::sqrt(result.gyro_z_var[i]);

            // 写入一行数据
            file << result.tau[i] << ","
                << result.acc_x_var[i] << ","
                << result.acc_y_var[i] << ","
                << result.acc_z_var[i] << ","
                << result.gyro_x_var[i] << ","
                << result.gyro_y_var[i] << ","
                << result.gyro_z_var[i] << ","
                << acc_x_sigma << ","
                << acc_y_sigma << ","
                << acc_z_sigma << ","
                << gyro_x_sigma << ","
                << gyro_y_sigma << ","
                << gyro_z_sigma << "\n";
        }

        // 关闭文件
        file.close();
        std::cout << "Allan方差数据已成功导出到: " << filename << std::endl;
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "导出CSV文件时发生异常: " << e.what() << std::endl;
        return false;
    }
}


//
void IMUDataParser::processStaticDataForAllanVariance(const Config& cfg) {

    // 创建IMU数据解析器对象
    IMUDataParser StaticParser;

    // 读取静态IMU数据文件
    std::vector<IMUData> OriginalStaticDataset = StaticParser.ReadFile(cfg.staicImuFilePath);

    // 转换数据格式
    std::vector<IMUData> StaticDataSetToAllan = StaticParser.OriginalToType1(OriginalStaticDataset);

    // 计算Allan方差
    AllanResult allanresult = StaticParser.computeAllanVariance(cfg.sampleRate, StaticDataSetToAllan);

    // 导出Allan方差结果到CSV文件
    StaticParser.exportAllanVarianceToCSV(allanresult, cfg.allanVarianceFilePath);
}