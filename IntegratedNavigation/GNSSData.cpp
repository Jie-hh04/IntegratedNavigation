#include "GNSSData.h"
#include <string>       // 提供std::string
#include <vector>       // 提供std::vector
#include <fstream>      // 提供std::ifstream
#include <sstream>      // 提供std::istringstream
#include <iostream>     // 提供std::cout和std::cerr
#include <stdexcept>    // 提供异常处理支持
#include "function.h"

bool GnssDataParser::ParseLine(const std::string& raw_line, GnssData& result) {

    Function::Parameters params;

    std::istringstream iss(raw_line);
    std::string token;

    // 跳过空行
    if (raw_line.empty()) {
        return false;
    }

    // 解析 GPSTime (s)
    if (!(iss >> token)) return false;
    try {
        result.timestamp = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 Latitude (deg)
    if (!(iss >> token)) return false;
    try {
        result.Lat = std::stod(token) * params.D2R;
    }
    catch (...) {
        return false;
    }

    // 解析 Longitude (deg)
    if (!(iss >> token)) return false;
    try {
        result.Lon = std::stod(token) * params.D2R;
    }
    catch (...) {
        return false;
    }

    // 解析 Ellip-Hgt (m)
    if (!(iss >> token)) return false;
    try {
        result.EllipHgt = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 East-Std (m)
    if (!(iss >> token)) return false;
    try {
        result.EastStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 North-Std (m)
    if (!(iss >> token)) return false;
    try {
        result.NorthStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 Up-Std (m)
    if (!(iss >> token)) return false;
    try {
        result.UpStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 Local-VE (m/s)
    if (!(iss >> token)) return false;
    try {
        result.LocalVE = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 Local-VN (m/s)
    if (!(iss >> token)) return false;
    try {
        result.LocalVN = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 Local-VU (m/s)
    if (!(iss >> token)) return false;
    try {
        result.LocalVU = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 EastVel-Std (m/s)
    if (!(iss >> token)) return false;
    try {
        result.EastVelStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 NorthVel-Std (m/s)
    if (!(iss >> token)) return false;
    try {
        result.NorthVelStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    // 解析 UpVel-Std (m/s)
    if (!(iss >> token)) return false;
    try {
        result.UpVelStd = std::stod(token);
    }
    catch (...) {
        return false;
    }

    return true;
}


std::vector<GnssData> GnssDataParser::ReadFile(const std::string& file_path) {

    std::vector<GnssData> dataset;
    std::ifstream input_file(file_path);

    if (!input_file.is_open()) {
        std::cerr << "Failed to open: " << file_path << std::endl;
        return dataset;
    }

    std::cout << "开始读取GNSS数据！" << std::endl;

    std::string line;
    bool is_header = true; // 标记是否为标题行

     //跳过前两行标题
    for (int i = 0; i < 2 && std::getline(input_file, line); i++) {
        //std::cout << "跳过标题行: " << line << std::endl;
    }

    while (std::getline(input_file, line)) {

        // 解析有效数据行
        if (!line.empty()) {
            GnssData data;
            if (ParseLine(line, data)) {
                dataset.push_back(data);
            }
            else {
                std::cerr << "解析失败: " << line << std::endl;
            }
        }
    }

    input_file.close();
    //std::cout << "读取GNSS数据成功! 共读取 " << dataset.size() << " 条记录" << std::endl;
    return dataset;
}


bool GnssDataSet::loadGnssData(const Config& cfg)
{
    GnssDataParser gnssDataParser;

    // 读取静态IMU数据文件
    std::vector<GnssData> OriginalDataset = gnssDataParser.ReadFile(cfg.gnssFilePath);

    // 检查数据集是否为空
    if (OriginalDataset.empty()) {
        std::cerr << "错误: Gnss数据集为空" << std::endl;
        return false;
    }

    gnssDataset = OriginalDataset;

    starttime = OriginalDataset[0].GetTimeStamp();

    endtime = OriginalDataset.back().GetTimeStamp();

    std::cout << "[GNSSDataset::loadGnssData] loaded " << gnssDataset.size()
        << " imu records from: " << cfg.gnssFilePath << std::endl;
    std::cout << "[GNSSDataset::loadGnssData] time range: ["
        << starttime << ", " << endtime << "]" << std::endl;

    return true;

}



bool RefDataSet::loadRefData(const Config& cfg)
{
    GnssDataParser gnssDataParser;

    // 读取静态IMU数据文件
    std::vector<GnssData> OriginalDataset = gnssDataParser.ReadFile(cfg.refFilePath);

    // 检查数据集是否为空
    if (OriginalDataset.empty()) {
        std::cerr << "错误: 参考数据集为空" << std::endl;
        return false;
    }

    gnssDataset = OriginalDataset;

    starttime = OriginalDataset[0].GetTimeStamp();

    endtime = OriginalDataset.back().GetTimeStamp();


}

bool GnssDataSet::filterData(const Config& cfg)
{
    // 过滤IMU数据
    std::vector<GnssData> filteredGnssData;
    for (const auto& data : gnssDataset) {
        if (data.timestamp >= cfg.startTime && data.timestamp <= cfg.endTime) {
            filteredGnssData.push_back(data);
        }
    }

    // 替换原始数据为过滤后的数据
    gnssDataset = std::move(filteredGnssData);

    return true;
}
