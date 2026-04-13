#include "IMUData.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>

#include "function.h"

namespace {
    // 去掉字符串首尾空白
    inline std::string trim(const std::string& s) {
        size_t begin = 0;
        while (begin < s.size() && std::isspace(static_cast<unsigned char>(s[begin]))) {
            ++begin;
        }

        size_t end = s.size();
        while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
            --end;
        }

        return s.substr(begin, end - begin);
    }

    // 按逗号切分，适合当前这种简单 csv
    inline std::vector<std::string> splitCSVLine(const std::string& line) {
        std::vector<std::string> tokens;
        std::stringstream ss(line);
        std::string item;

        while (std::getline(ss, item, ',')) {
            tokens.push_back(trim(item));
        }

        return tokens;
    }
}

void IMUDataset::updateTimeRange() {
    if (imuDataset.empty()) {
        starttime = 0.0;
        endtime = 0.0;
        return;
    }

    starttime = imuDataset.front().timestamp;
    endtime = imuDataset.back().timestamp;
}

bool IMUDataset::loadImuData(const Config& cfg) {
    imuDataset.clear();
    starttime = 0.0;
    endtime = 0.0;

    const std::string filePath = cfg.imuFilePath;

    if (filePath.empty()) {
        std::cerr << "[IMUDataset::loadImuData] imu file path is empty." << std::endl;
        return false;
    }

    std::ifstream ifs(filePath);
    if (!ifs.is_open()) {
        std::cerr << "[IMUDataset::loadImuData] failed to open file: " << filePath << std::endl;
        return false;
    }

    std::string line;
    bool headerChecked = false;
    size_t lineNumber = 0;

    while (std::getline(ifs, line)) {
        ++lineNumber;

        line = trim(line);
        if (line.empty()) {
            continue;
        }

        // 跳过 UTF-8 BOM
        if (lineNumber == 1 && line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line = line.substr(3);
        }

        // 第一行如果是表头，则跳过
        if (!headerChecked) {
            headerChecked = true;
            std::string lowerLine = line;
            std::transform(lowerLine.begin(), lowerLine.end(), lowerLine.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

            if (lowerLine.find("timestamp") != std::string::npos) {
                continue;
            }
        }

        const auto tokens = splitCSVLine(line);
        if (tokens.size() < 7) {
            std::cerr << "[IMUDataset::loadImuData] invalid csv line " << lineNumber
                << ", expected 7 columns, got " << tokens.size() << std::endl;
            continue;
        }

        try {
            IMUData data;
            data.timestamp = std::stod(tokens[0]);
            data.acc_z = std::stod(tokens[1]);
            data.acc_y = std::stod(tokens[2]);
            data.acc_x = std::stod(tokens[3]);
            data.gyro_z = std::stod(tokens[4]);
            data.gyro_y = std::stod(tokens[5]);
            data.gyro_x = std::stod(tokens[6]);

            imuDataset.emplace_back(data);
        }
        catch (const std::exception& e) {
            std::cerr << "[IMUDataset::loadImuData] parse error at line " << lineNumber
                << ": " << e.what() << std::endl;
            continue;
        }
    }

    ifs.close();

    if (imuDataset.empty()) {
        std::cerr << "[IMUDataset::loadImuData] no valid imu data loaded from: "
            << filePath << std::endl;
        return false;
    }

    // 如果文件时间可能无序，建议排序；如果本来就有序，也没问题
    std::sort(imuDataset.begin(), imuDataset.end(),
        [](const IMUData& a, const IMUData& b) {
            return a.timestamp < b.timestamp;
        });

    updateTimeRange();

    std::cout << "[IMUDataset::loadImuData] loaded " << imuDataset.size()
        << " imu records from: " << filePath << std::endl;
    std::cout << "[IMUDataset::loadImuData] time range: ["
        << starttime << ", " << endtime << "]" << std::endl;


    return true;
}

bool IMUDataset::filterData(const Config& cfg)
{
    // 过滤IMU数据
    std::vector<IMUData> filteredIMUData;
    for (const auto& data : imuDataset) {
        if (data.timestamp >= cfg.startTime && data.timestamp <= cfg.endTime) {
            filteredIMUData.push_back(data);
        }
    }

    // 替换原始数据为过滤后的数据
    imuDataset = std::move(filteredIMUData);

    return true;
}
