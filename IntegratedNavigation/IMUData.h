// IMUData.h
#pragma once

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#include "config.h"

struct IMUData {
    //IMU数据，采用角增量和速度增量格式。
    double timestamp = 0.0;
    double acc_z = 0.0;
    double acc_y = 0.0;
    double acc_x = 0.0;
    double gyro_z = 0.0;
    double gyro_y = 0.0;
    double gyro_x = 0.0;


    double GetSpeed() const {
        return std::sqrt(gyro_x * gyro_x + gyro_y * gyro_y);
    }

    double GetTimeStamp() const {
        return timestamp;
    }
};


class IMUDataset {
private:

    std::vector<IMUData> imuDataset;
    double starttime = 0.0;
    double endtime = 0.0;
    void updateTimeRange();

public:
    
    bool loadImuData(const Config& cfg);
    // 按配置中的时间范围筛选数据。
    bool filterData(const Config& cfg);
    const std::vector<IMUData>& getData() const { return imuDataset; }
    double getStartTime() const { return starttime; }
    double getEndTime() const { return endtime; }
};
