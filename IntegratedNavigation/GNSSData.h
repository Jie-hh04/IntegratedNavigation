#pragma once

#define _USE_MATH_DEFINES
#include <string>
#include <vector>
#include <cmath>
#include "config.h"

struct GnssData {
    double timestamp;  // GPSTime (s)
    double Lat;        // Latitude (deg)
    double Lon;        // Longitude (deg)
    double EllipHgt;   // Ellip-Hgt (m)
    double EastStd;    // East-Std (m)
    double NorthStd;   // North-Std (m)
    double UpStd;      // Up-Std (m)
    double LocalVE;    // Local-VE (m/s)
    double LocalVN;    // Local-VN (m/s)
    double LocalVU;    // Local-VU (m/s)
    double EastVelStd; // EastVel-Std (m/s)
    double NorthVelStd;// NorthVel-Std (m/s)
    double UpVelStd;   // UpVel-Std (m/s)

    double GetTimeStamp() const {
        return timestamp;
    }
};


class GnssDataSet {

private:
    std::vector<GnssData> gnssDataset;
    double starttime;
    double endtime;

public:
    //导入数据
    //导入数据格式为角度增量和速度增量
    //后续可以添加角速度提供给对准函数（需要重构对准函数）
    bool loadGnssData(const Config& cfg);

    bool filterData(const Config& cfg);


    // 获取数据的方法
    const std::vector<GnssData>& getData() const { return gnssDataset; }
    double getStartTime() const { return starttime; }
    double getEndTime() const { return endtime; }
};


class GnssDataParser {

private:
    //单行数据读取
    bool ParseLine(const std::string& raw_line, GnssData& result);


public:
    //文件数据读取
    std::vector<GnssData> ReadFile(const std::string& file_path);

};



class RefDataSet {

private:
    std::vector<GnssData> gnssDataset;
    double starttime;
    double endtime;

public:
    //导入数据
    //导入数据格式为角度增量和速度增量
    //后续可以添加角速度提供给对准函数（需要重构对准函数）
    bool loadRefData(const Config& cfg);

    // 获取数据的方法
    const std::vector<GnssData>& getData() const { return gnssDataset; }
    double getStartTime() const { return starttime; }
    double getEndTime() const { return endtime; }
};
