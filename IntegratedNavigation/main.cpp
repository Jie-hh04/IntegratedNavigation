#include <iostream>
#include <fstream>
#include <iomanip>
#include <vector>
#include <cmath>
#include <algorithm>
#include "IMUData.h"
#include "GNSSData.h"
#include "Attitude_Update.h"
#include "SpeedUpdate.h"
#include "LocationUpdate.h"
#include "data_output.h"
#include "Initialize.h"
#include "GNSSUpdate.h"
#include "INSUpdate.h"

namespace
{
    constexpr double TIME_EPS = 1e-6;

    bool isTimeEqual(double t1, double t2)
    {
        return std::fabs(t1 - t2) < TIME_EPS;
    }

    bool isTimeInLeftClosedRightOpen(double t, double left, double right)
    {
        return (t > left || isTimeEqual(t, left)) && (t < right && !isTimeEqual(t, right));
    }
}

int main()
{
    // =========================
    // 1. 配置与数据读取
    // =========================
    Config config;

    IMUDataset imuDynamicDataSet;
    imuDynamicDataSet.loadImuData(config);
    if (imuDynamicDataSet.getData().empty()) {
        std::cerr << "IMU data is empty after loading." << std::endl;
        return -1;
    }

    double imuStartTime = imuDynamicDataSet.getStartTime();
    double imuEndTime = imuDynamicDataSet.getEndTime();

    GnssDataSet gnssDataSet;
    gnssDataSet.loadGnssData(config);
    if (config.useGnss && gnssDataSet.getData().empty()) {
        std::cerr << "GNSS data is empty, but config.useGnss is true." << std::endl;
        return -1;
    }

    double gnssStartTime = 0.0;
    double gnssEndTime = 0.0;
    if (!gnssDataSet.getData().empty()) {
        gnssStartTime = gnssDataSet.getStartTime();
        gnssEndTime = gnssDataSet.getEndTime();
    }

    // =========================
    // 2. 输出文件
    // =========================
    auto outpaths = createResultFiles(config);
    std::ofstream navFile(outpaths.navPath, std::ios::out | std::ios::trunc);
    std::ofstream imuErrFile(outpaths.imuErrPath, std::ios::out | std::ios::trunc);
    std::ofstream stdFile(outpaths.stdPath, std::ios::out | std::ios::trunc);

    if (!navFile || !imuErrFile || !stdFile) {
        std::cerr << "Failed to open output files." << std::endl;
        return -1;
    }

    // =========================
    // 3. 计算有效时间区间
    // =========================
    double startTime = imuStartTime;
    double endTime = imuEndTime;

    if (config.useGnss) {
        startTime = std::max(imuStartTime, gnssStartTime);
        endTime = std::min(imuEndTime, gnssEndTime);

        if (startTime > endTime && !isTimeEqual(startTime, endTime)) {
            std::cerr << "No overlapped time range between IMU and GNSS." << std::endl;
            return -1;
        }
    }

    config.startTime = startTime;
    config.endTime = endTime;

    imuDynamicDataSet.filterData(config);
    if (!gnssDataSet.getData().empty()) {
        gnssDataSet.filterData(config);
    }

    if (imuDynamicDataSet.getData().empty()) {
        std::cerr << "IMU data is empty after filtering." << std::endl;
        return -1;
    }

    if (config.useGnss && gnssDataSet.getData().empty()) {
        std::cerr << "GNSS data is empty after filtering, but GNSS update is enabled." << std::endl;
        return -1;
    }

    std::cout << "\nGNSS data and IMU data have been loaded, start calculation." << std::endl;

    // =========================
    // 4. 初始化导航状态和滤波器
    // =========================
    NavStateAndKf navStateAndKf;
    std::pair<KalmanFilter, NavState> kf_navstate_init = navStateAndKf.Initialize(config);

    KalmanFilter kf = kf_navstate_init.first;
    NavState navstate = kf_navstate_init.second;
    NavState laststate = navstate;

    const auto& imuData = imuDynamicDataSet.getData();
    const auto& gnssData = gnssDataSet.getData();

    // =========================
    // 5. 索引初始化
    // =========================
    IMUData lastimu = imuData[0];
    IMUData thisimu = imuData[0];

    // 当前 thisimu 对应的区间长度
    double imudt = 0.0;

    // lastimu 对应的区间长度
    // 对于第一轮循环，这里无法从过滤后的数据中拿到“再前一个样本”，
    // 所以用首个相邻间隔近似。对等采样率 IMU 这是合理的。
    double lastimu_dt = (imuData.size() > 1)
        ? (imuData[1].GetTimeStamp() - imuData[0].GetTimeStamp())
        : (1.0 / std::max(1, config.sampleRate));

    if (lastimu_dt <= 0.0) {
        lastimu_dt = 1.0 / std::max(1, config.sampleRate);
    }

    std::size_t gnssindex = 0;
    if (config.useGnss) {
        while (gnssindex < gnssData.size() &&
            gnssData[gnssindex].GetTimeStamp() < thisimu.GetTimeStamp()) {
            ++gnssindex;
        }
    }

    // =========================
    // 6. 主循环
    // =========================
    double time_counter = 0.0;
    bool pause_gnss_update = false;
    double pause_counter = 0.0;
    double next_pause_time = 100.0;

    int type1 = 0;
    int type2 = 0;
    int type3 = 0;

    for (std::size_t imuindex = 1; imuindex < imuData.size(); ++imuindex)
    {
        // 保存上一时刻的导航状态
        lastimu = thisimu;
        laststate = navstate;

        // 当前 IMU 样本
        thisimu = imuData[imuindex];

        // 当前样本区间长度
        imudt = thisimu.GetTimeStamp() - lastimu.GetTimeStamp();
        if (imudt <= 0.0) {
            std::cerr << "Invalid IMU timestamp order at imuindex = " << imuindex
                << ", dt = " << imudt << std::endl;
            return -1;
        }

        time_counter += imudt;

        // -----------------------------------------
        // 6.1 GNSS 暂停逻辑
        // -----------------------------------------
        if (!config.useGnss) {
            pause_gnss_update = true;
        }
        else if (config.pauseDuration <= 0.0) {
            pause_gnss_update = false;
        }
        else {
            if (!pause_gnss_update && time_counter >= next_pause_time) {
                pause_gnss_update = true;
                pause_counter = 0.0;
                next_pause_time += config.between2Pause;
            }

            if (pause_gnss_update) {
                pause_counter += imudt;
                if (pause_counter >= config.pauseDuration) {
                    pause_gnss_update = false;
                }
            }
        }

        // -----------------------------------------
        // 6.2 调整 GNSS 索引
        // -----------------------------------------
        bool gnss_available = false;

        if (config.useGnss) {
            while (gnssindex < gnssData.size() &&
                gnssData[gnssindex].GetTimeStamp() < lastimu.GetTimeStamp() &&
                !isTimeEqual(gnssData[gnssindex].GetTimeStamp(), lastimu.GetTimeStamp())) {
                ++gnssindex;
            }

            if (gnssindex < gnssData.size()) {
                gnss_available = true;
            }
        }

        // -----------------------------------------
        // 6.3 分支 1：GNSS 时刻 == lastimu 时刻
        // -----------------------------------------
        if (!pause_gnss_update &&
            gnss_available &&
            isTimeEqual(lastimu.GetTimeStamp(), gnssData[gnssindex].GetTimeStamp()))
        {
            GnssData thisgnss = gnssData[gnssindex];

            // 这里暂时保留原来 GNSSUpdate 的调用语义，
            // 因为 gnssUpdate 内部还没一起审查。
            kf = GNSSUpdate::gnssUpdate(
                navstate,
                thisgnss,
                kf,
                config.antLever,
                config.useGnssVel,
                thisimu,
                imudt
            );

            std::pair<KalmanFilter, NavState> kf_navstate_errorFeedBack =
                NavStateAndKf::ErrorFeedback(kf, navstate);

            kf = kf_navstate_errorFeedBack.first;
            navstate = kf_navstate_errorFeedBack.second;

            ++gnssindex;

            // GNSS 更新后，以修正后的状态为传播起点
            laststate = navstate;

            // 对前后两个 IMU 增量都做补偿，再进入双子样本机械编排
            IMUData lastimu_comp = navStateAndKf.compensateIMUerror(lastimu, laststate, lastimu_dt);
            IMUData thisimu_comp = navStateAndKf.compensateIMUerror(thisimu, laststate, imudt);

            navstate = InsUpdate::InsMech(laststate, lastimu_comp, thisimu_comp);
            kf = NavStateAndKf::InsPropagate(navstate, thisimu_comp, imudt, kf, config.corrTime);

            ++type1;
        }
        // -----------------------------------------
        // 6.4 分支 2：GNSS 时刻落在 [lastimu, thisimu) 内
        // -----------------------------------------
        else if (!pause_gnss_update &&
            gnss_available &&
            isTimeInLeftClosedRightOpen(
                gnssData[gnssindex].GetTimeStamp(),
                lastimu.GetTimeStamp(),
                thisimu.GetTimeStamp()))
        {
            std::pair<IMUData, IMUData> first_secIMU =
                Function::interpolate(lastimu, thisimu, gnssData[gnssindex].GetTimeStamp());

            IMUData firstimu = first_secIMU.first;
            IMUData secondimu = first_secIMU.second;

            // ---------- 第一段：lastimu -> firstimu(GNSS时刻) ----------
            double first_dt = firstimu.GetTimeStamp() - lastimu.GetTimeStamp();
            if (first_dt <= 0.0) {
                std::cerr << "Invalid interpolated first_dt at imuindex = " << imuindex << std::endl;
                return -1;
            }

            // 在 GNSS 更新前，先用“更新前状态”补偿第一段所需 IMU
            IMUData lastimu_comp = navStateAndKf.compensateIMUerror(lastimu, laststate, lastimu_dt);
            IMUData firstimu_comp = navStateAndKf.compensateIMUerror(firstimu, laststate, first_dt);

            navstate = InsUpdate::InsMech(laststate, lastimu_comp, firstimu_comp);
            kf = NavStateAndKf::InsPropagate(navstate, firstimu_comp, first_dt, kf, config.corrTime);

            // 在 GNSS 时刻做更新
            GnssData thisgnss = gnssData[gnssindex];

            // 这里同样暂时保留原来的 GNSSUpdate 调用语义
            kf = GNSSUpdate::gnssUpdate(
                navstate,
                thisgnss,
                kf,
                config.antLever,
                config.useGnssVel,
                firstimu,
                first_dt
            );

            std::pair<KalmanFilter, NavState> kf_navstate_errorFeedBack =
                NavStateAndKf::ErrorFeedback(kf, navstate);

            kf = kf_navstate_errorFeedBack.first;
            navstate = kf_navstate_errorFeedBack.second;

            ++gnssindex;

            // ---------- 第二段：firstimu(GNSS时刻) -> secondimu ----------
            laststate = navstate;

            double second_dt = secondimu.GetTimeStamp() - firstimu.GetTimeStamp();
            if (second_dt <= 0.0) {
                std::cerr << "Invalid interpolated second_dt at imuindex = " << imuindex << std::endl;
                return -1;
            }

            // GNSS 更新后，再用“更新后状态”补偿第二段所需 IMU
            IMUData firstimu_comp_after = navStateAndKf.compensateIMUerror(firstimu, laststate, first_dt);
            IMUData secondimu_comp = navStateAndKf.compensateIMUerror(secondimu, laststate, second_dt);

            navstate = InsUpdate::InsMech(laststate, firstimu_comp_after, secondimu_comp);
            kf = NavStateAndKf::InsPropagate(navstate, secondimu_comp, second_dt, kf, config.corrTime);

            ++type2;
        }
        // -----------------------------------------
        // 6.5 分支 3：纯 INS 传播
        // -----------------------------------------
        else
        {
            // 用上一时刻状态对前后两个增量统一补偿
            IMUData lastimu_comp = navStateAndKf.compensateIMUerror(lastimu, laststate, lastimu_dt);
            IMUData thisimu_comp = navStateAndKf.compensateIMUerror(thisimu, laststate, imudt);

            navstate = InsUpdate::InsMech(laststate, lastimu_comp, thisimu_comp);
            kf = NavStateAndKf::InsPropagate(navstate, thisimu_comp, imudt, kf, config.corrTime);

            ++type3;
        }

        // 保存当前历元结果
        saveNavigationData(navstate, kf, navFile, imuErrFile, stdFile);

        // 当前区间长度，下一轮就会成为“lastimu 对应的区间长度”
        lastimu_dt = imudt;
    }

    std::cout << "END" << std::endl;
    std::cout << type1 << "   " << type2 << "   " << type3 << std::endl;

    return 0;
}