// main.cpp 111
#include <iostream>
#include <fstream>
#include <iomanip>
#include <vector>
#include "IMUData.h"
#include "GNSSData.h"
#include "Attitude_Update.h"
#include "SpeedUpdate.h"
#include "LocationUpdate.h"
#include "data_output.h"
#include "Initialize.h"
#include "GNSSUpdate.h"
#include "INSUpdate.h"

int main() {

    //获取配置文件
    Config config;

    //获取imu数据
    IMUDataset imuDynamicDataSet;
    imuDynamicDataSet.loadImuData(config);
    double imuStartTime = imuDynamicDataSet.getStartTime();
    double imuEndTime = imuDynamicDataSet.getEndTime();
    
    //获取gnss数据
    GnssDataSet gnssDataSet;
    gnssDataSet.loadGnssData(config);
    double gnssStartTime = gnssDataSet.getStartTime();
    double gnssEndTime = gnssDataSet.getEndTime();


    //结果保存路径
    auto outpaths = createResultFiles(config);
    std::ofstream navFile(outpaths.navPath, std::ios::app);
    std::ofstream imuErrFile(outpaths.imuErrPath, std::ios::app);
    std::ofstream stdFile(outpaths.stdPath, std::ios::app);

    //start time and end time最小的开始时间和最大的结束时间
    double startTime;
    double endTime;

    if (imuStartTime > gnssStartTime)
        startTime = imuStartTime;
    else
        startTime = gnssStartTime;
    if (imuEndTime > gnssEndTime)
        endTime = gnssEndTime;
    else
        endTime = imuEndTime;

    config.startTime = startTime;
    config.endTime = endTime;

    //筛选出在时间范围内的 IMU Gnss 数据
    imuDynamicDataSet.filterData(config);
    gnssDataSet.filterData(config);

    //for debug
    std::cout << std::endl << "GNSSdata and IMUdata has loaded,start caculate" << std::endl;

    //初始化
    NavStateAndKf navStateAndKf;
    std::pair<KalmanFilter, NavState> kf_navstate_init = navStateAndKf.Initialize(config);

    KalmanFilter kf = kf_navstate_init.first;
    NavState navstate = kf_navstate_init.second;
    NavState laststate = navstate;

    //data index preprocess
    IMUData lastimu = imuDynamicDataSet.getData()[0];
    IMUData thisimu = imuDynamicDataSet.getData()[0];
    double imudt = thisimu.GetTimeStamp() - lastimu.GetTimeStamp();
    int gnssindex = 0;
    while (gnssDataSet.getData()[gnssindex].GetTimeStamp() < thisimu.GetTimeStamp())
        gnssindex = gnssindex + 1;


    int zeroindex = 0;

    //%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    //%%% MAIN PROCEDD PROCEDURE!
    //%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    double time_counter = 0.0;
    bool pause_gnss_update = false;
    double pause_counter = 0.0;
    double next_pause_time = 100;//第一次暂停gnss更新时间
    int type1 = 0;
    int type2 = 0;
    int type3 = 0;
     
    for (int imuindex = 1; imuindex < imuDynamicDataSet.getData().size(); imuindex++)
    {
        //set value of last state
        lastimu = thisimu;
        laststate = navstate;
        thisimu = imuDynamicDataSet.getData()[imuindex];
        imudt = thisimu.GetTimeStamp() - lastimu.GetTimeStamp();
        time_counter = time_counter + imudt;

        if (!config.useGnss) {
            pause_gnss_update = true;
        }
        else if (config.pauseDuration <= 0) {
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
        //%% compensate IMU error
        IMUData thisimu_compensate = navStateAndKf.compensateIMUerror(thisimu, navstate, imudt);


        //%% adjust GNSS index
        //gnss数据需要在imu数据的下一个历元
        while (gnssindex <= gnssDataSet.getData().size() && gnssDataSet.getData()[gnssindex].GetTimeStamp() < lastimu.GetTimeStamp()) {
            gnssindex = gnssindex + 1;
        }
        if (gnssindex > gnssDataSet.getData().size()) {
            std::cout << std::endl << "GNSS file END!" << std::endl;
        }
        

        //gnssTime = imuTime
        if (!pause_gnss_update && lastimu.GetTimeStamp() == gnssDataSet.getData()[gnssindex].GetTimeStamp()) {

            // do gnss update for the current state
            GnssData thisgnss = gnssDataSet.getData()[gnssindex];
            imudt = thisimu.GetTimeStamp() - lastimu.GetTimeStamp();
            kf = GNSSUpdate::gnssUpdate(navstate, thisgnss, kf, config.antLever, config.useGnssVel, thisimu, imudt);//gnss修正
            std::pair<KalmanFilter, NavState> kf_navstate_errorFeedBack = NavStateAndKf::ErrorFeedback(kf, navstate);

            kf = kf_navstate_errorFeedBack.first;
            navstate = kf_navstate_errorFeedBack.second;

            gnssindex = gnssindex + 1;
            laststate = kf_navstate_errorFeedBack.second;

            imudt = thisimu.GetTimeStamp() - lastimu.GetTimeStamp();

            navstate = InsUpdate::InsMech(laststate, lastimu, thisimu);

            kf = NavStateAndKf::InsPropagate(navstate, thisimu, imudt, kf, config.corrTime);//ins

            type1 = type1 + 1;
        }
        //last IMU time < GNSS time < this IMU time
        else if (!pause_gnss_update && (lastimu.GetTimeStamp() <= gnssDataSet.getData()[gnssindex].GetTimeStamp())
            && (thisimu.GetTimeStamp() > gnssDataSet.getData()[gnssindex].GetTimeStamp())) {

            std::pair<IMUData, IMUData> first_secIMU = Function::interpolate(lastimu, thisimu, gnssDataSet.getData()[gnssindex].GetTimeStamp());

            // do propagation for first imu
            IMUData firstimu = first_secIMU.first;
            IMUData secondimu = first_secIMU.second;
            imudt = firstimu.GetTimeStamp() - lastimu.GetTimeStamp();

            navstate = InsUpdate::InsMech(laststate, lastimu, firstimu);

            kf = NavStateAndKf::InsPropagate(navstate, firstimu, imudt, kf, config.corrTime);

            //do gnss update
            GnssData thisgnss = gnssDataSet.getData()[gnssindex];

            kf= GNSSUpdate::gnssUpdate(navstate, thisgnss, kf, config.antLever, config.useGnssVel, firstimu, imudt);

            std::pair<KalmanFilter, NavState> kf_navstate_errorFeedBack = NavStateAndKf::ErrorFeedback(kf, navstate);

            kf = kf_navstate_errorFeedBack.first;
            navstate = kf_navstate_errorFeedBack.second;

            gnssindex = gnssindex + 1;
            laststate = navstate;
            lastimu = firstimu;

            // do propagation for second imu
            imudt = secondimu.GetTimeStamp() - lastimu.GetTimeStamp();

            navstate = InsUpdate::InsMech(laststate, lastimu, secondimu);

            kf = NavStateAndKf::InsPropagate(navstate, secondimu, imudt, kf, config.corrTime);

            type2 = type2 + 1;

        }
        else {

            // only do propagation
            // INS mechanization
            navstate = InsUpdate::InsMech(laststate, lastimu, thisimu);

            kf = NavStateAndKf::InsPropagate(navstate, thisimu, imudt, kf, config.corrTime);

            type3 = type3 + 1;

        }
        
        saveNavigationData(navstate, kf, navFile, imuErrFile, stdFile);

    }

    std::cout << "END" << std::endl << type1 << "   " << type2 << "   " << type3 << std::endl;

    return 0;
}
