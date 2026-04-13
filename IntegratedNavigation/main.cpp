// main.cpp 111
#include <iostream>
#include <fstream>
#include <iomanip>
#include <vector>
#include "IMUData.h"
#include "GNSSData.h"
#include "Alignment.h"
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

    ////对两小时静态数据进行Allan方差处理
    //IMUDataParser StaticParser;

    //StaticParser.processStaticDataForAllanVariance(config);

    ////初始对准
    //Alignment InitialAlignment;

    //EulerAngles eulerAngles = InitialAlignment.processDynamicDataForAlignment(
    //    "E:\\综合实习\\floatData\\dynamic-17.ASC",
    //    "E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data\\initial_alignment_EulerAngle.csv"
    //);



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

    //获取参考数据
    /*RefDataSet refDataSet;
    refDataSet.loadRefData(config);*/

    //结果保存路径
    auto outpaths = createResultFiles(config);
    std::ofstream navFile(outpaths.navPath, std::ios::app);
    std::ofstream imuErrFile(outpaths.imuErrPath, std::ios::app);
    std::ofstream stdFile(outpaths.stdPath, std::ios::app);


    //get process time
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
    std::cout << std::endl << "START" << std::endl;
    double lastprecent = 0.0;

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

    /*int refindex = 0;
    while (refDataSet.getData()[refindex].GetTimeStamp() < thisimu.GetTimeStamp())
        refindex = refindex + 1;*/

    int zeroindex = 0;



    //%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    //%%% MAIN PROCEDD PROCEDURE!
    //%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    double time_counter = 0.0;
    bool pause_gnss_update = false;
    double pause_counter = 0.0;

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

        //检查是否需要暂停GNSS更新
        if (!config.useGnss) {
            pause_gnss_update = true;
        }
        else {
            if (fmod(time_counter, config.between2Pause) < 10) {
                pause_gnss_update = true;
                pause_counter = 0;
            }
            if (pause_gnss_update) {
                pause_counter = pause_counter + imudt;
                if (pause_counter >= config.pauseDuration) {
                    pause_gnss_update = false;
                }
            }
        }
        //%% compensate IMU error         ./代表逐元素除法， ones创建一个指定尺寸的全1数组或矩阵
        IMUData thisimu_compensate = navStateAndKf.compensateIMUerror(thisimu, navstate, imudt);


        //%% adjust GNSS index
        while (gnssindex <= gnssDataSet.getData().size() && gnssDataSet.getData()[gnssindex].GetTimeStamp() < lastimu.GetTimeStamp()) {
            gnssindex = gnssindex + 1;
        }
        if (gnssindex > gnssDataSet.getData().size()) {
            std::cout << std::endl << "GNSS file END!" << std::endl;
        }
        //%% adjust REF index
        /*while (refindex <= refDataSet.getData().size() && refDataSet.getData()[refindex].GetTimeStamp() < lastimu.GetTimeStamp()) {
            refindex = refindex + 1;
        }
        if (refindex > refDataSet.getData().size()) {
            std::cout << std::endl << "REF file END!" << std::endl;
        }*/
        

        // determine whether gnss update is required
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


    //惯导机械编排
    //AttitudeUpdater attitudeUpdater;
    //SpeedUpdater speedUpdater;
    //LocationUpdater locationUpdater;

    //Eigen::Matrix3d cbn_k_1 = InitialEulerAngles.AttitudeMat();// 初始化姿态矩阵
   
    //Eigen::Vector3d v_k_2n(0.0, 0.0, 0.0);//初始速度
    //Eigen::Vector3d v_k_1n(0.0, 0.0, 0.0);//初始速度

    //Eigen::Vector3d position_k_2(30.53639 * M_PI / 180, 114.35528 * M_PI / 180, 37.9961);//初始位置（从.o文件获取）
    //Eigen::Vector3d position_k_1(30.53639 * M_PI / 180, 114.35528 * M_PI / 180, 37.9961);//初始位置（从.o文件获取）

    ////将原始数据转换为机械编排需要的角度、速度变化量形式
    //std::vector<IMUData> DynamicDatasetToUpdate = DynamicParser.OriginalToType2(DynamicDataset);

    //for (size_t i = 0; i < DynamicDatasetToUpdate.size() - 1; ++i) {
    //    IMUData data_k_1 = DynamicDatasetToUpdate[i];
    //    IMUData data_k = DynamicDatasetToUpdate[i + 1];

    //    if (data_k_1.GetSpeed() > 0) {
    //        //开始运动，否则零速修正
    //        Eigen::Matrix3d cbn_k = attitudeUpdater.postureUpdate(cbn_k_1, v_k_1n, position_k_1, data_k_1, data_k);
    //        Eigen::Vector3d v_kn = speedUpdater.Speedupdate(cbn_k_1, v_k_2n, v_k_1n, position_k_2, position_k_1, data_k_1, data_k, true);
    //        Eigen::Vector3d position_k = locationUpdater.locationUpdate(v_k_1n, v_kn, position_k_1);

    //        //计算站心坐标
    //        Eigen::Vector3d NEH = locationUpdater.NE_compute(position_k);

    //        // 假设data_k包含时间戳信息
    //        double timeStamp = data_k.GetTimeStamp(); // 需要IMUData类有获取时间戳的方法

    //        // 输出到CSV文件
    //        outputIMUResultsToFile("E:\\DEMO\\c-cpp_projects\\Integrated_Internship\\DataVisualization\\result_data\\imu.csv", cbn_k, v_kn, position_k, NEH, timeStamp);

    //        //数据更新
    //        data_k_1 = data_k;
    //        cbn_k_1 = cbn_k;
    //        v_k_2n = v_k_1n;
    //        v_k_1n = v_kn;
    //        position_k_2 = position_k_1;
    //        position_k_1 = position_k;
    //    }
    //}

    return 0;
}