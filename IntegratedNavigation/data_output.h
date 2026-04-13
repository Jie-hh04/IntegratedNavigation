#pragma once
#include "config.h"
#include "Initialize.h"

#define M_PI 3.14159265358979323846
void outputIMUResultsToFile(const std::string& filename,
    const Eigen::Matrix3d& cbn_k,
    const Eigen::Vector3d& v_kn,
    const Eigen::Vector3d& position_k,
    const Eigen::Vector3d& NEH,
    double timeStamp,
    bool append = true);

struct ResultPaths {
    std::string navPath;
    std::string imuErrPath;
    std::string stdPath;
};


ResultPaths createResultFiles(const Config& cfg);


void saveNavigationData(const NavState& navstate, const KalmanFilter& kf,
    std::ofstream& navfp, std::ofstream& imuerrfp, std::ofstream& stdfp);