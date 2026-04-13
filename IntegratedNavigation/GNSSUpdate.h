#ifndef GNSS_UPDATE_H
#define GNSS_UPDATE_H

#include <Eigen/Dense>
#include <vector>
#include "Initialize.h"
#include "IMUData.h"
#include "GNSSData.h"

class GNSSUpdate {
public:
    static KalmanFilter gnssUpdate(NavState& navstate, const GnssData& gnssdata, KalmanFilter& kf,
        const std::vector<double>& antlever, bool usegnssvel,
        const IMUData& thisimu, double dt);
};

#endif