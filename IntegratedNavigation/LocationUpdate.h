#ifndef LOCATION_UPDATER_HPP
#define LOCATION_UPDATER_HPP

#include <Eigen/Dense>

class LocationUpdater {
public:
    // 位置更新函数
    Eigen::Vector3d locationUpdate(const Eigen::Vector3d& v_k_1n,
        const Eigen::Vector3d& v_kn,
        const Eigen::Vector3d& position_k_1);
    Eigen::Vector3d NE_compute(const Eigen::Vector3d& position_k);

private:
    // 计算子午圈半径和卯酉圈半径
    Eigen::Vector2d rmnGet(double phi) const;
};

#endif // LOCATION_UPDATER_HPP    