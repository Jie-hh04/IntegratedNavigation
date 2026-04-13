#ifndef INSUPDATE_H
#define INSUPDATE_H

#include "IMUData.h"
#include "Initialize.h"
#include <Eigen/Dense>

class InsUpdate {
public:
	// 惯性导航力学方程实现
	static NavState InsMech(const NavState& laststate, const IMUData& lastimu, const IMUData& thisimu);


};

#endif // INSUPDATE_H    