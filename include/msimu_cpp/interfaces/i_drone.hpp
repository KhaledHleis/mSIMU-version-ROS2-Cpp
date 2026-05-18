#pragma once
#include <vector>
#include <memory>
#include <string>
#include <Eigen/Dense>

namespace msimu {

class ISensor;   // forward declarations
class IWorld;

/**
 * @brief Abstract interface for the simulated drone platform.
 */
class IDrone {
public:
  virtual ~IDrone() = default;

  std::string     name;
  Eigen::Vector3d currentPosition{Eigen::Vector3d::Zero()};  ///< NED [m]
  Eigen::Vector3d currentRotation{Eigen::Vector3d::Zero()};  ///< [roll, pitch, yaw] rad

  virtual void updateCurrentData() = 0;
  virtual void updatePosition(double lon, double lat,
                              const Eigen::Vector3d & rotation,
                              double depth) = 0;
};

}  // namespace msimu
