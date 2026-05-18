#pragma once
#include <Eigen/Dense>
#include <string>

namespace msimu {

class IDrone;  // forward declaration

/**
 * @brief Abstract interface for a magnetometer sensor.
 */
class ISensor {
public:
  virtual ~ISensor() = default;

  std::string    name;
  Eigen::Vector3d relativePosition{Eigen::Vector3d::Zero()};
  Eigen::Vector3d measurement{Eigen::Vector3d::Zero()};

  /**
   * @brief Take a measurement given the parent drone's current state.
   * @return  Measurement vector (or scalar packed in x) in sensor / body frame.
   */
  virtual Eigen::Vector3d makeMeasurement(const IDrone & drone) = 0;
};

}  // namespace msimu
