#pragma once
#include <string>
#include <Eigen/Dense>
#include "msimu_cpp/interfaces/i_sensor.hpp"
#include "msimu_cpp/interfaces/i_drone.hpp"

namespace msimu {

// ─────────────────────────────────────────────────────────────────────────────
// Fluxgate  (vector magnetometer – measures all 3 body-frame components)
// ─────────────────────────────────────────────────────────────────────────────
class Fluxgate : public ISensor {
public:
  explicit Fluxgate(std::string name,
                    const Eigen::Vector3d & relPos = Eigen::Vector3d::Zero());

  /**
   * @brief Compute field at sensor NED position, then rotate to body frame.
   * @return  3-component measurement in body frame [nT].
   */
  Eigen::Vector3d makeMeasurement(const IDrone & drone) override;
};

// ─────────────────────────────────────────────────────────────────────────────
// Scalar  (total-field magnetometer – returns ||B|| packed in .x())
// ─────────────────────────────────────────────────────────────────────────────
class Scalar : public ISensor {
public:
  explicit Scalar(std::string name,
                  const Eigen::Vector3d & relPos = Eigen::Vector3d::Zero());

  /**
   * @brief Compute field norm at sensor NED position.
   * @return  Vector whose x() == ||B||, y() == z() == 0 [nT].
   */
  Eigen::Vector3d makeMeasurement(const IDrone & drone) override;
};

}  // namespace msimu
