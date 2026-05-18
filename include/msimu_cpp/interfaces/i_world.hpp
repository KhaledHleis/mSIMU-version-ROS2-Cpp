#pragma once
#include <vector>
#include <memory>
#include <Eigen/Dense>
#include "msimu_cpp/interfaces/i_target.hpp"

namespace msimu {

/**
 * @brief Abstract interface for the simulation world.
 */
class IWorld {
public:
  virtual ~IWorld() = default;

  Eigen::Vector3d referencePoint;        ///< [lon, lat, depth]
  int             simulationRadius{50};
  Eigen::Vector3d regionalMagneticField; ///< Background field in NED [nT]

  /**
   * @brief Sum of background field + all target contributions at @p position.
   */
  virtual Eigen::Vector3d calculateEntireFieldAtPosition(
      const Eigen::Vector3d & position) const = 0;
};

}  // namespace msimu
