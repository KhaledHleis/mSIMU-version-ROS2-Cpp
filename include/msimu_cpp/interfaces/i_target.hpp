#pragma once
#include <Eigen/Dense>

namespace msimu {

/**
 * @brief Abstract interface for any magnetic source (Cable, Dipole, …).
 */
class ITarget {
public:
  virtual ~ITarget() = default;

  /**
   * @brief Compute the magnetic field vector (nT) at a given NED position.
   * @param position  Absolute sensor position in NED frame, shape (3,).
   * @return          Field vector [Bx, By, Bz] in nT, NED frame.
   */
  virtual Eigen::Vector3d calculateFieldAtPosition(
      const Eigen::Vector3d & position) const = 0;
};

}  // namespace msimu
