#pragma once
#include <string>
#include <Eigen/Dense>
#include "msimu_cpp/interfaces/i_target.hpp"

namespace msimu {

// ─────────────────────────────────────────────────────────────────────────────
// Dipole
// ─────────────────────────────────────────────────────────────────────────────

/**
 * @brief Magnetic dipole source.
 *
 * Field formula (SI / nT-scaled):
 *   B = (3 (m·R̂) R̂ − m) / r³
 */
class Dipole : public ITarget {
public:
  Dipole(std::string name,
         const Eigen::Vector3d & centerNed,
         const Eigen::Vector3d & dipoleMoment);

  Eigen::Vector3d calculateFieldAtPosition(
      const Eigen::Vector3d & position) const override;

  std::string     name;
  Eigen::Vector3d centerPoint;    ///< NED [m]
  Eigen::Vector3d dipoleMoment;   ///< [A·m²]
};

// ─────────────────────────────────────────────────────────────────────────────
// Cable
// ─────────────────────────────────────────────────────────────────────────────

/**
 * @brief Finite straight wire carrying a DC current (Biot–Savart).
 *
 * Output in nanoTesla (μ₀/4π = 100 nT·m/A).
 */
class Cable : public ITarget {
public:
  Cable(std::string name,
        const Eigen::Vector3d & startNed,
        const Eigen::Vector3d & endNed,
        double current,
        double currentFreq = 0.0);

  Eigen::Vector3d calculateFieldAtPosition(
      const Eigen::Vector3d & position) const override;

  std::string     name;
  Eigen::Vector3d startPoint;   ///< NED [m]
  Eigen::Vector3d endPoint;     ///< NED [m]
  double          current;      ///< [A]
  double          currentFreq;  ///< [Hz] – reserved for AC extension
};

}  // namespace msimu
