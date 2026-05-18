#include "msimu_cpp/simu_objects/target.hpp"
#include <stdexcept>
#include <cmath>

namespace msimu {

// ─────────────────────────────────────────────────────────────────────────────
// Dipole
// ─────────────────────────────────────────────────────────────────────────────

Dipole::Dipole(std::string name_,
               const Eigen::Vector3d & centerNed,
               const Eigen::Vector3d & moment)
: name(std::move(name_)), centerPoint(centerNed), dipoleMoment(moment)
{}

Eigen::Vector3d Dipole::calculateFieldAtPosition(
    const Eigen::Vector3d & position) const
{
  Eigen::Vector3d R = position - centerPoint;
  double r = R.norm();

  if (r == 0.0) {
    throw std::runtime_error("Dipole::calculateFieldAtPosition – "
                             "field is undefined at the dipole centre.");
  }

  Eigen::Vector3d Rhat = R / r;
  double r3 = r * r * r;

  // B = (3 (m·R̂) R̂ − m) / r³
  return (3.0 * dipoleMoment.dot(Rhat) * Rhat - dipoleMoment) / r3;
}

// ─────────────────────────────────────────────────────────────────────────────
// Cable  (Biot–Savart for a finite straight wire)
// ─────────────────────────────────────────────────────────────────────────────

Cable::Cable(std::string name_,
             const Eigen::Vector3d & start,
             const Eigen::Vector3d & end,
             double current_,
             double freq)
: name(std::move(name_)), startPoint(start), endPoint(end),
  current(current_), currentFreq(freq)
{}

Eigen::Vector3d Cable::calculateFieldAtPosition(
    const Eigen::Vector3d & position) const
{
  Eigen::Vector3d R1 = position - startPoint;
  Eigen::Vector3d R2 = position - endPoint;
  Eigen::Vector3d L  = endPoint - startPoint;

  double r1 = R1.norm();
  double r2 = R2.norm();

  Eigen::Vector3d cross = R1.cross(R2);
  double crossNormSq = cross.squaredNorm();

  if (crossNormSq == 0.0) {
    throw std::runtime_error("Cable::calculateFieldAtPosition – "
                             "field is undefined on the cable axis.");
  }

  double term = (R1.dot(L) / r1) - (R2.dot(L) / r2);

  // μ₀/(4π) = 100 nT·m/A  (output in nanoTesla)
  constexpr double mu0_over_4pi = 100.0;

  return mu0_over_4pi * current * cross / crossNormSq * term;
}

}  // namespace msimu
