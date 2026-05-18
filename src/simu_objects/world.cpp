#include "msimu_cpp/simu_objects/world.hpp"

namespace msimu {

World::World(std::string name_,
             std::vector<std::shared_ptr<ITarget>> targets,
             int simRadius,
             const Eigen::Vector3d & regionalField,
             const Eigen::Vector3d & refLLD)
: name(std::move(name_)), targetArray(std::move(targets))
{
  simulationRadius      = simRadius;
  regionalMagneticField = regionalField;
  referencePoint        = refLLD;
}

Eigen::Vector3d World::calculateEntireFieldAtPosition(
    const Eigen::Vector3d & positionNed) const
{
  Eigen::Vector3d B = regionalMagneticField;
  for (const auto & target : targetArray) {
    B += target->calculateFieldAtPosition(positionNed);
  }
  return B;
}

}  // namespace msimu
