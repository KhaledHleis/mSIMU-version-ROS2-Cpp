#pragma once
#include <string>
#include <vector>
#include <memory>
#include <Eigen/Dense>
#include "msimu_cpp/interfaces/i_world.hpp"
#include "msimu_cpp/interfaces/i_target.hpp"

namespace msimu {

class World : public IWorld {
public:
  World(std::string name,
        std::vector<std::shared_ptr<ITarget>> targets,
        int simulationRadius,
        const Eigen::Vector3d & regionalField,
        const Eigen::Vector3d & referencePointLLD);

  Eigen::Vector3d calculateEntireFieldAtPosition(
      const Eigen::Vector3d & positionNed) const override;

  std::string name;
  std::vector<std::shared_ptr<ITarget>> targetArray;
};

}  // namespace msimu
