#include "msimu_cpp/simu_objects/drone.hpp"
#include "msimu_cpp/utils/utilities_converter.hpp"

namespace msimu {

Drone::Drone(std::string n,
             std::vector<std::shared_ptr<ISensor>> sensors,
             std::shared_ptr<IWorld> w)
: world(std::move(w))
{
  name        = std::move(n);
  sensorArray = std::move(sensors);
  currentPosition = Eigen::Vector3d::Zero();
  currentRotation = Eigen::Vector3d::Zero();
}

void Drone::updateCurrentData()
{
  for (auto & sensor : sensorArray) {
    sensor->makeMeasurement(*this);
  }
}

void Drone::updatePosition(double lon, double lat,
                            const Eigen::Vector3d & rotation,
                            double depth)
{
  currentRotation = rotation;

  Eigen::Vector3d lld(lon, lat, depth);
  currentPosition = utils::lldToNed(lld, world->referencePoint);
}

}  // namespace msimu
