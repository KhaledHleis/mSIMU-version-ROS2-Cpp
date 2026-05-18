#pragma once
#include <string>
#include <vector>
#include <memory>
#include <Eigen/Dense>
#include "msimu_cpp/interfaces/i_drone.hpp"
#include "msimu_cpp/interfaces/i_sensor.hpp"
#include "msimu_cpp/interfaces/i_world.hpp"

namespace msimu {

class Drone : public IDrone {
public:
  Drone(std::string name,
        std::vector<std::shared_ptr<ISensor>> sensors,
        std::shared_ptr<IWorld> world);

  void updateCurrentData() override;

  /**
   * @param lon       Longitude [deg]
   * @param lat       Latitude  [deg]
   * @param rotation  [roll, pitch, yaw] in radians
   * @param depth     Depth [m], positive down
   */
  void updatePosition(double lon, double lat,
                      const Eigen::Vector3d & rotation,
                      double depth) override;

  std::vector<std::shared_ptr<ISensor>> sensorArray;
  std::shared_ptr<IWorld>               world;
};

}  // namespace msimu
