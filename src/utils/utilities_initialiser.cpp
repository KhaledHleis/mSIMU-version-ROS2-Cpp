#include "msimu_cpp/utils/utilities_initialiser.hpp"
#include "msimu_cpp/utils/utilities_converter.hpp"
#include "msimu_cpp/simu_objects/target.hpp"
#include "msimu_cpp/simu_objects/sensor.hpp"

#include <stdexcept>
#include <iostream>

namespace msimu {
namespace utils {

// ─────────────────────────────────────────────────────────────────────────────
// Private helpers
// ─────────────────────────────────────────────────────────────────────────────

static std::vector<std::shared_ptr<ITarget>>
initialiseTargets(const nlohmann::json & config,
                  const Eigen::Vector3d & refLLD)
{
  std::vector<std::shared_ptr<ITarget>> targets;

  // Cables
  if (config.contains("cables")) {
    for (const auto & obj : config.at("cables")) {
      std::string name = obj.at("name");
      double sLon = obj.at("starting_longitude");
      double sLat = obj.at("starting_latitude");
      double sDep = obj.at("starting_depth");
      double eLon = obj.at("ending_longitude");
      double eLat = obj.at("ending_latitude");
      double eDep = obj.at("ending_depth");
      double I    = obj.at("current");
      double freq = obj.value("current_frequency", 0.0);

      Eigen::Vector3d startNed = lldToNed({sLon, sLat, sDep}, refLLD);
      Eigen::Vector3d endNed   = lldToNed({eLon, eLat, eDep}, refLLD);

      std::cout << "<<< Initialising cable '" << name
                << "' start_ned=" << startNed.transpose()
                << "  end_ned=" << endNed.transpose() << " >>>\n";

      targets.push_back(
          std::make_shared<Cable>(name, startNed, endNed, I, freq));
    }
  }

  // Dipoles
  if (config.contains("dipoles")) {
    for (const auto & obj : config.at("dipoles")) {
      std::string name  = obj.at("name");
      double cLon       = obj.at("center_longitude");
      double cLat       = obj.at("center_latitude");
      double cDep       = obj.at("center_depth");
      std::vector<double> m = obj.at("dipole_moment");

      Eigen::Vector3d centerNed = lldToNed({cLon, cLat, cDep}, refLLD);
      Eigen::Vector3d moment(m[0], m[1], m[2]);

      targets.push_back(
          std::make_shared<Dipole>(name, centerNed, moment));
    }
  }

  return targets;
}

static std::vector<std::shared_ptr<ISensor>>
initialiseSensors(const nlohmann::json & config)
{
  std::vector<std::shared_ptr<ISensor>> sensors;

  for (const auto & s : config.at("sensors")) {
    std::string name = s.at("name");
    std::string type = s.at("type");
    std::vector<double> rp = s.at("relative_position");
    Eigen::Vector3d relPos(rp[0], rp[1], rp[2]);

    if (type == "Fluxgate") {
      sensors.push_back(std::make_shared<Fluxgate>(name, relPos));
    } else if (type == "Scalar") {
      sensors.push_back(std::make_shared<Scalar>(name, relPos));
    } else {
      throw std::invalid_argument(
          "initialiseSensors: unknown sensor type '" + type + "'");
    }
  }

  return sensors;
}

static std::shared_ptr<World>
initialiseWorld(const nlohmann::json & config)
{
  const auto & cw = config.at("world");
  std::string name = cw.at("name");

  double refLon  = cw.at("reference_longitude");
  double refLat  = cw.at("reference_latitude");
  double refDep  = cw.at("reference_depth");
  int    radius  = cw.at("simulation_radius");

  std::vector<double> rf = cw.at("regional_magnetic_field");
  Eigen::Vector3d regionalField(rf[0], rf[1], rf[2]);
  Eigen::Vector3d refLLD(refLon, refLat, refDep);

  auto targets = initialiseTargets(config, refLLD);

  return std::make_shared<World>(name, std::move(targets),
                                  radius, regionalField, refLLD);
}

// ─────────────────────────────────────────────────────────────────────────────
// Public
// ─────────────────────────────────────────────────────────────────────────────

std::tuple<std::shared_ptr<World>, std::shared_ptr<Drone>>
initialiseAll(const nlohmann::json & config)
{
  if (!config.contains("sensors")) {
    throw std::invalid_argument("initialiseAll: config must contain 'sensors'.");
  }

  auto world   = initialiseWorld(config);
  auto sensors = initialiseSensors(config);

  std::string droneName = config.at("drone").at("name");
  auto drone = std::make_shared<Drone>(droneName, std::move(sensors), world);

  return {world, drone};
}

}  // namespace utils
}  // namespace msimu
