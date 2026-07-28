#include "msimu_cpp/experiment.hpp"
#include <algorithm>
#include "msimu_cpp/utils/utilities_initialiser.hpp"

namespace msimu {

Experiment::Experiment(const nlohmann::json & config)
{
  name = config.at("experiment").at("name");
  auto [w, d] = utils::initialiseAll(config);
  world = w;
  drone = d;
}

void Experiment::update(const Eigen::Matrix<double, 1, 6> & pt, int64_t timestamp)
{
  auto & clk = Clock::instance();
  clk.setDeltaT(timestamp - lastTimestamp_);

  double lon   = pt(0, 0);
  double lat   = pt(0, 1);
  double depth = pt(0, 2);
  double roll  = pt(0, 3);
  double pitch = pt(0, 4);
  double yaw   = pt(0, 5);

  drone->updatePosition(lon, lat, Eigen::Vector3d(roll, pitch, yaw), depth);
  drone->updateCurrentData();

  clk.setTime(timestamp);
  lastTimestamp_ = timestamp;
}

std::map<std::string, Eigen::Vector3d> Experiment::getMeasurements() const
{
  std::map<std::string, Eigen::Vector3d> result;
  // Safe cast – we own the Drone
  const auto & d = static_cast<const Drone &>(*drone);
  for (const auto & sensor : d.sensorArray) {
    result[sensor->name] = sensor->measurement;
  }
  return result;
}

std::pair<std::vector<std::vector<Eigen::Vector3d>>, std::vector<std::string>>
Experiment::batchMeasurementsAndUpdates(
    const Eigen::MatrixXd & inputPath,
    const std::vector<int64_t> & timeArray)
{
  const int N = static_cast<int>(inputPath.rows());

  // Collect per-step measurements as vector of maps
  std::vector<std::map<std::string, Eigen::Vector3d>> steps;
  steps.reserve(N);

  for (int i = 0; i < N; ++i) {
    Eigen::Matrix<double, 1, 6> row = inputPath.row(i);
    update(row, timeArray[static_cast<size_t>(i)]);
    steps.push_back(getMeasurements());
  }

  if (steps.empty()) {
    return {{}, {}};
  }

  // Collect sensor names (sorted, same as Python's sorted({...}))
  std::vector<std::string> sensorNames;
  for (const auto & kv : steps.front()) {
    sensorNames.push_back(kv.first);
  }
  std::sort(sensorNames.begin(), sensorNames.end());

  // Build result[sensor_idx][time_step] = Vector3d
  const int M = static_cast<int>(sensorNames.size());
  std::vector<std::vector<Eigen::Vector3d>> result(
      M, std::vector<Eigen::Vector3d>(N));

  for (int t = 0; t < N; ++t) {
    for (int s = 0; s < M; ++s) {
      result[static_cast<size_t>(s)][static_cast<size_t>(t)] =
          steps[static_cast<size_t>(t)].at(sensorNames[static_cast<size_t>(s)]);
    }
  }

  return {result, sensorNames};
}

}  // namespace msimu
