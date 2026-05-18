#pragma once
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <cstdint>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "msimu_cpp/interfaces/i_world.hpp"
#include "msimu_cpp/interfaces/i_drone.hpp"
#include "msimu_cpp/simu_objects/world.hpp"
#include "msimu_cpp/simu_objects/drone.hpp"
#include "msimu_cpp/simu_objects/clock.hpp"

namespace msimu {

/**
 * @brief Top-level simulation orchestrator.
 *
 * Owns a World and a Drone.  Accepts a path (sequence of poses + timestamps)
 * and returns per-step sensor measurements.
 */
class Experiment {
public:
  /**
   * @param config  Parsed JSON configuration (same structure as Test.yaml params).
   */
  explicit Experiment(const nlohmann::json & config);

  // ── Single-step API ──────────────────────────────────────────────────────

  /**
   * @brief Advance simulation by one pose.
   * @param inputPoint  [lon, lat, depth, roll, pitch, yaw]
   * @param timestamp   Absolute time [ns].
   */
  void update(const Eigen::Matrix<double, 1, 6> & inputPoint, int64_t timestamp);

  /**
   * @brief Return {sensor_name → measurement_vector} for the current state.
   */
  std::map<std::string, Eigen::Vector3d> getMeasurements() const;

  // ── Batch API ────────────────────────────────────────────────────────────

  /**
   * @brief Run update + getMeasurements for every row in @p inputPath.
   *
   * @param inputPath    Nx6 matrix.  Each row: [lon,lat,depth,roll,pitch,yaw].
   * @param timeArray    N timestamps [ns].
   * @return             (M×N×3 tensor as vector<vector<Vector3d>>, sensor_names)
   *                     Outer index = sensor, inner index = time step.
   */
  std::pair<std::vector<std::vector<Eigen::Vector3d>>, std::vector<std::string>>
  batchMeasurementsAndUpdates(
      const Eigen::MatrixXd & inputPath,
      const std::vector<int64_t> & timeArray);

  std::string               name;
  std::shared_ptr<IWorld>   world;
  std::shared_ptr<IDrone>   drone;

private:
  int64_t lastTimestamp_{0};
};

}  // namespace msimu
