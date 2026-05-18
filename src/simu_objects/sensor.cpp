#include "msimu_cpp/simu_objects/sensor.hpp"
#include "msimu_cpp/simu_objects/world.hpp"   // IWorld via Drone
#include "msimu_cpp/simu_objects/drone.hpp"
#include "msimu_cpp/utils/utilities_converter.hpp"

namespace msimu {

// ─────────────────────────────────────────────────────────────────────────────
// Fluxgate
// ─────────────────────────────────────────────────────────────────────────────

Fluxgate::Fluxgate(std::string n, const Eigen::Vector3d & relPos)
{
  name             = std::move(n);
  relativePosition = relPos;
}

Eigen::Vector3d Fluxgate::makeMeasurement(const IDrone & drone)
{
  // 1. Compute absolute NED position of the sensor
  Eigen::Vector3d sensorNed = utils::bodyToNed(
      drone.currentPosition,
      drone.currentRotation.x(),   // roll
      drone.currentRotation.y(),   // pitch
      drone.currentRotation.z(),   // yaw
      relativePosition
  );

  // 2. Get field in NED at that position
  // We need the world; cast safely (Drone holds shared_ptr<IWorld>)
  const auto & d = static_cast<const Drone &>(drone);
  Eigen::Vector3d fieldNed = d.world->calculateEntireFieldAtPosition(sensorNed);

  // 3. Rotate field from NED to body frame
  Eigen::Vector3d fieldBody = utils::nedToBody(
      fieldNed,
      drone.currentRotation.x(),
      drone.currentRotation.y(),
      drone.currentRotation.z()
  );

  measurement = fieldBody;
  return fieldBody;
}

// ─────────────────────────────────────────────────────────────────────────────
// Scalar
// ─────────────────────────────────────────────────────────────────────────────

Scalar::Scalar(std::string n, const Eigen::Vector3d & relPos)
{
  name             = std::move(n);
  relativePosition = relPos;
}

Eigen::Vector3d Scalar::makeMeasurement(const IDrone & drone)
{
  Eigen::Vector3d sensorNed = utils::bodyToNed(
      drone.currentPosition,
      drone.currentRotation.x(),
      drone.currentRotation.y(),
      drone.currentRotation.z(),
      relativePosition
  );

  const auto & d = static_cast<const Drone &>(drone);
  Eigen::Vector3d fieldNed = d.world->calculateEntireFieldAtPosition(sensorNed);

  Eigen::Vector3d fieldBody = utils::nedToBody(
      fieldNed,
      drone.currentRotation.x(),
      drone.currentRotation.y(),
      drone.currentRotation.z()
  );

  double norm = fieldBody.norm();
  measurement = Eigen::Vector3d(norm, 0.0, 0.0);
  return measurement;
}

}  // namespace msimu
