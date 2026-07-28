// =============================================================================
//  msimu_cpp/src/magnetic_simulation_node.cpp   —   PATCHED
//
//  Changes vs. the original file (see global README, "Known issues"):
//    [B1] Publishes sim_interfaces/SensorMeasurements instead of
//         sensor_msgs/MagneticField, so cable_survey's localization_node can
//         actually subscribe to `sensor_data`.
//    [B2] Publishes the FULL per-leg batch for EVERY sensor, not just the last
//         sample of sensor 0. The detector needs the whole segment.
//    [B3] Keeps the field in nanotesla (no 1e-9 scaling). The detector's
//         regional_down / regional_norm / min_amplitude_nt gates are all in nT.
//    [B4] Mirrors the incoming path header onto the outgoing message. The
//         localization node pairs poses with measurements by header stamp; a
//         fresh now() stamp makes them un-pairable.
// =============================================================================

#include <rclcpp/rclcpp.hpp>
#include <sim_interfaces/msg/odometry_path.hpp>
#include <sim_interfaces/msg/sensor_measurements.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>

#include <nlohmann/json.hpp>

#include "msimu_cpp/experiment.hpp"
#include "msimu_cpp/simu_objects/drone.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <string>

using std::placeholders::_1;
using OdometryPath       = sim_interfaces::msg::OdometryPath;
using SensorMeasurements = sim_interfaces::msg::SensorMeasurements;
using MagneticField      = sensor_msgs::msg::MagneticField;

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Quaternion (x,y,z,w) → Euler ZYX (roll, pitch, yaw) in radians.
static void quatToRpy(double qx, double qy, double qz, double qw,
                      double & roll, double & pitch, double & yaw)
{
  double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  double sinp = 2.0 * (qw * qy - qz * qx);
  if (std::abs(sinp) >= 1.0) {
    pitch = std::copysign(M_PI / 2.0, sinp);
  } else {
    pitch = std::asin(sinp);
  }

  double siny_cosp = 2.0 * (qw * qz + qx * qy);
  double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

// ─────────────────────────────────────────────────────────────────────────────
// Node
// ─────────────────────────────────────────────────────────────────────────────

class MagSimuNode : public rclcpp::Node
{
public:
  MagSimuNode()
  : Node("mag_simu_node")
  {
    this->declare_parameter<std::string>("experiment", "{}");
    this->declare_parameter<std::string>("world",      "{}");
    this->declare_parameter<std::string>("cables",     "[]");
    this->declare_parameter<std::string>("drone",      "{}");
    this->declare_parameter<std::string>("sensors",    "[]");

    nlohmann::json config;
    try {
      config["experiment"] =
          nlohmann::json::parse(this->get_parameter("experiment").as_string());
      config["world"] =
          nlohmann::json::parse(this->get_parameter("world").as_string());
      config["cables"] =
          nlohmann::json::parse(this->get_parameter("cables").as_string());
      config["drone"] =
          nlohmann::json::parse(this->get_parameter("drone").as_string());
      config["sensors"] =
          nlohmann::json::parse(this->get_parameter("sensors").as_string());
    } catch (const nlohmann::json::parse_error & e) {
      RCLCPP_FATAL(this->get_logger(),
                   "JSON parse error in parameters: %s", e.what());
      throw;
    }

    experiment_ = std::make_unique<msimu::Experiment>(config);
    RCLCPP_INFO(this->get_logger(),
                "Experiment '%s' initialised.", experiment_->name.c_str());

    sub_drone_path_ = this->create_subscription<OdometryPath>(
        "drone_path", 100,
        std::bind(&MagSimuNode::dronePathCallback, this, _1));

    // [B1] structured, per-sensor, whole-segment table
    pub_sensor_data_ =
        this->create_publisher<SensorMeasurements>("sensor_data", 100);

    RCLCPP_INFO(this->get_logger(),
      "MagSimuNode started. Publishing sim_interfaces/SensorMeasurements "
      "on 'sensor_data' (nanotesla, body frame, one message per sensor "
      "per received path segment).");
  }

private:
  void dronePathCallback(const OdometryPath::SharedPtr msg)
  {
    const size_t N = msg->poses.size();
    if (N == 0) {
      RCLCPP_WARN(this->get_logger(), "Received an empty drone path; ignoring.");
      return;
    }

    const auto t_start = this->now();

    // ── Unpack poses into Nx6 matrix ─────────────────────────────────────
    Eigen::MatrixXd path(static_cast<int>(N), 6);
    std::vector<int64_t> times;
    times.reserve(N);

    for (size_t i = 0; i < N; ++i) {
      const auto & odom = msg->poses[i];
      const auto & pos  = odom.pose.pose.position;
      const auto & ori  = odom.pose.pose.orientation;

      double roll, pitch, yaw;
      quatToRpy(ori.x, ori.y, ori.z, ori.w, roll, pitch, yaw);

      path(static_cast<int>(i), 0) = pos.x;   // longitude  [deg]
      path(static_cast<int>(i), 1) = pos.y;   // latitude   [deg]
      path(static_cast<int>(i), 2) = pos.z;   // depth      [m, +down]
      path(static_cast<int>(i), 3) = roll;
      path(static_cast<int>(i), 4) = pitch;
      path(static_cast<int>(i), 5) = yaw;

      int64_t t = static_cast<int64_t>(odom.header.stamp.sec) * 1'000'000'000LL
                + static_cast<int64_t>(odom.header.stamp.nanosec);
      times.push_back(t);
    }

    // ── Run batch simulation ──────────────────────────────────────────────
    auto [measurements, sensorNames] =
        experiment_->batchMeasurementsAndUpdates(path, times);

    if (measurements.empty() || sensorNames.empty()) {
      RCLCPP_WARN(this->get_logger(), "Simulation produced no measurements.");
      return;
    }

    // ── [B2] Publish the whole segment, for every sensor ──────────────────
    for (size_t s = 0; s < sensorNames.size(); ++s) {
      if (measurements[s].size() != N) {
        RCLCPP_ERROR(this->get_logger(),
                     "Sensor '%s' returned %zu samples for %zu poses; skipping.",
                     sensorNames[s].c_str(), measurements[s].size(), N);
        continue;
      }

      SensorMeasurements out;
      out.header      = msg->header;          // [B4] mirror the path stamp
      out.sensor_name = sensorNames[s];
      out.magnetic_field.resize(N);

      for (size_t k = 0; k < N; ++k) {
        MagneticField & mf = out.magnetic_field[k];
        mf.header.stamp.sec =
            static_cast<int32_t>(times[k] / 1'000'000'000LL);
        mf.header.stamp.nanosec =
            static_cast<uint32_t>(times[k] % 1'000'000'000LL);
        mf.header.frame_id = sensorNames[s];

        // [B3] nanotesla, exactly as the engine produces it. Downstream
        // detection thresholds are expressed in nT.
        mf.magnetic_field.x = measurements[s][k].x();
        mf.magnetic_field.y = measurements[s][k].y();
        mf.magnetic_field.z = measurements[s][k].z();
      }

      pub_sensor_data_->publish(out);
    }

    const double ms = (this->now() - t_start).nanoseconds() / 1e6;
    RCLCPP_INFO(this->get_logger(),
                "Segment: %zu poses x %zu sensors simulated in %.2f ms.",
                N, sensorNames.size(), ms);
  }

  std::unique_ptr<msimu::Experiment>                  experiment_;
  rclcpp::Subscription<OdometryPath>::SharedPtr       sub_drone_path_;
  rclcpp::Publisher<SensorMeasurements>::SharedPtr    pub_sensor_data_;
};

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MagSimuNode>());
  rclcpp::shutdown();
  return 0;
}