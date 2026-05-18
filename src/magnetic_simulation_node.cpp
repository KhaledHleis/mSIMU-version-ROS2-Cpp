#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sim_interfaces/msg/odometry_path.hpp>

#include <nlohmann/json.hpp>

#include "msimu_cpp/experiment.hpp"
#include "msimu_cpp/simu_objects/drone.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <string>

using std::placeholders::_1;
using OdometryPath = sim_interfaces::msg::OdometryPath;
using MagneticField = sensor_msgs::msg::MagneticField;

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Quaternion (x,y,z,w) → Euler ZYX (roll, pitch, yaw) in radians.
static void quatToRpy(double qx, double qy, double qz, double qw,
                      double & roll, double & pitch, double & yaw)
{
  // Roll (x-axis)
  double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  // Pitch (y-axis)
  double sinp = 2.0 * (qw * qy - qz * qx);
  if (std::abs(sinp) >= 1.0) {
    pitch = std::copysign(M_PI / 2.0, sinp);
  } else {
    pitch = std::asin(sinp);
  }

  // Yaw (z-axis)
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
    // ── Declare parameters (matching Test.yaml keys) ──────────────────────
    this->declare_parameter<std::string>("experiment", "{}");
    this->declare_parameter<std::string>("world",      "{}");
    this->declare_parameter<std::string>("cables",     "[]");
    this->declare_parameter<std::string>("drone",      "{}");
    this->declare_parameter<std::string>("sensors",    "[]");

    // ── Build config dict by parsing each JSON string ─────────────────────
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

    // ── Subscriber + Publisher ────────────────────────────────────────────
    sub_drone_path_ = this->create_subscription<OdometryPath>(
        "drone_path", 100,
        std::bind(&MagSimuNode::dronePathCallback, this, _1));

    pub_sensor_data_ = this->create_publisher<MagneticField>("sensor_data", 100);

    RCLCPP_INFO(this->get_logger(), "MagSimuNode started.");
    RCLCPP_INFO(this->get_logger(),
      "\n"
      "══════════════════════════════════════════════════════\n"
      "  Real-time plotting with rqt_plot\n"
      "  ──────────────────────────────────────────────────\n"
      "  Install (once):  sudo apt install ros-humble-rqt-plot\n"
      "\n"
      "  Run in a separate terminal:\n"
      "    ros2 run rqt_plot rqt_plot \\\n"
      "      /sensor_data/magnetic_field/x \\\n"
      "      /sensor_data/magnetic_field/y \\\n"
      "      /sensor_data/magnetic_field/z\n"
      "\n"
      "  Each component is published in Tesla (SI).\n"
      "  The topic carries the first sensor's last measurement.\n"
      "  For multi-sensor setups add more publishers or use\n"
      "  ros2 topic echo /sensor_data to inspect raw values.\n"
      "══════════════════════════════════════════════════════");
  }

private:
  // ── Callback ─────────────────────────────────────────────────────────────
  void dronePathCallback(const OdometryPath::SharedPtr msg)
  {
    const size_t N = msg->poses.size();
    RCLCPP_INFO(this->get_logger(),
                "Received drone path with %zu poses.", N);

    if (N == 0) return;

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

      path(static_cast<int>(i), 0) = pos.x;   // longitude
      path(static_cast<int>(i), 1) = pos.y;   // latitude
      path(static_cast<int>(i), 2) = pos.z;   // depth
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

    if (measurements.empty() || sensorNames.empty()) return;

    // ── Publish last step of first sensor as MagneticField ───────────────
    //    (nT → T: divide by 1e9 to comply with sensor_msgs convention)
    const auto & lastMeas = measurements[0].back();   // sensor 0, last step

    MagneticField mag_msg;
    mag_msg.header.stamp    = this->now();
    mag_msg.header.frame_id = "base_link";
    mag_msg.magnetic_field.x = lastMeas.x() * 1e-9;
    mag_msg.magnetic_field.y = lastMeas.y() * 1e-9;
    mag_msg.magnetic_field.z = lastMeas.z() * 1e-9;
    // covariance left at zero (unknown)

    pub_sensor_data_->publish(mag_msg);

    RCLCPP_DEBUG(this->get_logger(),
                 "Published MagneticField [%.4e, %.4e, %.4e] T",
                 mag_msg.magnetic_field.x,
                 mag_msg.magnetic_field.y,
                 mag_msg.magnetic_field.z);
  }

  // ── Members ───────────────────────────────────────────────────────────────
  std::unique_ptr<msimu::Experiment>             experiment_;
  rclcpp::Subscription<OdometryPath>::SharedPtr  sub_drone_path_;
  rclcpp::Publisher<MagneticField>::SharedPtr    pub_sensor_data_;
};

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MagSimuNode>());
  rclcpp::shutdown();
  return 0;
}
