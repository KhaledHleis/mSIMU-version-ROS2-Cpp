#include "msimu_cpp/utils/utilities_converter.hpp"

// GeographicLib Transverse Mercator projection
#include <GeographicLib/TransverseMercator.hpp>
#include <GeographicLib/Constants.hpp>

#include <cmath>
#include <stdexcept>

namespace msimu {
namespace utils {

// ─────────────────────────────────────────────────────────────────────────────
// Rotation helpers
// ─────────────────────────────────────────────────────────────────────────────

/**
 * @brief R_body_to_NED  =  R_yaw^T * R_pitch^T * R_roll^T
 *        (transpose of NED-to-body, matching Python's body_to_ned)
 */
static Eigen::Matrix3d makeRBodyToNed(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll),  sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw),   sy = std::sin(yaw);

  Eigen::Matrix3d R;
  R <<  cp*cy,            sr*sp*cy - cr*sy,  cr*sp*cy + sr*sy,
        cp*sy,            sr*sp*sy + cr*cy,  cr*sp*sy - sr*cy,
       -sp,               sr*cp,             cr*cp;
  return R;
}

/**
 * @brief R_NED_to_body  =  R_roll * R_pitch * R_yaw
 *        (matching Python's ned_to_body)
 */
static Eigen::Matrix3d makeRNedToBody(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll),  sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw),   sy = std::sin(yaw);

  Eigen::Matrix3d R;
  R <<  cp*cy,           cp*sy,          -sp,
        sr*sp*cy-cr*sy,  sr*sp*sy+cr*cy,  sr*cp,
        cr*sp*cy+sr*sy,  cr*sp*sy-sr*cy,  cr*cp;
  return R;
}

// ─────────────────────────────────────────────────────────────────────────────

Eigen::Vector3d bodyToNed(const Eigen::Vector3d & parentAbsNed,
                           double roll, double pitch, double yaw,
                           const Eigen::Vector3d & relBody)
{
  return parentAbsNed + makeRBodyToNed(roll, pitch, yaw) * relBody;
}

Eigen::Vector3d nedToBody(const Eigen::Vector3d & vectorNed,
                           double roll, double pitch, double yaw)
{
  return makeRNedToBody(roll, pitch, yaw) * vectorNed;
}

// ─────────────────────────────────────────────────────────────────────────────
// Geodetic ↔ NED  via GeographicLib TransverseMercator
// ─────────────────────────────────────────────────────────────────────────────

/**
 * Build a local Transverse Mercator projection centred at (lon0, lat0).
 * GeographicLib's TM gives (x=East, y=North) in metres.
 * We then swap to NED convention: NED = [y, x, depth−ref_depth].
 */
Eigen::Vector3d lldToNed(const Eigen::Vector3d & lld,
                          const Eigen::Vector3d & ref)
{
  const double lat0   = ref.y();
  const double depth0 = ref.z();

  const GeographicLib::TransverseMercator tm(
      GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f(),
      1.0   // scale factor k₀ = 1
  );

  double x_east, y_north;   // TM output
  tm.Forward(lat0,                 // central latitude
             lld.y(), lld.x(),     // point lat, lon
             x_east, y_north);

  // ENU → NED: North=y, East=x, Down=depth−ref_depth
  return Eigen::Vector3d(y_north, x_east, lld.z() - depth0);
}

Eigen::MatrixX3d lldToNedBatch(const Eigen::MatrixX3d & lld,
                                const Eigen::Vector3d & ref)
{
  const int N = static_cast<int>(lld.rows());
  Eigen::MatrixX3d result(N, 3);
  for (int i = 0; i < N; ++i) {
    result.row(i) = lldToNed(lld.row(i), ref);
  }
  return result;
}

Eigen::Vector3d nedToLld(const Eigen::Vector3d & ned,
                          const Eigen::Vector3d & ref)
{
  const double lat0   = ref.y();
  const double depth0 = ref.z();

  // NED → ENU: x_east = ned.y(), y_north = ned.x()
  const double x_east  = ned.y();
  const double y_north = ned.x();

  const GeographicLib::TransverseMercator tm(
      GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f(),
      1.0
  );

  double lat_out, lon_out;
  tm.Reverse(lat0, x_east, y_north, lat_out, lon_out);

  const double depth_out = ned.z() + depth0;
  return Eigen::Vector3d(lon_out, lat_out, depth_out);
}

}  // namespace utils
}  // namespace msimu