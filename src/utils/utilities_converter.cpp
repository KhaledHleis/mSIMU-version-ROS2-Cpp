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
  const double lon0   = ref.x();
  const double lat0   = ref.y();
  const double depth0 = ref.z();

  const GeographicLib::TransverseMercator tm(
      GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f(),
      1.0   // scale factor k₀ = 1
  );

  // NOTE: TransverseMercator::Forward(lon0, lat, lon, x, y) takes the CENTRAL
  // MERIDIAN as its first argument, and returns a northing measured from the
  // equator. Passing lat0 there (as the original code did) both selected a
  // meridian ~53° away from the survey area and skipped the origin shift,
  // producing a frame that disagreed with the Python simulator / GeoFrame by
  // ~7.8e6 m in translation, ~18% in scale and ~45° in rotation.
  double x_east, y_north;
  tm.Forward(lon0, lld.y(), lld.x(), x_east, y_north);

  // Northing of the reference point on the same meridian == pyproj's "+lat_0"
  // false-northing offset. x_origin is identically 0 (lon == lon0) but is kept
  // explicit for clarity.
  double x_origin, y_origin;
  tm.Forward(lon0, lat0, lon0, x_origin, y_origin);

  // ENU → NED: North=y, East=x, Down=depth−ref_depth
  return Eigen::Vector3d(y_north - y_origin,
                         x_east  - x_origin,
                         lld.z() - depth0);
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
  const double lon0   = ref.x();
  const double lat0   = ref.y();
  const double depth0 = ref.z();

  const GeographicLib::TransverseMercator tm(
      GeographicLib::Constants::WGS84_a(),
      GeographicLib::Constants::WGS84_f(),
      1.0
  );

  // Re-apply the origin offset removed in lldToNed, then invert about the
  // correct central meridian.
  double x_origin, y_origin;
  tm.Forward(lon0, lat0, lon0, x_origin, y_origin);

  // NED → ENU: x_east = ned.y(), y_north = ned.x()
  const double x_east  = ned.y() + x_origin;
  const double y_north = ned.x() + y_origin;

  double lat_out, lon_out;
  tm.Reverse(lon0, x_east, y_north, lat_out, lon_out);

  const double depth_out = ned.z() + depth0;
  return Eigen::Vector3d(lon_out, lat_out, depth_out);
}

}  // namespace utils
}  // namespace msimu