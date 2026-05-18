#pragma once
#include <memory>
#include <tuple>
#include <nlohmann/json.hpp>
#include "msimu_cpp/simu_objects/world.hpp"
#include "msimu_cpp/simu_objects/drone.hpp"

namespace msimu {
namespace utils {

/**
 * @brief Build a World + Drone pair from the parsed JSON configuration.
 *
 * Mirrors Python's  initialise_ALL(config_object).
 *
 * @param config  Root JSON object containing keys:
 *                "experiment", "world", "cables", "drone", "sensors".
 * @return        {world, drone}
 */
std::tuple<std::shared_ptr<World>, std::shared_ptr<Drone>>
initialiseAll(const nlohmann::json & config);

}  // namespace utils
}  // namespace msimu
