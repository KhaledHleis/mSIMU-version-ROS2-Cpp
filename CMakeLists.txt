cmake_minimum_required(VERSION 3.8)
project(msimu_cpp)

# ── Compiler flags ──────────────────────────────────────────────────────────
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sim_interfaces REQUIRED)         # custom OdometryPath msg
find_package(Eigen3 REQUIRED NO_MODULE)
# GeographicLib: Ubuntu ships a Find module, not a config file.
# Try config mode first, fall back to pkg-config / manual detection.
find_package(GeographicLib QUIET)
if(NOT GeographicLib_FOUND)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GeographicLib REQUIRED geographiclib)
  # Normalise to the imported-target name used below
  if(NOT TARGET GeographicLib::GeographicLib)
    add_library(GeographicLib::GeographicLib INTERFACE IMPORTED)
    target_include_directories(GeographicLib::GeographicLib INTERFACE
      ${GeographicLib_INCLUDE_DIRS})
    target_link_libraries(GeographicLib::GeographicLib INTERFACE
      ${GeographicLib_LIBRARIES})
    target_compile_options(GeographicLib::GeographicLib INTERFACE
      ${GeographicLib_CFLAGS_OTHER})
  endif()
endif()

# nlohmann/json – try CONFIG first, fall back to find_path
find_package(nlohmann_json QUIET)
if(NOT nlohmann_json_FOUND)
  find_path(NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp
    HINTS /usr/include /usr/local/include)
  if(NOT NLOHMANN_JSON_INCLUDE_DIR)
    message(FATAL_ERROR "nlohmann/json not found. Install: sudo apt install nlohmann-json3-dev")
  endif()
  add_library(nlohmann_json INTERFACE)
  target_include_directories(nlohmann_json INTERFACE ${NLOHMANN_JSON_INCLUDE_DIR})
endif()

# ── Source files ──────────────────────────────────────────────────────────────
set(SIM_CORE_SOURCES
  src/metaclasses/string_convertible.cpp
  src/simu_objects/clock.cpp
  src/simu_objects/target.cpp
  src/simu_objects/sensor.cpp
  src/simu_objects/world.cpp
  src/simu_objects/drone.cpp
  src/utils/utilities_converter.cpp
  src/utils/utilities_initialiser.cpp
  src/experiment.cpp
)

# ── Library: sim_core ─────────────────────────────────────────────────────────
add_library(sim_core STATIC ${SIM_CORE_SOURCES})

target_include_directories(sim_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_core
  Eigen3::Eigen
  GeographicLib::GeographicLib
)

if(TARGET nlohmann_json::nlohmann_json)
  target_link_libraries(sim_core nlohmann_json::nlohmann_json)
else()
  target_link_libraries(sim_core nlohmann_json)
endif()

ament_target_dependencies(sim_core rclcpp)

# ── Executable: mag_simu_node ─────────────────────────────────────────────────
add_executable(mag_simu_node src/magnetic_simulation_node.cpp)

target_include_directories(mag_simu_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(mag_simu_node sim_core)

ament_target_dependencies(mag_simu_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  sim_interfaces
)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS mag_simu_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ── Lint ──────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()