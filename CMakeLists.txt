cmake_minimum_required(VERSION 3.21)
project(flight_model VERSION 0.1.0 LANGUAGES C CXX)

option(FM_BUILD_FLECS_MODULE "Build the Flecs adapter module" ON)
option(FM_BUILD_QT "Build the Qt widgets (fm::qt) when Qt is available" ON)
# Fetching is only allowed for standalone builds: inside a game the module must use the
# game's Flecs (FM_FLECS_TARGET), never a private copy.
option(FM_FETCH_FLECS "Fetch Flecs when no flecs target or package is available"
       ${PROJECT_IS_TOP_LEVEL})
option(FM_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(FM_BUILD_EXAMPLES "Build the examples" ${PROJECT_IS_TOP_LEVEL})
set(FM_FLECS_TAG "v4.2.0" CACHE STRING "Flecs git tag fetched when FM_FETCH_FLECS is ON")

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 23)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
  set(FM_WARNINGS /W4 /permissive-)
else()
  set(FM_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

# --- Core: Flecs independent ----------------------------------------------------------
add_library(flight_model
  src/air_data.cpp
  src/atmosphere.cpp
  src/derived_outputs.cpp
  src/fixed_wing.cpp
  src/flight_agent.cpp
  src/flight_plan.cpp
  src/formation.cpp
  src/frames.cpp
  src/geo.cpp
  src/guidance.cpp
  src/math.cpp
  src/names.cpp
  src/presets.cpp
  src/rotorcraft.cpp
  src/route_tracker.cpp
  src/ship.cpp
  src/taxi_path.cpp
  src/terrain.cpp
)
add_library(fm::core ALIAS flight_model)
target_include_directories(flight_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(flight_model PUBLIC cxx_std_20)
target_compile_options(flight_model PRIVATE ${FM_WARNINGS})
# Linked into plugin shared libraries.
set_target_properties(flight_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- Flecs adapter ----------------------------------------------------------------------
if(FM_BUILD_FLECS_MODULE)
  add_subdirectory(adapters/flecs)
  if(FM_BUILD_QT)
    add_subdirectory(adapters/qt)
  endif()
endif()

# --- Tests and examples -----------------------------------------------------------------
if(FM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(FM_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
