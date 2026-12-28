add_executable(fm_tests
  test_main.cpp
  test_attitude.cpp
  test_basics.cpp
  test_deck.cpp
  test_fixed_wing.cpp
  test_flight_ops.cpp
  test_flight_plan.cpp
  test_geo.cpp
  test_outputs.cpp
  test_presets.cpp
  test_relocation.cpp
  test_robustness.cpp
  test_rotorcraft.cpp
  test_ship.cpp
  test_taxi.cpp
  test_traffic.cpp
)
target_link_libraries(fm_tests PRIVATE fm::core)
target_compile_options(fm_tests PRIVATE ${FM_WARNINGS})
add_test(NAME fm_tests COMMAND fm_tests)

if(TARGET fm::flecs)
  find_package(Threads REQUIRED)
  add_executable(fm_flecs_tests test_main.cpp test_autopilot.cpp test_commands.cpp test_control.cpp
    test_flecs.cpp test_orders.cpp test_runways.cpp)
  target_link_libraries(fm_flecs_tests PRIVATE fm::flecs Threads::Threads)
  target_compile_options(fm_flecs_tests PRIVATE ${FM_WARNINGS})
  add_test(NAME fm_flecs_tests COMMAND fm_flecs_tests)

  # The live demos of examples/resim against a stand-in of the game's API (resim/stub).
  #
  # With the Flecs sources at hand (fetched), against a debug build of Flecs: release Flecs
  # skips the asserts that catch wrong uses of its API (e.g. entity.enable(true) toggling
  # component 1). The test then has its own copy of the core, the module and Flecs, built with
  # FLECS_DEBUG, separate from fm::flecs.
  set(fm_resim_sources resim/test_resim_scenarios.cpp
    ${PROJECT_SOURCE_DIR}/examples/resim/helpers.cpp
    ${PROJECT_SOURCE_DIR}/examples/resim/scenarios.cpp)
  include(FetchContent)
  FetchContent_GetProperties(flecs)
  if(flecs_POPULATED AND EXISTS "${flecs_SOURCE_DIR}/distr/flecs.c")
    get_target_property(fm_core_sources flight_model SOURCES)
    list(TRANSFORM fm_core_sources PREPEND "${PROJECT_SOURCE_DIR}/")
    add_executable(fm_resim_scenarios ${fm_resim_sources} ${fm_core_sources}
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/autopilot.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/catalogue.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/commands.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/control.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/entities.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/flight_module.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/orders.cpp
      ${PROJECT_SOURCE_DIR}/adapters/flecs/src/runways.cpp
      "${flecs_SOURCE_DIR}/distr/flecs.c")
    target_include_directories(fm_resim_scenarios PRIVATE
      ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/adapters/flecs/include
      "${flecs_SOURCE_DIR}/distr")
    target_compile_definitions(fm_resim_scenarios PRIVATE FLECS_DEBUG)
    # Release flags define NDEBUG, which would turn the asserts off again.
    target_compile_options(fm_resim_scenarios PRIVATE
      $<IF:$<CXX_COMPILER_ID:MSVC>,/UNDEBUG,-UNDEBUG>)
    target_link_libraries(fm_resim_scenarios PRIVATE Threads::Threads
      $<$<PLATFORM_ID:Windows>:wsock32 ws2_32 dbghelp>)
    message(STATUS "fm_resim_scenarios: built with a debug Flecs")
  else()
    add_executable(fm_resim_scenarios ${fm_resim_sources})
    target_link_libraries(fm_resim_scenarios PRIVATE fm::flecs)
  endif()
  target_include_directories(fm_resim_scenarios PRIVATE resim/stub ${PROJECT_SOURCE_DIR}/examples/resim)
  target_compile_features(fm_resim_scenarios PRIVATE cxx_std_20)  # std::format in the stub log
  target_compile_options(fm_resim_scenarios PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${FM_WARNINGS}>)
  foreach(test anka3_tour formation_goto syria_orbit rejoin circuit waypoints flypast traffic
               lowlevel recovery relief platforms orders commands other_terrain table)
    add_test(NAME fm_resim_${test} COMMAND fm_resim_scenarios ${test})
  endforeach()
  add_test(NAME fm_resim_restart COMMAND fm_resim_scenarios --restart)
  add_test(NAME fm_resim_all_at_once COMMAND fm_resim_scenarios --all)

  # A game that embeds this directory with add_subdirectory (integration/): configured, built and
  # run in its own build tree, with the Flecs built here as its flecs_library.
  if(flecs_POPULATED AND EXISTS "${flecs_SOURCE_DIR}/distr/flecs.h" AND NOT CMAKE_CROSSCOMPILING)
    if(TARGET flecs::flecs_static)
      set(fm_game_flecs flecs::flecs_static)
    else()
      set(fm_game_flecs flecs::flecs)
    endif()
    add_test(NAME fm_embedded_in_game COMMAND ${CMAKE_CTEST_COMMAND}
      --build-and-test ${CMAKE_CURRENT_SOURCE_DIR}/integration ${CMAKE_CURRENT_BINARY_DIR}/integration
      --build-generator ${CMAKE_GENERATOR}
      --build-config $<CONFIG>
      --build-target embedding_game
      --build-noclean
      --build-options
        -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER} -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
        -DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}
        -DGAME_FLECS_LIBRARY=$<TARGET_LINKER_FILE:${fm_game_flecs}>
        -DGAME_FLECS_INCLUDE=${flecs_SOURCE_DIR}/distr
        -DGAME_FLECS_STATIC=$<STREQUAL:$<TARGET_PROPERTY:${fm_game_flecs},TYPE>,STATIC_LIBRARY>
      --test-command embedding_game)
  endif()
endif()

# The module in one DLL, a user interface's Control in another one. With Flecs as a shared library
# only (FM_FLECS_SHARED=ON), as every plugin.
if(TARGET fm::flecs AND FM_FLECS_LINK)
  set(fm_two_dlls_flecs ${FM_FLECS_LINK})
  get_target_property(fm_two_dlls_aliased ${FM_FLECS_LINK} ALIASED_TARGET)
  if(fm_two_dlls_aliased)
    set(fm_two_dlls_flecs ${fm_two_dlls_aliased})
  endif()
  get_target_property(fm_two_dlls_type ${fm_two_dlls_flecs} TYPE)
  if(fm_two_dlls_type STREQUAL "SHARED_LIBRARY")
    foreach(part runtime editor)
      add_library(fm_two_dlls_${part} MODULE two_dlls/${part}.cpp)
      target_link_libraries(fm_two_dlls_${part} PRIVATE fm::flecs)
      target_compile_options(fm_two_dlls_${part} PRIVATE ${FM_WARNINGS})
      set_target_properties(fm_two_dlls_${part} PROPERTIES PREFIX "" CXX_VISIBILITY_PRESET hidden
                                                           VISIBILITY_INLINES_HIDDEN ON)
      # Linux: a copy of the library's code each, as DLLs have it.
      if(UNIX AND NOT APPLE)
        target_link_options(fm_two_dlls_${part} PRIVATE -Wl,-Bsymbolic -Wl,--exclude-libs,ALL)
      endif()
    endforeach()
    add_executable(fm_two_dlls two_dlls/host.cpp)
    target_link_libraries(fm_two_dlls PRIVATE ${FM_FLECS_LINK} ${CMAKE_DL_LIBS})
    target_compile_features(fm_two_dlls PRIVATE cxx_std_20)
    target_compile_options(fm_two_dlls PRIVATE ${FM_WARNINGS})
    add_dependencies(fm_two_dlls fm_two_dlls_runtime fm_two_dlls_editor)
    add_test(NAME fm_two_dlls COMMAND fm_two_dlls $<TARGET_FILE:fm_two_dlls_runtime>
                                                  $<TARGET_FILE:fm_two_dlls_editor>)
  endif()
endif()

if(TARGET fm::qt)
  find_package(Threads REQUIRED)
  add_executable(fm_qt_tests qt/main_qt.cpp qt/run_tests.cpp qt/test_qt.cpp qt/without_qt.cpp)
  target_include_directories(fm_qt_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(fm_qt_tests PRIVATE fm::qt Threads::Threads)
  target_compile_options(fm_qt_tests PRIVATE ${FM_WARNINGS})
  add_test(NAME fm_qt_tests COMMAND fm_qt_tests)
  if(WIN32)
    # Qt's DLLs (CMake 3.22 or later). Found again: adapters/qt sees its own Qt5::Widgets only.
    find_package(Qt5 REQUIRED COMPONENTS Widgets)
    set_tests_properties(fm_qt_tests PROPERTIES ENVIRONMENT_MODIFICATION
      "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt5::Widgets>")
  endif()
endif()

# Measured performance of every preset against reference values (docs/PRESETS.md).
add_executable(fm_performance_report performance_report.cpp)
target_link_libraries(fm_performance_report PRIVATE fm::core)
target_compile_options(fm_performance_report PRIVATE ${FM_WARNINGS})
