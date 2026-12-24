# Qt widgets for the flight model (fm::qt): a panel and context menu entries. For Qt 5 (5.12 or
# later, made with 5.15), never Qt 6. The project's Qt5::Widgets is used when it exists already, else
# an installed Qt 5; without one the widgets are left out.
if(NOT TARGET Qt5::Widgets)
  find_package(Qt5 5.12 QUIET COMPONENTS Widgets)
endif()
if(NOT TARGET Qt5::Widgets)
  message(STATUS "flight_model_qt: Qt 5 Widgets not found, fm::qt is not built")
  return()
endif()
message(STATUS "flight_model_qt: Qt ${Qt5Widgets_VERSION}")

# Inside another project only built when something links it.
if(PROJECT_IS_TOP_LEVEL)
  set(fm_qt_exclude "")
else()
  set(fm_qt_exclude EXCLUDE_FROM_ALL)
endif()
add_library(flight_model_qt STATIC ${fm_qt_exclude}
  include/fm/qt/flight_link.hpp
  include/fm/qt/flight_menu.hpp
  include/fm/qt/flight_panel.hpp
  include/fm/qt/order_editor.hpp
  src/aircraft_model.cpp
  src/flight_link.cpp
  src/flight_menu.cpp
  src/flight_panel.cpp
  src/order_editor.cpp
  src/text.cpp)
add_library(fm::qt ALIAS flight_model_qt)
set_target_properties(flight_model_qt PROPERTIES AUTOMOC ON POSITION_INDEPENDENT_CODE ON)
target_include_directories(flight_model_qt PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flight_model_qt PUBLIC fm::flecs Qt5::Widgets)
target_compile_definitions(flight_model_qt PRIVATE QT_NO_KEYWORDS)
target_compile_options(flight_model_qt PRIVATE ${FM_WARNINGS} $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
