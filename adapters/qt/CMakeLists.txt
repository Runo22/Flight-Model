# Qt widgets for the flight model (fm::qt): a panel and context menu entries. Qt 5.12 or later, or
# Qt 6. The Qt of the project is used when its Widgets target exists already, else an installed one
# (Qt 5 first); without any the widgets are left out.
if(TARGET Qt5::Widgets)
  set(FM_QT_LINK Qt5::Widgets)
elseif(TARGET Qt6::Widgets)
  set(FM_QT_LINK Qt6::Widgets)
else()
  find_package(Qt5 5.12 QUIET COMPONENTS Widgets)
  if(TARGET Qt5::Widgets)
    set(FM_QT_LINK Qt5::Widgets)
  else()
    find_package(Qt6 QUIET COMPONENTS Widgets)
    if(TARGET Qt6::Widgets)
      set(FM_QT_LINK Qt6::Widgets)
    endif()
  endif()
endif()
if(NOT FM_QT_LINK)
  message(STATUS "flight_model_qt: no Qt Widgets found, fm::qt is not built")
  return()
endif()
set(FM_QT_LINK ${FM_QT_LINK} PARENT_SCOPE)
message(STATUS "flight_model_qt links ${FM_QT_LINK}")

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
target_link_libraries(flight_model_qt PUBLIC fm::flecs ${FM_QT_LINK})
target_compile_definitions(flight_model_qt PRIVATE QT_NO_KEYWORDS)
target_compile_options(flight_model_qt PRIVATE ${FM_WARNINGS} $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
