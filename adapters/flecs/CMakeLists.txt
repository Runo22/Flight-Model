# The module must link the same Flecs runtime as the binary that creates the world. With a
# plugin DLL that is the host's shared Flecs (flecs.dll / libflecs.so); a second, static
# copy inside the plugin crashes on the first allocation (ecs_os_strdup).
#
#   FM_FLECS_TARGET  target to link, e.g. the host's flecs::flecs or an IMPORTED target for a
#                    prebuilt flecs.dll. Empty = automatic: a target called flecs_library, else
#                    flecs::flecs / flecs::flecs_static, else an installed package, else fetched
#                    (standalone builds only).
#   FM_FLECS_SHARED  when Flecs is fetched: build and link it as a shared library.
set(FM_FLECS_TARGET "" CACHE STRING "Flecs target to link (must be the host's Flecs). Empty = auto")
# Header that brings in Flecs, for projects with their own wrapper. Empty = <flecs_includer.h>
# when it is on the include path (e.g. an include directory of the Flecs target), else <flecs.h>.
set(FM_FLECS_HEADER "" CACHE STRING "Header that includes Flecs, e.g. <my_flecs.h>. Empty = <flecs_includer.h> if found, else <flecs.h>")
option(FM_FLECS_SHARED "Fetch and link Flecs as a shared library (for plugin DLLs)" OFF)

if(FM_FLECS_TARGET)
  if(NOT TARGET ${FM_FLECS_TARGET})
    message(FATAL_ERROR "FM_FLECS_TARGET '${FM_FLECS_TARGET}' is not a target")
  endif()
  set(FM_FLECS_LINK ${FM_FLECS_TARGET})
elseif(TARGET flecs_library)
  set(FM_FLECS_LINK flecs_library)
  message(STATUS "flight_model_flecs links flecs_library")
else()
  if(NOT TARGET flecs::flecs_static AND NOT TARGET flecs::flecs)
    find_package(flecs CONFIG QUIET)
  endif()

  if(NOT TARGET flecs::flecs_static AND NOT TARGET flecs::flecs)
    if(NOT FM_FETCH_FLECS)
      message(FATAL_ERROR
        "flight_model_flecs: no Flecs target found. Add this directory after the target of the "
        "Flecs your project links: flecs_library, flecs::flecs and flecs::flecs_static are found "
        "by themselves, another name goes into FM_FLECS_TARGET (e.g. set(FM_FLECS_TARGET my_flecs "
        "CACHE STRING \"\" FORCE) before add_subdirectory). A private copy of Flecs inside a "
        "plugin crashes.")
    endif()
    include(FetchContent)
    set(FLECS_SHARED ${FM_FLECS_SHARED} CACHE BOOL "" FORCE)
    set(FLECS_STATIC ON CACHE BOOL "" FORCE)
    set(FLECS_TESTS OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(flecs
      GIT_REPOSITORY https://github.com/SanderMertens/flecs.git
      GIT_TAG ${FM_FLECS_TAG}
      GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(flecs)
  endif()

  if(FM_FLECS_SHARED AND TARGET flecs::flecs)
    set(FM_FLECS_LINK flecs::flecs)
  elseif(TARGET flecs::flecs_static)
    set(FM_FLECS_LINK flecs::flecs_static)
  else()
    set(FM_FLECS_LINK flecs::flecs)
  endif()
  if(TARGET flecs::flecs_static AND TARGET flecs::flecs)
    message(STATUS "flight_model_flecs links ${FM_FLECS_LINK}. It must be the same Flecs the "
                   "host uses: set FM_FLECS_TARGET (or FM_FLECS_SHARED=ON for plugin DLLs).")
  endif()
endif()

add_library(flight_model_flecs src/autopilot.cpp src/catalogue.cpp src/commands.cpp src/control.cpp src/entities.cpp
  src/flight_module.cpp src/orders.cpp src/runways.cpp)
add_library(fm::flecs ALIAS flight_model_flecs)
target_include_directories(flight_model_flecs PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flight_model_flecs PUBLIC fm::core ${FM_FLECS_LINK})
if(FM_FLECS_HEADER)
  target_compile_definitions(flight_model_flecs PUBLIC "FM_FLECS_HEADER=${FM_FLECS_HEADER}")
endif()
target_compile_options(flight_model_flecs PRIVATE ${FM_WARNINGS})
# Linked into plugin shared libraries.
set_target_properties(flight_model_flecs PROPERTIES POSITION_INDEPENDENT_CODE ON)
# GCC marks template statics (Flecs component id caches) as unique symbols, which keeps a
# plugin mapped after dlclose(); plugins must really unload. PUBLIC because the plugin's own
# sources instantiate the same templates. No effect with MSVC/Clang.
target_compile_options(flight_model_flecs PUBLIC $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
set(FM_FLECS_LINK ${FM_FLECS_LINK} PARENT_SCOPE)
