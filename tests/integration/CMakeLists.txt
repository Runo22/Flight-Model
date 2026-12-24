# A game that embeds the flight model the way the README describes: its Flecs target is called
# flecs_library, its Flecs header flecs_includer.h, and nothing is configured. Built and run by
# the test fm_embedded_in_game, which passes the Flecs library to use:
#   GAME_FLECS_LIBRARY  the library file (import library on Windows)
#   GAME_FLECS_INCLUDE  directory of flecs.h
#   GAME_FLECS_STATIC   the library is static
cmake_minimum_required(VERSION 3.21)
project(fm_embedding_game LANGUAGES C CXX)

find_package(Threads REQUIRED)
add_library(flecs_library INTERFACE)
target_include_directories(flecs_library INTERFACE
  "${GAME_FLECS_INCLUDE}" "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(flecs_library INTERFACE "${GAME_FLECS_LIBRARY}" Threads::Threads
  $<$<PLATFORM_ID:Windows>:wsock32 ws2_32 dbghelp>)
if(GAME_FLECS_STATIC)
  target_compile_definitions(flecs_library INTERFACE flecs_STATIC)
endif()

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../.." flight-model)

add_executable(embedding_game main.cpp)
target_link_libraries(embedding_game PRIVATE fm::flecs)
