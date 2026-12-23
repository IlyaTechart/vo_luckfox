cmake_minimum_required(VERSION 3.16)
project(nav_sitl C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(OpenCV REQUIRED)
get_filename_component(S ../vo/src REALPATH)
get_filename_component(EXPECTED ../vo/src ABSOLUTE)
if(NOT S STREQUAL EXPECTED)
    message(FATAL_ERROR "Ожидается копия в experiments/vo/src")
endif()
add_executable(flight_controller vo_pc/clock.c ${S}/app/flight_controller_main.cpp
    ${S}/hw/mavlink_rx.cpp ${S}/record/record_client.c ${S}/record/flight_codec.c)
target_compile_definitions(flight_controller PRIVATE VO_SENSOR_LOG)
target_link_options(flight_controller PRIVATE -Wl,--wrap=clock_gettime)
add_executable(vo_pc vo_pc/main.cpp ${S}/vo_phase/tracker.cpp ${S}/vo_phase/phase_masked.cpp
    ${S}/vo_phase/ortho.cpp ${S}/vo_klt/lens.cpp ${S}/vo/metric_track.cpp
    ${S}/flight_controller/fc_client.cpp ${S}/flight_controller/fc_history.cpp
    ${S}/external_nav/odometry.cpp ${S}/hw/m01_scale.c ${S}/debug/overlay.cpp)
target_include_directories(vo_pc PRIVATE ${S} ${S}/vo_phase ${S}/vo ${S}/hw ${S}/debug ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(vo_pc PRIVATE VO_PHASE_ORTHO)
target_link_libraries(vo_pc PRIVATE ${OpenCV_LIBS} pthread)
target_sources(vo_pc PRIVATE vo_pc/clock.c)
target_link_options(vo_pc PRIVATE -Wl,--wrap=clock_gettime)
add_dependencies(vo_pc flight_controller)
