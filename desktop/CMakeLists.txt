# vo_desktop — отладка алгоритма vo на ПК (WSL): те же файлы src/vo, что и на плате,
# вместо камеры и RVE — видеофайл или синтетический «пролёт» над снимком земли, KLT — OpenCV.
# Сборка: ./desktop/build.sh  (обычный g++ и OpenCV из системы, не кросс-компилятор платы)
cmake_minimum_required(VERSION 3.16)
project(vo_desktop CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)    # -O2 -g: быстро и можно отлаживать
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV REQUIRED)

add_executable(phase_synth phase_synth.cpp synth.cpp)
target_include_directories(phase_synth PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(phase_synth ${OpenCV_LIBS})

add_executable(flight_research flight_research.cpp hw_stubs.cpp remote.cpp
    ../src/vo/feature_grid.cpp ../src/vo/motion.cpp ../src/vo/tracker.cpp ../src/vo/phase_masked.cpp
    ../src/vo/conditions.cpp ../src/debug/overlay.cpp)
target_include_directories(flight_research PRIVATE ../src/vo ../src/hw ../src/debug ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flight_research ${OpenCV_LIBS} pthread)

set(SRC ${CMAKE_SOURCE_DIR}/../src)
add_executable(vo_desktop
    vo_desktop.cpp
    synth.cpp
    hw_stubs.cpp
    remote.cpp
    ${SRC}/vo/feature_grid.cpp
    ${SRC}/vo/motion.cpp
    ${SRC}/vo/tracker.cpp
    ${SRC}/vo/phase_masked.cpp
    ${SRC}/vo/conditions.cpp
    ${SRC}/debug/overlay.cpp
)
target_include_directories(vo_desktop PRIVATE ${CMAKE_SOURCE_DIR} ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vo_desktop ${OpenCV_LIBS} pthread)

# flight_render — отладочное видео полёта «как в вебе»: сырое видео платы + снимки трекера (points.bin),
# рисует тем же кодом (tracker_draw/tracker_text), сжимает ffmpeg/libx264 → video_debug.mp4
add_executable(flight_render
    flight_render.cpp
    hw_stubs.cpp
    ${SRC}/vo/snaplog.cpp
    ${SRC}/vo/feature_grid.cpp
    ${SRC}/vo/motion.cpp
    ${SRC}/vo/tracker.cpp
    ${SRC}/vo/phase_masked.cpp
    ${SRC}/vo/conditions.cpp
    ${SRC}/debug/overlay.cpp
)
target_include_directories(flight_render PRIVATE ${CMAKE_SOURCE_DIR} ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flight_render ${OpenCV_LIBS} pthread)

enable_testing()
add_executable(tracker_test tracker_test.cpp hw_stubs.cpp remote.cpp
    ${SRC}/vo/tracker.cpp ${SRC}/vo/phase_masked.cpp ${SRC}/vo/feature_grid.cpp
    ${SRC}/vo/motion.cpp ${SRC}/vo/conditions.cpp ${SRC}/vo/snaplog.cpp ${SRC}/debug/overlay.cpp)
target_include_directories(tracker_test PRIVATE ${SRC}/vo ${SRC}/hw ${SRC}/debug ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_test ${OpenCV_LIBS} pthread)
add_test(NAME vo_core COMMAND tracker_test)

add_executable(phase_buffer_probe phase_buffer_probe.cpp ../src/vo/phase_masked.cpp)
target_include_directories(phase_buffer_probe PRIVATE ../src/vo ${OpenCV_INCLUDE_DIRS})
target_link_libraries(phase_buffer_probe ${OpenCV_LIBS})
add_test(NAME phase_buffer_probe COMMAND phase_buffer_probe --self-test)

add_executable(imu_geometry_probe imu_geometry_probe.cpp ../src/vo/phase_masked.cpp)
target_include_directories(imu_geometry_probe PRIVATE ../src/vo ${OpenCV_INCLUDE_DIRS})
target_link_libraries(imu_geometry_probe ${OpenCV_LIBS})

add_executable(mav_sync_test mav_sync_test.cpp ../src/hw/mavlink_rx.cpp)
target_include_directories(mav_sync_test PRIVATE ../src/hw)
target_link_libraries(mav_sync_test pthread)
add_test(NAME mav_sync COMMAND mav_sync_test)
