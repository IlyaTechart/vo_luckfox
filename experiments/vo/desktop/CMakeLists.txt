# vo_desktop — отладка алгоритма vo на ПК (WSL): те же файлы src/vo, что и на плате,
# источник кадров — видеофайл или синтетический пролёт над снимком земли.
# Сборка: ./desktop/build.sh  (обычный g++ и OpenCV из системы, не кросс-компилятор платы)
cmake_minimum_required(VERSION 3.16)
project(vo_desktop C CXX)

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

add_executable(flight_research flight_research.cpp board_timing.cpp hw_stubs.cpp remote.cpp
    ../src/vo/feature_grid.cpp ../src/vo/motion.cpp ../archive/klt-2026-11-25/src/vo/tracker.cpp ../src/vo/phase_masked.cpp
    ../src/vo/conditions.cpp ../src/debug/overlay.cpp)
target_include_directories(flight_research PRIVATE ../archive/klt-2026-11-25/src/vo ../src/vo ../src/hw ../src/debug ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flight_research ${OpenCV_LIBS} pthread)

set(SRC ${CMAKE_SOURCE_DIR}/../src)
add_executable(vo_desktop
    vo_desktop.cpp
    board_timing.cpp
    synth.cpp
    remote.cpp
    ${SRC}/vo/tracker.cpp
    ${SRC}/vo/phase_masked.cpp
    ${SRC}/debug/overlay.cpp
)
target_include_directories(vo_desktop PRIVATE ${CMAKE_SOURCE_DIR} ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vo_desktop ${OpenCV_LIBS} pthread)

# flight_render — отладочное видео полёта «как в вебе»: сырое видео платы + снимки трекера (points.bin),
# рисует тем же кодом (tracker_draw/tracker_text), сжимает ffmpeg/libx264 → video_debug.mp4
add_executable(flight_render
    flight_mux.cpp
    flight_render.cpp
    ${SRC}/vo/snaplog.cpp
    ${SRC}/vo/tracker.cpp
    ${SRC}/vo/phase_masked.cpp
    ${SRC}/debug/overlay.cpp
)
target_include_directories(flight_render PRIVATE ${CMAKE_SOURCE_DIR} ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flight_render ${OpenCV_LIBS} avformat avcodec avutil pthread)

enable_testing()
add_executable(ccorr_test ../experiments/ccorr/check.cpp ${SRC}/vo_ccorr/ccorr.cpp)
target_include_directories(ccorr_test PRIVATE ${SRC}/vo ${SRC}/vo_ccorr ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ccorr_test ${OpenCV_LIBS})
add_test(NAME ccorr_pairs COMMAND ccorr_test)

add_executable(tracker_test tracker_test.cpp remote.cpp
    ${SRC}/vo/tracker.cpp ${SRC}/vo/phase_masked.cpp
    ${SRC}/vo/snaplog.cpp ${SRC}/debug/overlay.cpp)
target_include_directories(tracker_test PRIVATE ${SRC}/vo ${SRC}/hw ${SRC}/debug ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_test ${OpenCV_LIBS} pthread)
add_test(NAME vo_core COMMAND tracker_test)

add_executable(phase_buffer_probe phase_buffer_probe.cpp ../src/vo_phase/phase_masked.cpp
    ../src/vo_phase/ortho.cpp ../src/vo_klt/lens.cpp)
target_compile_definitions(phase_buffer_probe PRIVATE VO_PHASE_ORTHO)
target_include_directories(phase_buffer_probe PRIVATE ../src/vo ../src/vo_phase ${OpenCV_INCLUDE_DIRS})
target_link_libraries(phase_buffer_probe ${OpenCV_LIBS})
add_test(NAME phase_undistort COMMAND phase_buffer_probe --undistort-test)
add_test(NAME phase_ortho COMMAND phase_buffer_probe --ortho-test)
add_test(NAME phase_pyramid COMMAND phase_buffer_probe --pyramid-test)
add_test(NAME phase_prepared COMMAND phase_buffer_probe --prepared-test)
add_test(NAME phase_buffer_probe COMMAND phase_buffer_probe --self-test)

add_executable(imu_geometry_probe imu_geometry_probe.cpp ../src/vo/phase_masked.cpp)
target_include_directories(imu_geometry_probe PRIVATE ../src/vo ${OpenCV_INCLUDE_DIRS})
target_link_libraries(imu_geometry_probe ${OpenCV_LIBS})

add_executable(flight_controller ../src/record/record_client.c ../src/app/flight_controller_main.cpp ../src/hw/mavlink_rx.cpp)
add_executable(mav_sync_test mav_sync_test.cpp ../src/flight_controller/fc_client.cpp
    ../src/flight_controller/fc_history.cpp)
add_dependencies(mav_sync_test flight_controller)
target_include_directories(mav_sync_test PRIVATE ../src/hw)
target_link_libraries(mav_sync_test pthread)
add_test(NAME mav_sync COMMAND mav_sync_test)

add_executable(rangefinder ../src/record/record_client.c ../src/app/rangefinder_main.c ../src/rangefinder/range_preview.c ../src/rangefinder/range_service.c ../src/rangefinder/range_reset.c ../src/rangefinder/jc02_protocol.c ../src/ipc/range_packet.c)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME desktop_camera_timing COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/board_timing_test.py $<TARGET_FILE:vo_desktop>)
    add_test(NAME rangefinder_ipc COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/rangefinder_test.py $<TARGET_FILE:rangefinder>)
endif()

add_executable(range_client_probe range_client_probe.c ../src/hw/m01.c ../src/hw/m01_scale.c ../src/ipc/range_packet.c)
target_link_libraries(range_client_probe PRIVATE pthread m)
add_dependencies(range_client_probe rangefinder)
if(Python3_Interpreter_FOUND)
    add_test(NAME range_client_restart COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/range_client_test.py $<TARGET_FILE:range_client_probe>)
endif()

add_executable(metric_track_test metric_track_test.cpp ../src/vo/metric_track.cpp ../src/hw/m01_scale.c)
add_test(NAME metric_track COMMAND metric_track_test)

if(Python3_Interpreter_FOUND)
    add_executable(session_probe session_probe.cpp ${SRC}/app/vo_session.cpp
        ${SRC}/flight_controller/fc_client.cpp ${SRC}/flight_controller/fc_history.cpp
        ${SRC}/hw/m01.c ${SRC}/ipc/range_packet.c)
    target_compile_definitions(session_probe PRIVATE VO_RECORD_IO)
    target_sources(session_probe PRIVATE ${SRC}/record/record_io.c ${SRC}/record/flight_codec.c ${SRC}/record/record_writer.c
        ${SRC}/record/record_buffer.c ${SRC}/record/record_ipc.c)
    target_link_libraries(session_probe PRIVATE pthread)
    add_dependencies(session_probe flight_controller rangefinder)
    add_test(NAME flight_session COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/session_test.py
        $<TARGET_FILE:session_probe>)
    add_test(NAME flight_session_ipc COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/session_test.py
        $<TARGET_FILE:session_probe>)
    set_tests_properties(flight_session_ipc PROPERTIES ENVIRONMENT "PROBE_IPC=1;VO_RECORD_IMU=1" TIMEOUT 45)
    add_test(NAME flight_session_binary COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/session_test.py
        $<TARGET_FILE:session_probe>)
    set_tests_properties(flight_session_binary PROPERTIES ENVIRONMENT "PROBE_IPC=1;VO_RECORD_IMU=1;PROBE_BIN=1" TIMEOUT 45)
    set_tests_properties(flight_session flight_session_ipc flight_session_binary mav_sync PROPERTIES RESOURCE_LOCK mav_live)
endif()

add_executable(klt_lens_test klt_lens_test.cpp ${SRC}/vo_klt/lens.cpp)
target_include_directories(klt_lens_test PRIVATE ${SRC}/vo_klt ${OpenCV_INCLUDE_DIRS})
target_link_libraries(klt_lens_test ${OpenCV_LIBS})
add_test(NAME klt_lens COMMAND klt_lens_test)

add_executable(record_io_test record_io_test.c ${SRC}/record/record_io.c ${SRC}/record/flight_codec.c ${SRC}/record/record_writer.c
    ${SRC}/record/record_buffer.c ${SRC}/record/record_ipc.c ${SRC}/record/record_client.c)
target_compile_definitions(record_io_test PRIVATE VO_RECORD_IO)
target_link_libraries(record_io_test PRIVATE pthread)
target_link_options(record_io_test PRIVATE -Wl,--wrap=writev)
add_test(NAME record_io COMMAND record_io_test)
set_tests_properties(record_io PROPERTIES TIMEOUT 20)

add_executable(phase_inertial_test phase_inertial_test.cpp
    ${SRC}/vo_phase/inertial_core.c ${SRC}/vo_phase/inertial_track.cpp
    ${SRC}/flight_controller/fc_history.cpp ../third_party/bitcraze_ekf/kalman_core.c)
target_link_libraries(phase_inertial_test pthread m)
add_test(NAME phase_inertial COMMAND phase_inertial_test)

# vo_replay: единый покадровый повтор бортовой ФК/орто-ФК на ПК (идентичен сборке для RV1106).
add_executable(vo_replay ../tools/vo_replay.cpp
    ${SRC}/vo_phase/tracker.cpp ${SRC}/vo_phase/phase_masked.cpp ${SRC}/vo_phase/ortho.cpp ${SRC}/vo_phase/phase_trace.cpp
    ${SRC}/vo_klt/lens.cpp ${SRC}/vo/metric_track.cpp ${SRC}/hw/m01_scale.c ${SRC}/debug/overlay.cpp)
target_compile_definitions(vo_replay PRIVATE VO_PHASE_TRACE VO_PHASE_ORTHO)
target_include_directories(vo_replay PRIVATE ${SRC}/vo_phase ${SRC}/vo ${SRC}/hw ${SRC}/debug ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vo_replay PRIVATE ${OpenCV_LIBS} pthread)

# Службы пишут бинарные поля только по запросу родительского VO.
foreach(service flight_controller rangefinder)
    target_compile_definitions(${service} PRIVATE VO_SENSOR_LOG)
    target_sources(${service} PRIVATE ${SRC}/record/flight_codec.c)
endforeach()

if(Python3_Interpreter_FOUND)
    add_test(NAME phase_usb128 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/phase_usb128_test.py
        $<TARGET_FILE:vo_replay>)
    add_test(NAME gyro_zero COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/gyro_zero_test.py)
    add_executable(flight_bin_test flight_bin_test.c ${SRC}/record/record_io.c ${SRC}/record/flight_codec.c
        ${SRC}/record/record_writer.c ${SRC}/record/record_buffer.c)
    target_compile_definitions(flight_bin_test PRIVATE VO_RECORD_IO)
    target_link_libraries(flight_bin_test PRIVATE pthread)
    add_test(NAME flight_binary COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/flight_bin_test.py
        $<TARGET_FILE:flight_bin_test>)
endif()

add_executable(phase_exact_test ../tools/phase_exact_test.cpp ${SRC}/vo_phase/phase_masked.cpp)
target_include_directories(phase_exact_test PRIVATE ${SRC}/vo ${SRC}/vo_phase ${OpenCV_INCLUDE_DIRS})
target_link_libraries(phase_exact_test PRIVATE ${OpenCV_LIBS})
add_test(NAME phase_exact COMMAND phase_exact_test)

add_executable(runtime_guard_test runtime_guard_test.cpp)
target_include_directories(runtime_guard_test PRIVATE ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(runtime_guard_test ${OpenCV_LIBS})
add_test(NAME runtime_guards COMMAND runtime_guard_test)
set_tests_properties(runtime_guards PROPERTIES TIMEOUT 5)

# Базовые программные реализации до переноса на общую ортосетку.
add_executable(vo_replay_klt ../tools/vo_replay.cpp klt_cpu_only.cpp
    ${SRC}/vo_klt/tracker.cpp ${SRC}/vo_klt/feature_grid.cpp ${SRC}/vo_klt/conditions.cpp
    ${SRC}/vo_klt/motion.cpp ${SRC}/vo_klt/lens.cpp)
target_compile_definitions(vo_replay_klt PRIVATE BASE_KLT)
add_executable(vo_replay_ccorr ../tools/vo_replay.cpp ${SRC}/vo_phase/tracker.cpp
    ${SRC}/vo_phase/phase_masked.cpp ${SRC}/vo_phase/ortho.cpp ${SRC}/vo_klt/lens.cpp ${SRC}/vo_ccorr/ccorr.cpp)
target_compile_definitions(vo_replay_ccorr PRIVATE BASE_CCORR VO_USE_CCORR)
foreach(t vo_replay_klt vo_replay_ccorr)
    target_sources(${t} PRIVATE ${SRC}/vo/metric_track.cpp ${SRC}/hw/m01_scale.c ${SRC}/debug/overlay.cpp)
    target_include_directories(${t} PRIVATE ${SRC}/vo_phase ${SRC}/vo_ccorr ${SRC}/vo_klt ${SRC}/vo ${SRC}/hw ${SRC}/debug ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${t} PRIVATE ${OpenCV_LIBS} pthread)
endforeach()
add_dependencies(vo_replay vo_replay_klt vo_replay_ccorr)
target_sources(vo_replay PRIVATE ${SRC}/vo_klt/ortho_lk.cpp ${SRC}/vo_ccorr/ortho_zncc.cpp)
target_compile_definitions(vo_replay PRIVATE VO_MULTI_REPLAY VO_FIVE)

add_executable(ortho_motion_test ortho_motion_test.cpp
    ${SRC}/vo_klt/ortho_lk.cpp ${SRC}/vo_ccorr/ortho_zncc.cpp)
target_include_directories(ortho_motion_test PRIVATE ${SRC}/vo ${SRC}/vo_phase ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ortho_motion_test PRIVATE ${OpenCV_LIBS})
add_test(NAME ortho_motion COMMAND ortho_motion_test)

# Песочница оценки локальных сдвигов в горизонтальной плоскости.
add_executable(five_test ../research/five_test.cpp)
target_include_directories(five_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(five_test ${OpenCV_LIBS})
add_test(NAME five_fit COMMAND five_test)

add_executable(five_check_test ../research/check_test.cpp ${SRC}/vo_klt/lens.cpp)
target_include_directories(five_check_test PRIVATE ${SRC}/vo ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(five_check_test ${OpenCV_LIBS})
add_test(NAME five_check COMMAND five_check_test)

add_executable(five_height_test ../research/height_test.cpp)
add_test(NAME five_height COMMAND five_height_test)

add_executable(peak_probe ../research/peak_probe.cpp ${SRC}/vo_phase/ortho.cpp ${SRC}/vo_klt/lens.cpp)
target_compile_definitions(peak_probe PRIVATE VO_PHASE_ORTHO VO_PEAK_PROBE)
target_include_directories(peak_probe PRIVATE ${SRC}/vo_phase ${SRC}/vo ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(peak_probe PRIVATE ${OpenCV_LIBS})
