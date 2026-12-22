cmake_minimum_required(VERSION 3.16)
project(vo_luckfox C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()
set(CMAKE_C_FLAGS_DEBUG   "-O0 -g3")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g3")
# Release (BUILD_TYPE=Release ./scripts/build.sh): -O2 — быстрее, но в gdb переменные «оптимизированы»
set(CMAKE_C_FLAGS_RELEASE   "-O2 -g -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -g -DNDEBUG")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # for IntelliSense

# opencv-mobile 4.13.0 prebuilt for Luckfox Pico (static libs)
set(OpenCV_DIR ${CMAKE_SOURCE_DIR}/third_party/opencv-mobile-4.13.0-luckfox-pico/lib/cmake/opencv4)
list(APPEND CMAKE_FIND_ROOT_PATH ${CMAKE_SOURCE_DIR}/third_party)
find_package(OpenCV REQUIRED)

# Rockchip media libraries (rockit: memory pools, hardware video encoder; librga: RGA; librve: RVE/IVE)
set(MEDIA_DIR ${CMAKE_SOURCE_DIR}/../luckfox-pico/media/out)

# Повторный анализ реального полёта: кадры с ПК по TCP 9001, KLT RVE + фаза на плате.
add_executable(flight_research desktop/flight_research.cpp desktop/remote.cpp
    src/vo/feature_grid.cpp src/vo/motion.cpp archive/klt-2026-11-25/src/vo/tracker.cpp src/vo/phase_masked.cpp src/vo/conditions.cpp src/debug/overlay.cpp
    src/hw/rve_lk.cpp src/hw/rga_prep.cpp)
target_compile_definitions(flight_research PRIVATE RESEARCH_BOARD=1)
target_include_directories(flight_research PRIVATE desktop archive/klt-2026-11-25/src/vo src/vo src/hw src/debug
    ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(flight_research ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so
    ${MEDIA_DIR}/lib/librga.so ${MEDIA_DIR}/lib/librve.so pthread)
target_link_options(flight_research PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

set(VO_SOURCES
    src/app/vo_arguments.cpp
    src/record/record_io.c src/record/flight_codec.c src/record/record_writer.c
    src/record/record_buffer.c src/record/record_ipc.c
    src/app/vo_main.cpp
    src/external_nav/odometry.cpp
    src/app/vo_session.cpp
    src/hw/camera.cpp
    src/hw/imx290_ae.c
    src/hw/rga_prep.cpp
    src/hw/h265enc.cpp
    src/vo/snaplog.cpp
    src/vo/metric_track.cpp
    src/hw/m01_scale.c
    src/hw/m01.c
    src/ipc/range_packet.c
    src/flight_controller/fc_client.cpp
    src/flight_controller/fc_history.cpp
    src/debug/overlay.cpp
)
list(TRANSFORM VO_SOURCES PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
function(configure_board_tracker target)
    target_compile_definitions(${target} PRIVATE VO_RECORD_IO)
    target_sources(${target} PRIVATE ${VO_SOURCES})
    target_include_directories(${target} PRIVATE ${PROJECT_SOURCE_DIR}/src/app ${PROJECT_SOURCE_DIR}/src/hw
        ${PROJECT_SOURCE_DIR}/src/vo ${PROJECT_SOURCE_DIR}/src/debug ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
    target_link_libraries(${target} PRIVATE ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librga.so pthread)
    target_link_options(${target} PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)
    set_target_properties(${target} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
endfunction()
add_subdirectory(src/vo_phase)
add_subdirectory(src/vo_klt)
add_subdirectory(src/vo_ccorr)
add_executable(vo src/app/vo_launch.cpp src/app/vo_arguments.cpp)
add_dependencies(vo vo_phase vo_klt vo_ccorr)

add_executable(calibration_frame tools/calibration_frame.cpp src/hw/camera.cpp)
target_include_directories(calibration_frame PRIVATE src/hw ${MEDIA_DIR}/include)
target_link_libraries(calibration_frame ${MEDIA_DIR}/lib/librockit.so)
target_link_options(calibration_frame PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

# cam2h264: camera -> hardware H.264 (Rockchip rockit VENC) -> stdout, for recording video on the PC
add_executable(cam2h264 tools/cam2h264.cpp)
target_include_directories(cam2h264 PRIVATE ${MEDIA_DIR}/include)
target_link_libraries(cam2h264 ${MEDIA_DIR}/lib/librockit.so)
# rockit and its libraries are in /oem/usr/lib on the board
target_link_options(cam2h264 PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

# Опыт с пирамидой и LKOpticalFlowPyr на RVE (форматы, подсказка, время)
add_executable(rve_pyr_test tools/rve_pyr_test.cpp)
target_include_directories(rve_pyr_test PRIVATE ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(rve_pyr_test ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librve.so)
target_link_options(rve_pyr_test PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

# Изолированный стенд двух аппаратных LK, запускается только явной целью.
add_executable(luckfox_lk_compare EXCLUDE_FROM_ALL experiments/luckfox_lk/compare.cpp src/hw/rve_lk.cpp)
target_include_directories(luckfox_lk_compare PRIVATE src/hw ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(luckfox_lk_compare ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librve.so)
target_link_options(luckfox_lk_compare PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

add_executable(klt_cache_test EXCLUDE_FROM_ALL experiments/luckfox_lk/cache_test.cpp
    src/hw/rve_lk.cpp src/hw/rga_prep.cpp)
target_include_directories(klt_cache_test PRIVATE src/hw ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(klt_cache_test ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so
    ${MEDIA_DIR}/lib/librve.so ${MEDIA_DIR}/lib/librga.so)
target_link_options(klt_cache_test PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)


# Сравнение полных плоскостей яркости, поступающих через stdin.
add_executable(phase_full_bench EXCLUDE_FROM_ALL tools/phase_full_bench.cpp src/vo/phase_masked.cpp)
target_include_directories(phase_full_bench PRIVATE src/vo)
target_link_libraries(phase_full_bench ${OpenCV_LIBS} pthread)

# Замер скорости поиска точек (feature_grid) на кадре с камеры.
add_executable(fill_bench tools/fill_bench.cpp src/vo/feature_grid.cpp)
target_include_directories(fill_bench PRIVATE src/vo)
target_link_libraries(fill_bench ${OpenCV_LIBS} pthread)

# vo_synth: трекер vo для синтетики — кадры рисует ПК-стенд (desktop/vo_desktop --board), плата считает тем же
# фазовым трекером и отвечает по TCP 9000 (desktop/remote.h).
add_executable(vo_synth src/app/vo_synth_main.cpp desktop/remote.cpp
               src/vo/tracker.cpp src/vo/phase_masked.cpp src/debug/overlay.cpp)
target_include_directories(vo_synth PRIVATE desktop src/hw src/vo src/debug)
target_link_libraries(vo_synth ${OpenCV_LIBS} pthread)
target_link_options(vo_synth PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

# Проверка связки «полётный контроллер → плата» по MAVLink: ./mav_test /dev/ttyS3 115200
add_executable(m01_test tools/m01_test.c)
target_include_directories(m01_test PRIVATE src/hw)
target_link_libraries(m01_test PRIVATE pthread)

add_executable(flight_controller src/record/record_client.c src/app/flight_controller_main.cpp src/hw/mavlink_rx.cpp)
add_dependencies(vo flight_controller)

add_executable(mav_test tools/mav_test.cpp src/hw/mavlink_rx.cpp)
target_include_directories(mav_test PRIVATE src/hw)
target_link_libraries(mav_test pthread)

# Замер приёма кадров по сети (TCP без шифрования): кадров/с, Мбит/с, загрузка процессора. Отправитель: tools/tcp_send.py
add_executable(tcp_bench tools/tcp_bench.cpp)

# vo_replay: покадровый повтор бортовой ФК/орто-ФК на плате RV1106 (вход кадров по TCP --listen 9000 или stdin).
add_executable(vo_replay tools/vo_replay.cpp
    src/vo_phase/tracker.cpp src/vo_phase/phase_masked.cpp src/vo_phase/ortho.cpp src/vo_phase/phase_trace.cpp
    src/vo_klt/lens.cpp src/vo/metric_track.cpp src/hw/m01_scale.c src/debug/overlay.cpp)
target_sources(vo_replay PRIVATE src/hw/replay_dma.cpp src/hw/rga_prep.cpp src/hw/rve_lk.cpp src/vo_klt/ortho_lk.cpp src/vo_ccorr/ortho_zncc.cpp)
target_compile_definitions(vo_replay PRIVATE VO_PHASE_TRACE VO_PHASE_ORTHO VO_MULTI_REPLAY VO_RVE_ORTHO VO_REPLAY_DMA)
add_executable(ive_probe EXCLUDE_FROM_ALL tools/ive_probe.cpp)
foreach(t vo_replay ive_probe)
    target_include_directories(${t} PRIVATE ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
    target_link_libraries(${t} PRIVATE ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librve.so ${MEDIA_DIR}/lib/librga.so)
    target_link_options(${t} PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)
endforeach()
target_include_directories(vo_replay PRIVATE src/vo_phase src/vo src/hw src/debug)
target_link_libraries(vo_replay PRIVATE ${OpenCV_LIBS} pthread)

add_executable(rangefinder src/record/record_client.c src/app/rangefinder_main.c src/rangefinder/range_preview.c src/rangefinder/range_service.c src/rangefinder/range_reset.c src/rangefinder/jc02_protocol.c src/rangefinder/grf500.c src/ipc/range_packet.c)
add_dependencies(vo rangefinder)
add_dependencies(m01_test rangefinder)

# Службы пишут бинарные поля только по запросу родительского VO.
foreach(service flight_controller rangefinder)
    target_compile_definitions(${service} PRIVATE VO_SENSOR_LOG)
    target_sources(${service} PRIVATE src/record/flight_codec.c)
endforeach()

# Изолированный тест передачи на самой плате. Порт создаётся через posix_openpt.
add_executable(odometry_probe EXCLUDE_FROM_ALL desktop/mav_sync_test.cpp
    src/flight_controller/fc_client.cpp src/flight_controller/fc_history.cpp src/external_nav/odometry.cpp
    src/vo/metric_track.cpp src/hw/m01_scale.c)
add_dependencies(odometry_probe flight_controller)
target_include_directories(odometry_probe PRIVATE src/hw)
target_link_libraries(odometry_probe pthread m)

# Отдельный опыт с DMA и фильтром. Не входит в состав бортового vo.
add_executable(phase_hw_probe EXCLUDE_FROM_ALL src/hw/phase_hw_probe.cpp)
target_include_directories(phase_hw_probe PRIVATE ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(phase_hw_probe PRIVATE ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librve.so)
target_link_options(phase_hw_probe PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

add_executable(phase_exact_test EXCLUDE_FROM_ALL tools/phase_exact_test.cpp src/vo_phase/phase_masked.cpp)
target_include_directories(phase_exact_test PRIVATE src/vo src/vo_phase)
target_link_libraries(phase_exact_test PRIVATE ${OpenCV_LIBS} pthread)
