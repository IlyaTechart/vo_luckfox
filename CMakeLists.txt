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

# vo: visual odometry. Sources by folder:
#   src/app   - programs (main loop)
#   src/hw    - board hardware: camera (V4L2), RGA, RVE, H.264 encoder (the only place with Rockchip code)
#   src/vo    - odometry algorithm
#   src/debug - debug output (overlay drawing)
set(VO_SOURCES
    src/app/vo_main.cpp
    src/hw/camera.cpp
    src/hw/rga_prep.cpp
    src/hw/rve_lk.cpp
    src/hw/h264enc.cpp
    src/vo/feature_grid.cpp
    src/vo/motion.cpp
    src/vo/tracker.cpp
    src/debug/overlay.cpp
)
add_executable(vo ${VO_SOURCES})
target_include_directories(vo PRIVATE src/hw src/vo src/debug
                           ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(vo ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librga.so
                      ${MEDIA_DIR}/lib/librve.so pthread)
# rockit and its libraries are in /oem/usr/lib on the board
target_link_options(vo PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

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

# Замер скорости поиска точек (feature_grid) на кадре с камеры: части, detect_w, потоки OpenCV
add_executable(fill_bench tools/fill_bench.cpp src/vo/feature_grid.cpp)
target_include_directories(fill_bench PRIVATE src/vo)
target_link_libraries(fill_bench ${OpenCV_LIBS} pthread)

# vo_synth: ПК-стенд (desktop/vo_desktop.cpp + synth.cpp) на плате — синтетический пролёт над снимком,
# но KLT считает аппаратный RVE, как в vo. Запуск с ПК: scripts/synth_board.sh
add_executable(vo_synth desktop/vo_desktop.cpp desktop/synth.cpp desktop/remote.cpp
               src/vo/feature_grid.cpp src/vo/motion.cpp src/vo/tracker.cpp src/debug/overlay.cpp
               src/hw/rve_lk.cpp src/hw/rga_prep.cpp src/hw/h264enc.cpp)
target_compile_definitions(vo_synth PRIVATE VO_BOARD)
target_include_directories(vo_synth PRIVATE desktop src/hw src/vo src/debug
                           ${MEDIA_DIR}/include ${MEDIA_DIR}/include/rockive)
target_link_libraries(vo_synth ${OpenCV_LIBS} ${MEDIA_DIR}/lib/librockit.so ${MEDIA_DIR}/lib/librga.so
                      ${MEDIA_DIR}/lib/librve.so pthread)
target_link_options(vo_synth PRIVATE -Wl,-rpath,/oem/usr/lib -Wl,--allow-shlib-undefined)

# Замер приёма кадров по сети (TCP без шифрования): кадров/с, Мбит/с, загрузка процессора. Отправитель: tools/tcp_send.py
add_executable(tcp_bench tools/tcp_bench.cpp)
