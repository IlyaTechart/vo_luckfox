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

set(SRC ${CMAKE_SOURCE_DIR}/../src)
add_executable(vo_desktop
    vo_desktop.cpp
    synth.cpp
    hw_stubs.cpp
    remote.cpp
    ${SRC}/vo/feature_grid.cpp
    ${SRC}/vo/motion.cpp
    ${SRC}/vo/tracker.cpp
    ${SRC}/debug/overlay.cpp
)
target_include_directories(vo_desktop PRIVATE ${CMAKE_SOURCE_DIR} ${SRC}/vo ${SRC}/debug ${SRC}/hw ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vo_desktop ${OpenCV_LIBS} pthread)
