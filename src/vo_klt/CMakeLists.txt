# Полевой процесс KLT с аппаратным RVE и программным режимом OpenCV.
add_executable(vo_klt tracker.cpp lens.cpp frames.cpp conditions.cpp feature_grid.cpp motion.cpp
    ${PROJECT_SOURCE_DIR}/src/hw/rve_lk.cpp ${PROJECT_SOURCE_DIR}/src/hw/rve_corners.cpp)
configure_board_tracker(vo_klt)
target_link_libraries(vo_klt PRIVATE ${MEDIA_DIR}/lib/librve.so)
