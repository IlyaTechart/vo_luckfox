# Общая подготовка ортопары, начальное приближение KLT на RVE и уточнение по яркости.
add_executable(vo_klt ortho_lk.cpp lens.cpp ../hw/rve_lk.cpp
    ../vo_phase/tracker.cpp ../vo_phase/phase_masked.cpp ../vo_phase/frames.cpp
    ../vo_phase/phase_trace.cpp ../vo_phase/ortho.cpp)
target_compile_definitions(vo_klt PRIVATE VO_PHASE_TRACE VO_PHASE_ORTHO VO_ORTHO_KLT VO_RVE_ORTHO)
target_include_directories(vo_klt PRIVATE ${PROJECT_SOURCE_DIR}/src/vo_phase)
configure_board_tracker(vo_klt)
target_link_libraries(vo_klt PRIVATE ${MEDIA_DIR}/lib/librve.so)
