# Полевой процесс фазовой одометрии.
add_executable(vo_phase tracker.cpp phase_masked.cpp frames.cpp phase_trace.cpp ortho.cpp inertial_track.cpp inertial_core.c
    ../../third_party/bitcraze_ekf/kalman_core.c ../vo_klt/lens.cpp)
target_compile_definitions(vo_phase PRIVATE VO_PHASE_TRACE VO_PHASE_ORTHO)
target_include_directories(vo_phase PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
configure_board_tracker(vo_phase)
