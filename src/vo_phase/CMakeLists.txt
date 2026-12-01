# Полевой процесс фазовой одометрии.
add_executable(vo_phase tracker.cpp phase_masked.cpp frames.cpp)
configure_board_tracker(vo_phase)
