add_executable(vo_ccorr ccorr.cpp ../vo_phase/tracker.cpp ../vo_phase/phase_masked.cpp ../vo_phase/frames.cpp)
target_compile_definitions(vo_ccorr PRIVATE VO_USE_CCORR)
target_include_directories(vo_ccorr PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
configure_board_tracker(vo_ccorr)
