# Пространственная ZNCC на тех же ортопарах, что ФК и KLT.
add_executable(vo_ccorr ortho_zncc.cpp ../vo_klt/lens.cpp
    ../vo_phase/tracker.cpp ../vo_phase/phase_masked.cpp ../vo_phase/frames.cpp
    ../vo_phase/phase_trace.cpp ../vo_phase/ortho.cpp)
target_compile_definitions(vo_ccorr PRIVATE VO_PHASE_TRACE VO_PHASE_ORTHO VO_ORTHO_ZNCC)
target_include_directories(vo_ccorr PRIVATE ${PROJECT_SOURCE_DIR}/src/vo_phase)
configure_board_tracker(vo_ccorr)
