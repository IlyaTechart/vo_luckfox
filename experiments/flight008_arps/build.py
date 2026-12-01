"""Собрать локальные копии трекера и драйвера для бортового сравнения ФК и ARPS."""
from pathlib import Path
import json
import shlex
import subprocess
import sys

here = Path(__file__).resolve().parent
root = here.parents[1]
build = root / "build"
work = Path(sys.argv[1]).resolve()
src = root / "src/vo"
original = here.parent / "flight008_phase_sizes"
work.mkdir(exist_ok=True)
(work / "qqqlab_arps.h").write_bytes((here / "qqqlab_arps.h").read_bytes())

def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f"Исходный код изменился: {old}")
    return source.replace(old, new)

header = replace_once((src / "phase_masked.h").read_text(), "struct MaskedPhaseState {",
                      "struct MaskedPhaseState {\n    cv::Point arps_prior{}; ///< Последний целочисленный сдвиг ARPS.")
(work / "phase_masked.h").write_text(header)
phase = (src / "phase_masked.cpp").read_text()
phase = replace_once(phase, '#include "phase_masked.h"', '#include "phase_masked.h"\n#include "qqqlab_arps.h"')
phase = replace_once(phase, "    result=MaskedPhaseResult();", """    result=MaskedPhaseResult();
    if (state.width == 240) prediction = {}; // ARPS использует предыдущий сдвиг как точку поиска.""")
start = "            phase_correlate(state.previous(roi)"
end = "result.psr>=state.min_psr;"
at = phase.index(start)
last = phase.index(end, at) + len(end)
phase = phase[:at] + """            if (state.width == 240) {
                constexpr int p = BM_PMAX;
                if (roi.width > 2*p && roi.height > 2*p) {
                    cv::Mat a = state.previous(roi), b = aligned(roi);
                    CV_Assert(a.step == b.step && a.step == 240);
                    int8_t dx = state.arps_prior.x, dy = state.arps_prior.y;
                    bm_ARPS(a.step, a.data, b.data, p, p, roi.width-2*p, roi.height-2*p, 2, p, &dx, &dy);
                    state.arps_prior = cv::Point(dx, dy);
                    result.delta = {dx * (double)gray.cols/state.width, dy * (double)gray.rows/height};
                    result.accepted = 1; // У исходного ARPS нет порога уверенности.
                    result.response = 1;
                }
            } else {
""" + phase[at:last] + "\n            }" + phase[last:]
(work / "phase_masked.cpp").write_text(phase)
tracker = replace_once((src / "tracker.cpp").read_text(), "if (result.ready && (!result.accepted || had_gap))",
                       "if (tp_.phase_width != 240 && result.ready && (!result.accepted || had_gap))")
(work / "tracker.cpp").write_text(tracker)

driver = (original / "replay_board.cpp").read_text()
driver = replace_once(driver, "width!=128", "width!=240")
driver = replace_once(driver, 'fopen(("copy"+std::to_string(width)+".bin").c_str(),"rb")', "stdin")
(work / "replay_board.cpp").write_text(driver)

commands = json.loads((build / "compile_commands.json").read_text())
command = shlex.split(next(c["command"] for c in commands if c["file"].endswith("/vo_main.cpp")))
phase_build = build / "src/vo_phase"
link = shlex.split((phase_build / "CMakeFiles/vo_phase.dir/link.txt").read_text())
compiled = []
for unit in ("phase_masked", "tracker", "replay_board"):
    obj = str(work / (unit + ".o"))
    subprocess.run(command[:command.index("-o")] + ["-c", str(work / (unit+".cpp")), "-o", obj], cwd=build, check=True)
    compiled.append(obj)
objects = [str(phase_build / s) for s in link if s.endswith(".o") and Path(s).name not in ("phase_masked.cpp.o","tracker.cpp.o","vo_main.cpp.o")]
first_obj = next(i for i,s in enumerate(link) if s.endswith(".o"))
subprocess.run(link[:first_obj] + compiled + objects + ["-o", str(work / "replay")] + link[link.index("-o")+2:], cwd=build, check=True)
