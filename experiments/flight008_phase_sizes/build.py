"""Собрать тестовый драйвер тем же компилятором и с теми же объектными файлами, что Release vo."""
import json, shlex, subprocess, sys
from pathlib import Path
here=Path(__file__).resolve().parent
build=here.parents[1]/'build'
cmd=shlex.split(next(r['command'] for r in json.loads((build/'compile_commands.json').read_text()) if r['file'].endswith('/vo_main.cpp')))
phase_build=build/'src/vo_phase'
link=shlex.split((phase_build/'CMakeFiles/vo_phase.dir/link.txt').read_text())
src=here/(sys.argv[1]+'.cpp')
args=cmd[:cmd.index('-o')]+['-c',str(src),'-o',sys.argv[2]+'.o']
subprocess.run(args,cwd=build,check=True)
objects=[str(phase_build/s) for s in link if s.endswith('.o') and not s.endswith('vo_main.cpp.o')]
subprocess.run([*link[:next(i for i,s in enumerate(link) if s.endswith('.o'))],sys.argv[2]+'.o',*objects,'-o',sys.argv[2],*link[link.index('-o')+2:]],cwd=build,check=True)
