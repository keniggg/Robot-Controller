"""Build the isolated driver using the approved Catkin toolchain and generated headers."""
import json
from pathlib import Path
import shlex
import subprocess

trial = Path(__file__).resolve().parent
root = trial.parents[1] / '.worktrees/protocol-v3-upgrade'
source = root / 'src/real-arm/alicia_d_driver'
cmake = root / 'build/real-arm/alicia_d_driver/CMakeFiles/alicia_d_driver_node.dir'
flags = dict(line.split(' = ', 1) for line in (cmake / 'flags.make').read_text().splitlines() if ' = ' in line)
compiler = ['/usr/bin/c++'] + shlex.split(flags['CXX_FLAGS']) + shlex.split(flags['CXX_DEFINES'])
compiler += ['-I' + str(trial / 'include')] + shlex.split(flags['CXX_INCLUDES'])
compiler += ['-iquote', str(source / 'include/alicia_d_driver')]
objects = []
commands = []
for name in ('alicia_d_driver_node.cpp', 'serial_communicator.cpp', 'gripper_stroke_snapshot.cpp'):
    path = (trial if name == 'alicia_d_driver_node.cpp' else source) / 'src' / name
    output = str(trial / (path.stem + '.o'))
    command = compiler + ['-c', str(path), '-o', output]
    subprocess.run(command, check=True, timeout=120)
    objects.append(output)
    commands.append(command)
link = shlex.split((cmake / 'link.txt').read_text())
replacements = [i for i, value in enumerate(link) if value.endswith('.o')]
assert len(replacements) == len(objects)
for i, file in zip(replacements, objects):
    link[i] = file
link[link.index('-o') + 1] = str(trial / 'alicia_d_driver_single_hold_candidate')
subprocess.run(link, check=True, timeout=60)
commands.append(link)
(trial / 'build_commands.json').write_text(json.dumps(commands, indent=2) + '\n')
print('candidate linked successfully')
