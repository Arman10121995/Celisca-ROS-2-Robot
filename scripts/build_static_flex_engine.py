#!/usr/bin/env python3
"""Build a private MuJoCo 3.12.0 library without editing the source or the Python installation."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess

SOURCE_HASH = 'dea0dbe7520a71655623f7da150bce373f861df48539c0303f4989c15c040f0d'
HOOK = Path(__file__).resolve().parents[1] / 'src/robot_lab_mujoco/vendor/static_flex/reuse.inc'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='MuJoCo 3.12.0 source directory')
    parser.add_argument('output', type=Path, help='New directory on the SSD')
    parser.add_argument('--dependencies', type=Path, help='Reuse an existing CMake build/_deps directory')
    parser.add_argument('--jobs', default=4, type=int)
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    target = Path('src/engine/engine_core_smooth.c')
    if hashlib.sha256((source / target).read_bytes()).hexdigest() != SOURCE_HASH:
        parser.error('Expected unmodified MuJoCo 3.12.0 engine_core_smooth.c')
    if output.is_relative_to(source) or output.exists() or args.jobs < 1:
        parser.error('Use a new output directory outside the source and a positive job count')
    output.mkdir(parents=True)
    env = dict(os.environ, TMPDIR=str(output))
    tree, build = output / 'source', output / 'build'
    shutil.copytree(source, tree, ignore=shutil.ignore_patterns('.git', 'build', '__pycache__'), symlinks=True)
    path = tree / target
    signature = 'void mj_flex(const mjModel* m, mjData* d) {'
    code = path.read_text()
    if path.is_symlink() or code.count(signature) != 1:
        parser.error('Unrecognized mj_flex entry point')
    path.write_text(code.replace(signature, HOOK.read_text() + '\n' + signature +
                                 '\n  if (lab_reuse(m, d)) {\n    return;\n  }'))
    flags = ['-DCMAKE_BUILD_TYPE=Release', '-DMUJOCO_BUILD_SIMULATE=OFF',
             '-DMUJOCO_BUILD_TESTS=OFF', '-DMUJOCO_BUILD_EXAMPLES=OFF']
    if args.dependencies:
        flags.append('-DFETCHCONTENT_FULLY_DISCONNECTED=ON')
        for dep in sorted(args.dependencies.resolve().glob('*-src')):
            flags.append(f'-DFETCHCONTENT_SOURCE_DIR_{dep.name[:-4].upper()}={dep}')
    subprocess.run(['cmake', '-S', tree, '-B', build, *flags], check=True, env=env)
    subprocess.run(['cmake', '--build', build, '--target', 'mujoco', '--parallel', str(args.jobs)],
                   check=True, env=env)
    lib = build / 'lib/libmujoco.so.3.12.0'
    print(lib, hashlib.sha256(lib.read_bytes()).hexdigest())


if __name__ == '__main__':
    main()
