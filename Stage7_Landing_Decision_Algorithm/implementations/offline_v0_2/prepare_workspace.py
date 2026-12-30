"""Prepare a fresh offline workspace from the verified Stage 6 release."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import zipfile

BASELINE_SHA256 = '923ca7122d5907c8218b4b5e58de0942dbdfd364cae2e688ca7e77763f9070fc'


def prepare(archive, destination, implementation):
    if destination.exists():
        raise ValueError('Destination exists. Choose a new empty workspace path.')
    if hashlib.sha256(archive.read_bytes()).hexdigest() != BASELINE_SHA256:
        raise ValueError('Stage 6 archive SHA-256 does not match the tested baseline.')
    patch_program = shutil.which('patch')
    if patch_program is None:
        raise RuntimeError('Install the patch utility before preparing the workspace.')
    with zipfile.ZipFile(archive) as source:
        if source.testzip() is not None:
            raise ValueError('Damaged baseline archive.')
        entries = []
        for entry in source.infolist():
            if '/source/' not in entry.filename or entry.is_dir():
                continue
            relative = Path(entry.filename.split('/source/', 1)[1])
            target = (destination / relative).resolve()
            if not target.is_relative_to(destination.resolve()):
                raise ValueError('Archive entry escapes the workspace.')
            entries.append((entry, target))
        if not entries:
            raise ValueError('Baseline source directory missing.')
        destination.mkdir(parents=True)
        for entry, target in entries:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(source.read(entry))
    patch = (implementation / 'stage5_terminal_constraints.patch').read_bytes()
    subprocess.run([patch_program, '-p1', '--dry-run'], input=patch, cwd=destination, check=True)
    subprocess.run([patch_program, '-p1'], input=patch, cwd=destination, check=True)
    ignore = shutil.ignore_patterns('__pycache__', '*.pyc')
    shutil.copytree(implementation / 'stage7', destination / 'stage7', ignore=ignore)
    shutil.copytree(implementation / 'tests', destination / 'tests_stage7', ignore=ignore)
    shutil.copyfile(implementation / 'benchmark_optimization.py', destination / 'benchmark_optimization.py')
    print('Prepared offline source at', destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--dest', type=Path, required=True)
    args = parser.parse_args()
    prepare(args.baseline.resolve(), args.dest.resolve(), Path(__file__).resolve().parent)


if __name__ == '__main__':
    main()
