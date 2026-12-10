"""Launch fresh Webots instances against a temporary, instrumented project."""
import argparse
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def run_once(executable, capture_dir):
    with tempfile.TemporaryDirectory(prefix='parking-m2-') as temp:
        project = Path(temp)
        for folder in ('assets', 'controllers', 'protos', 'worlds'):
            shutil.copytree(ROOT / folder, project / folder, ignore=shutil.ignore_patterns('__pycache__', '*.wbproj'))
        observer = project / 'controllers' / 'observer'
        shutil.copytree(ROOT / 'tests' / 'observer', observer)
        world = project / 'worlds' / 'smart_parking.wbt'
        with world.open('a', encoding='utf-8') as stream:
            capture_args = 'controllerArgs [ "--capture" ]' if capture_dir else ''
            stream.write('\nRobot { name "M2 test observer" supervisor TRUE controller "observer" '
                         f'window "<none>" {capture_args} }}\n')
        mode = 'realtime' if capture_dir else 'fast'
        args = [executable, '--batch', '--stdout', '--stderr', f'--mode={mode}', str(world)]
        # Keep the real console visible and allow time for first-launch shader compilation.
        proc = subprocess.Popen(args, start_new_session=(os.name != 'nt'))
        try:
            code = proc.wait(timeout=240)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            if os.name == 'nt':
                subprocess.run(['taskkill', '/pid', str(proc.pid), '/t', '/f'], check=False)
            else:
                os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=15)
            raise
        result = observer / 'passed.json'
        if code or not result.is_file():
            raise SystemExit(f'Webots returned {code}. The observer did not confirm a successful run.')
        if capture_dir:
            capture_dir.mkdir(parents=True, exist_ok=True)
            for name in ('entrance.png', 'parked.png'):
                shutil.copyfile(observer / name, capture_dir / name)
        print(result.read_text(encoding='utf-8'), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', default='webots', help='Webots executable name or full path')
    parser.add_argument('--runs', type=int, default=3)
    parser.add_argument('--capture', type=Path, help='Save entrance.png and parked.png from the first run')
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be positive')
    if not shutil.which(args.webots):
        parser.error('Set --webots to the installed Webots executable')
    for index in range(args.runs):
        print(f'Webots run {index + 1}/{args.runs}', flush=True)
        run_once(args.webots, args.capture if index == 0 else None)


if __name__ == '__main__':
    main()
