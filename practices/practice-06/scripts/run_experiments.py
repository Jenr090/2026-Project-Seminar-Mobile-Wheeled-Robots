#!/usr/bin/env python3
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time


def stop(launch):
    for sig, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(launch.pid, sig)
        except ProcessLookupError:
            pass
        try:
            launch.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue


def run_trial(folder, rviz, mode):
    with (folder / 'launch.log').open('w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'nav2_variant12', 'spawn_robot.launch.py',
             f'use_rviz:={str(rviz).lower()}', f'mode:={mode}'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            with (folder / 'experiment.log').open('w') as output:
                with subprocess.Popen(['ros2', 'run', 'nav2_variant12', 'experiment', str(folder)],
                                      stdout=output, stderr=subprocess.STDOUT) as experiment:
                    deadline = time.monotonic() + 510
                    while experiment.poll() is None:
                        if launch.poll() is not None or time.monotonic() >= deadline:
                            experiment.terminate()
                            try:
                                experiment.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                experiment.kill()
                            return False
                        time.sleep(0.25)
                    return experiment.returncode == 0
        finally:
            stop(launch)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--runs', choices=(1, 5), type=int, default=5)
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--mode', choices=('realtime', 'fast'), default='realtime')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)

    results = []
    for index in range(1, args.runs + 1):
        folder = args.output / f'run-{index:02}'
        folder.mkdir()
        passed = run_trial(folder, args.rviz, args.mode)
        results.append(passed)
        print(f'{folder}: {"успех" if passed else "ошибка"}', flush=True)
    raise SystemExit(0 if all(results) else 1)


if __name__ == '__main__':
    main()
