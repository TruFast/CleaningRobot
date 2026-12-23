"""Run isolated headless Gazebo cases after sourcing the built ROS workspace."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import os
from pathlib import Path
import signal
import subprocess
import time

WORLDS = ['empty_test', 'room2', 'room3']
STARTS = {'A': (0, 0, 0), 'B': (-1.0, -1.2, 1.57), 'C': (2.8, 0, 3.14)}
CASES = [(w, key) for key in STARTS for w in WORLDS]


def run(case, root, speed, timeout):
    world, key = case
    index = CASES.index(case)
    x, y, yaw = STARTS[key]
    folder = root / f'{world}_{key}'
    folder.mkdir(parents=True, exist_ok=False)
    report = folder / 'cleaning_robot' / 'runs.csv'
    env = dict(os.environ, ROS_HOME=str(folder), ROS_LOG_DIR=str(folder / 'log'),
               ROS_DOMAIN_ID=str(170 + index), GZ_PARTITION=f'clean_{os.getpid()}_{index}',
               CLEANING_VISITS=str(folder / 'visits.csv'), LP_NUM_THREADS='2')
    command = ['ros2', 'launch', 'cleaning_robot_py', 'spawn_robot.launch.py',
               'headless:=true', 'clean:=true', f'world:={world}', f'speed:={speed}',
               f'x:={x}', f'y:={y}', f'yaw:={yaw}']
    print('Starting', folder.name, flush=True)
    with (folder / 'console.log').open('w') as stream:
        process = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            started = time.monotonic()
            deadline = started + timeout
            while process.poll() is None and time.monotonic() < deadline:
                if report.exists() and report.stat().st_size:
                    break
                log = (folder / 'console.log').read_text(errors='replace')
                if 'process has died' in log:
                    break
                if time.monotonic() - started > 90 and 'Узел (' not in log:
                    print(folder.name, 'no motion after 90 seconds', flush=True)
                    break
                time.sleep(2)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(10)
    if report.exists():
        with report.open() as stream:
            print(folder.name, next(csv.DictReader(stream)), flush=True)
    else:
        print(folder.name, 'no report', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--speed', type=float, default=5.0)
    parser.add_argument('--timeout', type=int, default=1800)
    parser.add_argument('--cases', nargs='+', choices=[f'{w}_{k}' for w,k in CASES])
    args = parser.parse_args()
    selected = [c for c in CASES if not args.cases or '_'.join(c) in args.cases]
    for case in selected:
        path = args.directory / '_'.join(case)
        if path.exists():
            parser.error(f'{path} already exists. Choose a new output directory.')
    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(lambda c: run(c, args.directory.resolve(), args.speed, args.timeout), selected))
