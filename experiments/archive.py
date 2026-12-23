"""Archive only measurements and events, keeping the per-run ROS logs local."""
import argparse
import gzip
from pathlib import Path
import shutil

from run import CASES


def archive(source, target):
    target.mkdir(parents=True, exist_ok=False)
    for world, key in CASES:
        case = f'{world}_{key}'
        folder = source / case
        dest = target / case
        (dest / 'cleaning_robot').mkdir(parents=True)
        shutil.copyfile(folder / 'cleaning_robot/runs.csv', dest / 'cleaning_robot/runs.csv')
        (dest / 'visits.csv.gz').write_bytes(gzip.compress((folder / 'visits.csv').read_bytes(), mtime=0))
        messages = []
        log = next((folder / 'log').glob('python3_*.log'), folder / 'console.log')
        for line in log.read_text(errors='replace').splitlines():
            if '[cleaning_controller]:' in line and 'Узел (' not in line and 'Отчёт сохранён' not in line:
                messages.append(line)
        (dest / 'events.txt').write_text('\n'.join(messages) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('target', type=Path)
    args = parser.parse_args()
    archive(args.source, args.target)
