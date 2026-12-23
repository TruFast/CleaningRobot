"""Combine measurements with the independent reference, render a local HTML report."""
import argparse
import base64
import csv
import gzip
import io
import json
from pathlib import Path
from statistics import mean

import numpy as np
from PIL import Image

from reference import evaluate
from run import CASES, STARTS

PALETTE = np.array([[36, 55, 66], [154, 168, 175], [221, 78, 71],
                    [68, 182, 152], [245, 188, 87]], dtype='uint8')


def read_case(folder, world, key):
    with (folder / 'cleaning_robot' / 'runs.csv').open() as stream:
        measured, = list(csv.DictReader(stream))
    path = folder / 'visits.csv'
    with path.open() if path.exists() else gzip.open(path.with_suffix('.csv.gz'), 'rt') as stream:
        visits = [tuple(map(int, row)) for row in list(csv.reader(stream))[1:]]
    reference, image = evaluate(world, STARTS[key], visits)
    x, y, yaw = STARTS[key]
    row = dict(world=world, start=key, x=x, y=y, yaw=yaw, status=measured['status'],
               **reference, duration_s=float(measured['duration_s']),
               distance_m=float(measured['distance_m']),
               planned=int(measured['planned_contacts']),
               unexpected=int(measured['unexpected_contacts']),
               map_m2=float(measured['accessible_m2']),
               map_clean_m2=float(measured['cleaned_m2']),
               map_pct=float(measured['coverage_pct']) if measured['coverage_pct'] else None,
               date=measured['date'])
    buf = io.BytesIO()
    Image.fromarray(PALETTE[image]).save(buf, format='PNG')
    return row, base64.b64encode(buf.getvalue()).decode()


def minutes(seconds):
    m, s = divmod(round(seconds), 60)
    return f'{m}:{s:02d}'


def render(root, output):
    output.mkdir(exist_ok=True, parents=True)
    records, maps = [], []
    for world, key in CASES:
        row, picture = read_case(root / f'{world}_{key}', world, key)
        records.append(row)
        maps.append(picture)
    with (output / 'summary.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0].keys())
        writer.writeheader()
        writer.writerows(records)
    complete = [r for r in records if r['status'] == 'completed']
    lines = ['# Результаты уборки в Gazebo', '',
             '[Карты проходов и сравнение запусков](report.html) · [Все показатели в CSV](summary.csv)', '',
             f'Завершено {len(complete)} из {len(records)} запусков. Время дано по часам симуляции.', '',
             '| Мир | Старт | Статус | Доступно, м² | Убрано, м² | Покрытие | Повторы¹ | Время | Путь, м | Касания² |',
             '|---|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in records:
        status = 'завершено' if r['status'] == 'completed' else 'прервано'
        lines.append('| {world} | {start} | '.format(**r) +
                     f"{status} | {r['reference_m2']:.2f} | {r['covered_m2']:.2f} | "
                     f"{r['coverage_pct']:.2f}% | {r['repeat_pct']:.2f}% | {minutes(r['duration_s'])} | "
                     f"{r['distance_m']:.1f} | {r['planned']} / {r['unexpected']} |")
    lines += ['', '¹ Доля обработанного пола, пройденного минимум дважды.',
              '² Срабатывания бампера, запланированные / внеплановые. Удары боковой частью корпуса не измеряются.',
              '', '## Стартовые позы', '',
              '| Старт | X, м | Y, м | Угол, рад |', '|---|---:|---:|---:|']
    lines += [f'| {key} | {x} | {y} | {yaw} |' for key, (x,y,yaw) in STARTS.items()]
    if complete:
        lines += ['', '## По завершённым запускам', '']
        for world in dict.fromkeys(r['world'] for r in records):
            group = [r for r in complete if r['world'] == world]
            if group:
                lines.append(f"- **{world}** ({len(group)}/3) — среднее покрытие "
                             f"{mean(r['coverage_pct'] for r in group):.2f}%, "
                             f"повторы {mean(r['repeat_pct'] for r in group):.2f}%, "
                             f"время {minutes(mean(r['duration_s'] for r in group))}.")
    lines += ['', 'Для покрытия используется геометрия SDF. Поля `map_*` в CSV дают оценку самого робота. '
              'Завершение маршрута означает исчерпание целей, но не гарантирует 100% покрытия.',
              '', '[Методика и команды повторного запуска](../README.md)']
    (output / 'README.md').write_text('\n'.join(lines) + '\n')
    template = Path(__file__).with_name('report.html.in').read_text()
    html = template.replace('__RECORDS__', json.dumps(records)).replace('__MAPS__', json.dumps(maps))
    (output / 'report.html').write_text(html)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    render(args.root, args.output)
