#!/usr/bin/env python3
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('series', type=Path)
    series = parser.parse_args().series
    map_file = Path(__file__).resolve().parents[1] / 'maps/digits.yaml'
    config = yaml.safe_load(map_file.read_text())
    with Image.open(map_file.parent / config['image']) as image:
        occupancy = image.convert('L')
    x, y, _ = config['origin']
    resolution = config['resolution']
    extent = (x, x + occupancy.width * resolution, y, y + occupancy.height * resolution)
    runs = sorted(series.glob('run-*'))
    if len(runs) not in (1, 5):
        parser.error('Ожидается один заезд или серия из пяти заездов')
    fig, axes = plt.subplots(1 if len(runs) == 1 else 2, 1 if len(runs) == 1 else 3,
                             figsize=(7, 6) if len(runs) == 1 else (14, 9), squeeze=False)
    summaries = []
    for run, ax in zip(runs, axes.flat):
        ax.imshow(occupancy, extent=extent, cmap='gray', vmin=0, vmax=255, origin='upper')
        if not (run / 'summary.json').exists():
            ax.set_title(f'{run.name} · запуск прерван')
            continue
        data = json.loads((run / 'summary.json').read_text())
        summaries.append(data)
        route = [(1.0, 0.0), *data['route']]
        ax.plot(*zip(*route), 'o--', color='tab:orange', label='Маршрут')
        with (run / 'trajectory.csv').open() as stream:
            path = [(float(row['x']), float(row['y'])) for row in csv.DictReader(stream)]
        if path:
            ax.plot(*zip(*path), color='tab:blue', label='Траектория GT')
        for index, (gx, gy) in enumerate(data['route'], 1):
            ax.annotate(index, (gx, gy), xytext=(5, 5), textcoords='offset points')
        ax.set(xlabel='X, м', ylabel='Y, м', aspect='equal',
               title=f'{run.name} · {"успех" if data["success"] else "ошибка"}')
        ax.legend(loc='lower right')
    for ax in list(axes.flat)[len(runs):]:
        ax.remove()
    fig.tight_layout()
    fig.savefig(series / 'trajectories.png', dpi=160)
    lines = ['| Заезд | Статус | Шаги с контактом |', '|---|---|---:|']
    for run in runs:
        file = run / 'summary.json'
        data = json.loads(file.read_text()) if file.exists() else {}
        contacts = data.get('contact_steps')
        status = 'Успех' if data.get('success') else 'Ошибка'
        lines.append(f'| {run.name} | {status} | {contacts if contacts is not None else "—"} |')
    if len(summaries) == 5:
        lines.extend(('', '| Точка | Среднее время, с |', '|---|---:|'))
        for index, values in enumerate(zip(*(row['arrival_seconds'] for row in summaries)), 1):
            average = f'{mean(values):.2f}' if None not in values else '—'
            lines.append(f'| {index} | {average} |')
    (series / 'summary.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
