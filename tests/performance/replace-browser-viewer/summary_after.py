"""Сводка по трём повторам после миграции: медианы и максимум задержки."""
from itertools import pairwise
from pathlib import Path
from statistics import median, quantiles
import gzip
import json
import re
import sys

runs = {}
for folder in sys.argv[1:]:
    for path in sorted(Path(folder).glob('*.jsonl*')):
        match = re.match(r'^(.+)-(\d+)\.jsonl(?:\.gz)?$', path.name)
        if not match:
            continue
        raw = gzip.decompress(path.read_bytes()) if path.suffix == ".gz" else path.read_bytes()
        rows = [r for r in map(json.loads, raw.splitlines()) if r['n'] >= 0]
        if len(rows) != 61:
            print(path.name, 'неполный прогон', len(rows))
            continue
        times = [t for row in rows for t in row['frames']]
        lag = [max(0, (b - a) * 1000 - 100) for a, b in pairwise(times)]
        rtf = [(b['clock'] - a['clock']) / (b['t'] - a['t']) for a, b in pairwise(rows)]
        cpu = [sum(p[1] for p in r['procs'].values()) for r in rows]
        rss = [sum(p[2] for p in r['procs'].values()) / 2**20 for r in rows]
        gpu = []
        for a, b in pairwise(rows):
            delta = sum(max(0, p[3].get('drm-engine-render', 0) -
                            a['procs'][pid][3].get('drm-engine-render', 0))
                        for pid, p in b['procs'].items() if pid in a['procs'])
            gpu.append(delta / 1e7 / (b['t'] - a['t']))
        runs.setdefault(match.group(1), []).append({
            'rtf': median(rtf), 'cpu': median(cpu), 'rss': median(rss),
            'gpu': median(gpu), 'p95': quantiles(lag, n=100)[94], 'max': max(lag),
            'mem': median(r['mem'] for r in rows) / 2**20,
            'swap': median(r['swap'] for r in rows) / 2**20,
        })

print('режим RTF CPU% RSS_MiB GPU% p95_ms MAX_ms Мин.память_МиБ Swap_МиБ')
for mode in sorted(runs):
    items = runs[mode]
    if len(items) != 3:
        print(mode, f'повторов: {len(items)}')
    print(mode,
          f"{median(x['rtf'] for x in items):.3f}",
          f"{median(x['cpu'] for x in items):.1f}",
          f"{median(x['rss'] for x in items):.1f}",
          f"{median(x['gpu'] for x in items):.1f}",
          f"{median(x['p95'] for x in items):.2f}",
          f"{max(x['max'] for x in items):.2f}",
          f"{median(x['mem'] for x in items):.0f}",
          f"{median(x['swap'] for x in items):.0f}")
