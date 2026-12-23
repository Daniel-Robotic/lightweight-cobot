"""Показатели по отдельным прогонам, без прогрева."""
from pathlib import Path
from statistics import median, quantiles
from itertools import pairwise
import json
import gzip
import sys

for folder in sys.argv[1:]:
    for path in sorted(Path(folder).glob('*.jsonl*')):
        raw = gzip.decompress(path.read_bytes()) if path.suffix == ".gz" else path.read_bytes()
        rows = [r for r in map(json.loads,raw.splitlines()) if r['n'] >= 0]
        if len(rows) != 61:
            print(path.stem, 'неполный прогон', len(rows))
            continue
        times = [t for row in rows for t in row['frames']]
        lag = [max(0,(b-a)*1000-100) for a,b in pairwise(times)]
        rtf = [(b['clock']-a['clock'])/(b['t']-a['t']) for a,b in pairwise(rows)]
        cpu = [sum(p[1] for p in r['procs'].values()) for r in rows]
        rss = [sum(p[2] for p in r['procs'].values())/2**20 for r in rows]
        gpu = []
        for a,b in pairwise(rows):
            delta = sum(max(0, p[3].get('drm-engine-render',0) -
                            a['procs'][pid][3].get('drm-engine-render',0))
                        for pid,p in b['procs'].items() if pid in a['procs'])
            gpu.append(delta/1e7/(b['t']-a['t']))
        print(path.stem, 'RTF CPU% RSS_MiB GPU_render% p95_ms max_ms',
              *[round(x,3) for x in (median(rtf),median(cpu),median(rss),median(gpu),
                                     quantiles(lag,n=100)[94],max(lag))])
        for key,(n,size) in sorted(rows[-1]['ws'].items()):
            n0,size0 = rows[0]['ws'].get(key,[0,0])
            dt = rows[-1]['t'] - rows[0]['t']
            print(key,round((n-n0)/dt,3),'Гц',round((size-size0)/dt),'Б/с')
