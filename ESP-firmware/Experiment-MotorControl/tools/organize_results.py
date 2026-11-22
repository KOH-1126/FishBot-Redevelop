#!/usr/bin/env python3
"""Copy experiment data into a dated archive, verify hashes, generate stage summaries.
Raw captures remain untouched. No Wi-Fi credentials or firmware binaries are archived.
"""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import statistics

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'captures'
DEST = ROOT / 'data' / '2026-11-15'


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    (DEST / 'raw').mkdir(parents=True, exist_ok=True)
    (DEST / 'figures').mkdir(exist_ok=True)
    manifest = []
    for path in sorted(SOURCE.iterdir()):
        if path.suffix not in ('.csv', '.json', '.png') or not path.is_file():
            continue
        output = DEST / ('figures' if path.suffix == '.png' else 'raw') / path.name
        shutil.copy2(path, output)
        digest = sha256(path)
        if digest != sha256(output):
            raise RuntimeError('Archive hash mismatch: ' + path.name)
        manifest.append(dict(source=str(path.relative_to(ROOT)), archived=str(output.relative_to(DEST)),
                             bytes=path.stat().st_size, sha256=digest))
    sessions, stages = [], []
    for path in sorted((DEST / 'raw').glob('*.csv')):
        metadata = path.with_suffix('.json')
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(path.open())]
        if not rows:
            continue
        seq = [int(row['sequence']) for row in rows]
        session = dict(name=path.stem, frames=len(rows), columns=len(rows[0]),
                       sequence_gaps=sum(max(0, b-a-1) for a, b in zip(seq, seq[1:])),
                       counter_resets=sum(b < a for a, b in zip(seq, seq[1:])),
                       faults=sorted({int(row['fault']) for row in rows}))
        sessions.append(session)
        if not metadata.exists():
            continue
        meta = json.loads(metadata.read_text())
        if not isinstance(meta, dict):
            continue
        for stage in meta.get('stages', []):
            if 'end_host_time_s' not in stage:
                continue
            part = [r for r in rows if stage['start_host_time_s'] <= r['host_time_s'] <= stage['end_host_time_s']]
            if not part or not any(abs(r['target_left_mps']) + abs(r['target_right_mps']) +
                                   abs(r['duty_left_pct']) + abs(r['duty_right_pct']) > 0 for r in part):
                continue
            last = [r for r in part if r['host_time_s'] >= stage['end_host_time_s'] - 1]
            for wheel in ('left', 'right'):
                velocity = [r[f'speed_{wheel}_mps'] for r in last]
                target = last[-1][f'target_{wheel}_mps']
                stages.append(dict(session=path.stem, stage=stage['label'], wheel=wheel,
                    target_mps=target, last1s_mean_mps=statistics.mean(velocity),
                    last1s_rms_error_mps=statistics.mean((v-target)**2 for v in velocity)**.5,
                    last1s_std_mps=statistics.pstdev(velocity),
                    stage_min_mps=min(r[f'speed_{wheel}_mps'] for r in part),
                    stage_max_mps=max(r[f'speed_{wheel}_mps'] for r in part),
                    last1s_mean_duty_pct=statistics.mean(r[f'duty_{wheel}_pct'] for r in last),
                    duty_limit_pct=last[-1]['duty_limit_pct'],
                    ramp_rate_mps2=last[-1].get('ramp_rate_mps2', 0.0)))
    (DEST / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    (DEST / 'sessions.json').write_text(json.dumps(sessions, indent=2) + '\n')
    (DEST / 'stage_summary.json').write_text(json.dumps(stages, indent=2) + '\n')
    with (DEST / 'stage_summary.csv').open('w', newline='') as stream:
        if stages:
            writer = csv.DictWriter(stream, fieldnames=list(stages[0]))
            writer.writeheader()
            writer.writerows(stages)
    print(f'Archived and SHA-256 verified {len(manifest)} files; {len(sessions)} sessions; {len(stages)} wheel-stage summaries.')


if __name__ == '__main__':
    main()
