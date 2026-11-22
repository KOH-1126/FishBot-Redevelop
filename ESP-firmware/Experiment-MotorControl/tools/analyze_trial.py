#!/usr/bin/env python3
"""Summarize a recorded trial; optional --plot uses matplotlib."""
import csv,json,sys,statistics
from pathlib import Path
base=Path(sys.argv[1])
rows=list(csv.DictReader(base.with_suffix('.csv').open()))
for row in rows:
 for key in row:row[key]=float(row[key])
meta=json.loads(base.with_suffix('.json').read_text())
result=[]
for stage in meta['stages']:
 if not stage['label'].startswith(('left_target','right_target','both_target')):continue
 data=[r for r in rows if stage['start_host_time_s']<=r['host_time_s']<=stage['end_host_time_s']]
 end=[r for r in data if r['host_time_s']>=stage['end_host_time_s']-1]
 wheels=['left','right'] if stage['label'].startswith('both') else [stage['label'].split('_')[0]]
 for wheel in wheels:
  target=data[-1][f'target_{wheel}_mps']
  speeds=[r[f'speed_{wheel}_mps'] for r in end]
  rms=statistics.mean((v-target)**2 for v in speeds)**.5
  band=max(.005,abs(target)*.05)
  settle=None
  for index,r in enumerate(data):
   if all(abs(x[f'speed_{wheel}_mps']-target)<=band for x in data[index:]):
    settle=r['host_time_s']-stage['start_host_time_s'];break
  item=dict(stage=stage['label'],wheel=wheel,target=target,mean=statistics.mean(speeds),rms=rms,std=statistics.pstdev(speeds),min=min(r[f'speed_{wheel}_mps'] for r in data),max=max(r[f'speed_{wheel}_mps'] for r in data),duty_mean=statistics.mean(r[f'duty_{wheel}_pct'] for r in end),settle_5pct_or_5mm=settle)
  result.append(item)
  print(json.dumps(item))
seq=[int(r['sequence']) for r in rows]
print('frames',len(rows),'gaps',sum(max(0,b-a-1) for a,b in zip(seq,seq[1:])),'faults',sorted(set(r['fault'] for r in rows)))
base.with_name(base.name+'_metrics.json').write_text(json.dumps(result,indent=2))
if '--plot' in sys.argv:
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 fig,ax=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
 t0=rows[0]['host_time_s'];t=[r['host_time_s']-t0 for r in rows]
 for index,wheel in enumerate(['left','right']):
  ax[index].plot(t,[r[f'target_{wheel}_mps'] for r in rows],'--',color='#e28a16',label='Target')
  if f'reference_{wheel}_mps' in rows[0]:
   ax[index].plot(t,[r[f'reference_{wheel}_mps'] for r in rows],':',color='#29823b',label='Internal reference')
  ax[index].plot(t,[r[f'speed_{wheel}_mps'] for r in rows],color='#1876b9',label='Measured (filtered)')
  ax[index].set_ylabel(wheel.title()+' speed (m/s)');ax[index].grid(alpha=.25);ax[index].legend(loc='upper right')
 for wheel,color in [('left','#1876b9'),('right','#ba3f75')]:
  ax[2].plot(t,[r[f'duty_{wheel}_pct'] for r in rows],label=wheel.title(),color=color)
 ax[2].set_ylabel('PWM duty (%)');ax[2].set_xlabel('Elapsed time (s)');ax[2].grid(alpha=.25);ax[2].legend(loc='upper right')
 condition=meta['plan'].get('condition', 'ground' if meta['plan']['name'].startswith('ground') else 'suspended wheels')
 fig.suptitle(meta['plan']['name']+' | '+condition+' | '+', '.join(meta['plan'].get('setup',[])))
 fig.savefig(base.with_suffix('.png'),dpi=150)
 print('plot',base.with_suffix('.png'))
