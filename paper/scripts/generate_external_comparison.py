#!/usr/bin/env python3
"""MDPI external comparison: archived runs only; last sampled planning map.
Archetype: two aligned comparison panels. Bars: means; dots: individual replays.
CSMUL n=1 has no uncertainty estimate. No hypothesis tests are performed.
"""
import csv
import os
import sys
from pathlib import Path
import numpy as np
import yaml
os.environ.setdefault('MPLCONFIGDIR', '/tmp/mdpi-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'paper/figures'
DATA = ROOT / 'paper_data' / 'experiment_data_bundle' / 'tables'
DATA.mkdir(exist_ok=True)
rows = []
for seq in ['static_0', 'dynamics_0']:
    old = 'static0' if seq == 'static_0' else 'dynamics0_heavy_dynamic'
    batch = '20261124_130159' if seq == 'static_0' else '20261124_130203'
    day = '20261202' if seq == 'static_0' else '20261203'
    groups = [
        ('Proposed', ROOT/'paper_data/experiment_data_bundle/run_records', [f'lilocbench_{old}_P_seed{i:04}' for i in range(1,4)]),
        ('Stefanini (2022)', ROOT/'experiments/results', [f'lilocbench_comparison_{batch}_stefanini_{seq}_seed{i:04}' for i in range(1,4)]),
        ('CSMUL backend', ROOT/'experiments/results', [f'csmul_full_{day}_csmul_{seq}_seed0001'])]
    hashes = set()
    for method, base, runs in groups:
        for run in runs:
            path = base/run
            manifest = yaml.safe_load((path/'manifest.yaml').read_text())
            digest = next(f['sha256'] for f in manifest['files'] if f['role']=='input')
            hashes.add(digest)
            source = path/'unified_session_metrics.csv'
            metrics = list(csv.DictReader(source.open()))
            final = metrics[-1]
            assert all(int(r['active_event_count']) == 0 for r in metrics)
            raw = [int(final[f'global_false_{p}_cells']) for p in ['addition','removal']]
            effective = [int(final[f'effective_false_{p}_cells']) for p in ['addition','removal']]
            assert all(0 <= e <= r for e,r in zip(effective,raw))
            rows.append(dict(sequence=seq,method=method,run_id=run,n_sessions=len(metrics),
                raw_added=raw[0],raw_removed=raw[1],effective_added=effective[0],effective_removed=effective[1],
                effective_total=sum(effective),effective_area_m2=sum(effective)*0.05**2,
                first_start=metrics[0]['start_time'],last_end=final['end_time'],bag_sha256=digest,
                source_csv=str(source.relative_to(ROOT))))
    assert len(hashes)==1, f'Input mismatch: {seq}'
with (DATA/'external_comparison_runs.csv').open('w') as f:
    writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
plt.rcParams.update({'font.family':'sans-serif','font.sans-serif':['DejaVu Sans','Arial','Helvetica'],'font.size':9,'pdf.fonttype':42,'ps.fonttype':42,'svg.fonttype':'none'})
fig, axes = plt.subplots(1,2,figsize=(7.2,3.35),sharey=True)
fig.subplots_adjust(left=.10,right=.98,bottom=.25,top=.80,wspace=.18)
for ax,seq,label in zip(axes,['static_0','dynamics_0'],['a','b']):
    for i,method in enumerate(['Proposed','Stefanini (2022)','CSMUL backend']):
        selected=[r for r in rows if r['sequence']==seq and r['method']==method]
        adds=np.mean([r['effective_added'] for r in selected]); removes=np.mean([r['effective_removed'] for r in selected])
        ax.bar(i,adds,width=.52,color='#0072B2',label='Added cells' if i==0 else None)
        ax.bar(i,removes,bottom=adds,width=.52,color='#E69F00',label='Removed cells' if i==0 else None)
        total=[r['effective_total'] for r in selected]
        ax.scatter(i+np.linspace(-.11,.11,len(total)) if len(total)>1 else [i],total,s=22,facecolors='white',edgecolors='#222222',zorder=4,clip_on=False)
        ax.text(i,max(total)+14,f'{adds+removes:.1f}'.removesuffix('.0'),ha='center',va='bottom',fontsize=9)
    ax.set_title(seq,fontsize=10,pad=10)
    ax.text(0,1.13,label,transform=ax.transAxes,fontweight='bold',fontsize=11)
    ax.set_xticks(range(3),['Proposed\n(n = 3)','Stefanini\n(n = 3)','CSMUL backend\n(n = 1)'])
    ax.set_ylim(0,405);ax.set_xlim(-.55,2.55)
    ax.set_yticks([0,100,200,300,400]);ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    ax.spines[['top','right']].set_visible(False)
axes[0].set_ylabel('Changed cells outside boundary band')
fig.legend(*axes[0].get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.5,.005),ncol=2,frameon=False)
fig.canvas.draw()
qa_path=Path('/home/carver/.codex/skills/nature-figure/scripts')
if qa_path.exists():
    sys.path.insert(0,str(qa_path))
    from audit_panel_alignment import require_matplotlib_panel_alignment
    require_matplotlib_panel_alignment(fig,json_out=OUT/'fig09_external_comparison.alignment.json')
fig.savefig(OUT/'fig09_external_comparison.pdf')
fig.savefig(OUT/'fig09_external_comparison.svg')
fig.savefig(OUT/'fig09_external_comparison.png',dpi=600)
for seq in ['static_0','dynamics_0']:
    for method in ['Proposed','Stefanini (2022)','CSMUL backend']:
        selected=[r for r in rows if r['sequence']==seq and r['method']==method]
        print(seq,method,{k:round(float(np.mean([r[k] for r in selected])),4) for k in ['raw_added','raw_removed','effective_added','effective_removed','effective_total','effective_area_m2']})
