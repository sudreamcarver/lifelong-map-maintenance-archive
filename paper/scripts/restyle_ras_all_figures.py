#!/usr/bin/env python3
"""Rebuild all ten RAS figures with print-safe source-level styling.
Archived data, estimators, uncertainty intervals, map masks and crops are unchanged.
Only Fig.1 outer groups use three muted hues; all other visual encodings are gray.
"""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/ras-matplotlib')
from pathlib import Path
import sys,csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import patches,colors
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'paper/RAS/paper/figures'
sys.path.insert(0,'/home/carver/.codex/skills/nature-figure/scripts')
from audit_panel_alignment import require_matplotlib_panel_alignment
import generate_publication_figures as original
import revise_ras_figures as revised
import redraw_ras_system_figures as system
INK='#202020'

def style():
 original.setup_style()
 plt.rcParams.update({'font.family':'sans-serif','font.sans-serif':['DejaVu Sans'],
 'font.size':8,'axes.titlesize':9,'axes.labelsize':8,'xtick.labelsize':7,'ytick.labelsize':7,
 'pdf.fonttype':42,'svg.fonttype':'none','lines.solid_capstyle':'butt',
 'lines.dash_capstyle':'butt','lines.solid_joinstyle':'miter','patch.linewidth':.8})
 for module in [original,revised]:
  for name,value in dict(BLUE='#202020',ORANGE='#707070',GREEN='#303030',RED='#202020',PURPLE='#707070',SKY='#B0B0B0',GRAY='#606060',DARK=INK,LIGHT='#F4F4F4').items():setattr(module,name,value)
 original.OUT=OUT;revised.OUT=OUT

def gray(c):
 try:
  r,g,b,a=colors.to_rgba(c);v=.2126*r+.7152*g+.0722*b
  return (v,v,v,a)
 except (ValueError,TypeError):return c

def export(fig,stem):
 # Keep scientific geometry; shorten prose labels and restyle existing artists.
 for obj in list(fig.texts):
  if 'Three repeats per group/profile' in obj.get_text():obj.remove()
 for ax in fig.axes:
  for line in ax.lines:
   line.set_color(gray(line.get_color()));line.set_solid_capstyle('butt');line.set_dash_capstyle('butt')
  for patch in ax.patches:
   patch.set_facecolor(gray(patch.get_facecolor()));patch.set_edgecolor(gray(patch.get_edgecolor()))
  for obj in ax.texts:
   obj.set_color(INK)
   if obj.get_text() in ['(a)','(b)'] and stem in ['fig04_controlled_duration_response','fig06_lilocbench_profile_comparison']:
    obj.set_position((0,1.08));obj.set_va('bottom')
  for table in ax.tables:
   for cell in table.get_celld().values():cell.set_facecolor(gray(cell.get_facecolor()));cell.set_edgecolor('#B0B0B0')
  if stem=='fig04_controlled_duration_response':
   ax.set_title('Planning response' if ax==fig.axes[0] else 'Spatial response',pad=20)
   ax.set_xticks(range(5),['1','3','10','50','Persistent'])
   for p in ax.patches:p.set_facecolor('#737373');p.set_edgecolor(INK);p.set_linewidth(.6)
  if stem=='fig05_controlled_lifecycle':
   for line in ax.lines:
    if line.get_label()=='Candidate':line.set_linestyle('--');line.set_color('#666666')
    if line.get_label()=='Semi-static':line.set_linestyle('-');line.set_color(INK)
   ax.legend(loc='upper center',bbox_to_anchor=(.5,-.29),frameon=False,ncol=3,handlelength=2,handletextpad=.4,columnspacing=.8,fontsize=7)
  if stem=='fig06_lilocbench_profile_comparison':
   ax.set_title('Reference commits' if ax==fig.axes[0] else 'Planning changes',pad=20)
   for i,c in enumerate(ax.containers):
    for p in c.patches:p.set_facecolor('#D5D5D5' if i==0 else '#555555');p.set_edgecolor(INK);p.set_linewidth(.6)
   ax.legend(frameon=False)
  if stem=='fig08_runtime_and_memory':
   ax.set_title('Processing time' if ax==fig.axes[0] else 'Resident memory')
   for i,line in enumerate(ax.lines):line.set_linestyle('-' if i==0 else '--');line.set_color(INK if i==0 else '#707070')
   ax.legend(frameon=False)
  if stem=='fig05b_controlled_map_outputs':
   # Walls become context-gray; unchanged binary change masks remain black.
   base=np.asarray(ax.images[0].get_array());ax.images[0].set_data(np.where(base<.2,.65,np.where(base<.8,.9,1.)))
   for p in ax.patches:p.set_edgecolor(INK);p.set_linestyle('--');p.set_linewidth(1)
 if stem=='fig06_lilocbench_profile_comparison':
  handles,labels=fig.axes[0].get_legend_handles_labels()
  for ax in fig.axes:ax.get_legend().remove()
  fig.subplots_adjust(bottom=.30)
  fig.legend(handles,labels,loc='lower center',ncol=2,frameon=False,bbox_to_anchor=(.5,-.01))
 if stem=='fig05b_controlled_map_outputs':
  for leg in list(fig.legends):leg.remove()
  fig.legend(handles=[patches.Patch(fc=INK,label='Changed cell'),patches.Patch(fc='none',ec=INK,ls='--',label='Ground truth')],loc='lower center',ncol=2,frameon=False,bbox_to_anchor=(.5,.01))
 if stem=='fig03_experimental_design':
  # Shorten condition text only; all scenario rows stay present.
  for table in fig.axes[1].tables:
   for cell in table.get_celld().values():
    t=cell.get_text();t.set_text(t.get_text().replace('Box: 1 / 3 / 10 /\n50 sessions','Box: 1 / 3 / 10 /\n50 sessions'))
 if stem=='fig07_lilocbench_spatial_heatmaps':
  for obj in fig.texts:
   obj.set_color(INK);obj.set_text(obj.get_text().replace('Zoom A (5 m window)','Zoom A').replace('Zoom B (5 m window)','Zoom B').replace('candidate transitions','Candidates').replace('all transitions','Transitions').replace('reference commits','Commits').replace('Compressed-Time','Compressed'))
  for leg in fig.legends:
   for t in leg.get_texts():t.set_text('Affected cells')
 fig.canvas.draw()
 require_matplotlib_panel_alignment(fig,json_out=OUT/f'{stem}.alignment.json')
 fig.savefig(OUT/f'{stem}.pdf',bbox_inches='tight',pad_inches=.10)
 fig.savefig(OUT/f'{stem}.svg',bbox_inches='tight',pad_inches=.10)
 fig.savefig(OUT/f'{stem}.png',dpi=600,bbox_inches='tight',pad_inches=.10)
 plt.close(fig)
 print(stem,flush=True)

def map_panel(ax,background,mask,crop,scale_m):
 # Discrete context tones, with exactly the original affected-cell mask.
 y0,y1,x0,x1=crop
 context=np.where(background<.2,.68,np.where(background<.8,.9,1.))
 ax.imshow(context[y0:y1,x0:x1],cmap='gray',vmin=0,vmax=1,origin='upper',interpolation='nearest',rasterized=True)
 overlay=np.zeros((y1-y0,x1-x0,4));overlay[mask[y0:y1,x0:x1]]=colors.to_rgba(INK)
 ax.imshow(overlay,origin='upper',interpolation='nearest',rasterized=True)
 ax.set_xticks([]);ax.set_yticks([]);ax.set_box_aspect(1)
 for sp in ax.spines.values():sp.set_linewidth(.7);sp.set_color('#777777')
 fraction=scale_m/(.05*(x1-x0));ax.plot([.02,.02+fraction],[-.1,-.1],transform=ax.transAxes,color=INK,lw=1.4,clip_on=False)
 ax.text(.02+fraction+.04,-.1,f'{scale_m:g} m',transform=ax.transAxes,va='center',fontsize=6.7,clip_on=False,color=INK)

def external():
 rows=list(csv.DictReader((ROOT/'paper_data/experiment_data_bundle/tables/external_comparison_runs.csv').open()))
 fig,axes=plt.subplots(1,2,figsize=(7.45,3.35),sharey=True)
 fig.subplots_adjust(left=.10,right=.98,bottom=.25,top=.80,wspace=.18)
 for ax,seq,label in zip(axes,['static_0','dynamics_0'],['(a)','(b)']):
  for i,method in enumerate(['Proposed','Stefanini (2022)','CSMUL backend']):
   subset=[r for r in rows if r['sequence']==seq and r['method']==method]
   adds=np.mean([int(r['effective_added']) for r in subset]);rem=np.mean([int(r['effective_removed']) for r in subset])
   ax.bar(i,adds,width=.52,color='#555555',ec=INK,lw=.65,label='Added' if i==0 else None)
   ax.bar(i,rem,bottom=adds,width=.52,color='#D5D5D5',ec=INK,lw=.65,label='Removed' if i==0 else None)
   total=[int(r['effective_total']) for r in subset]
   ax.scatter(i+np.linspace(-.11,.11,len(total)) if len(total)>1 else [i],total,s=22,facecolors='white',edgecolors=INK,zorder=4,clip_on=False)
   ax.text(i,max(total)+14,f'{adds+rem:.1f}'.removesuffix('.0'),ha='center',va='bottom')
  ax.set_title(seq,pad=10);ax.text(0,1.13,label,transform=ax.transAxes,fontweight='bold',fontsize=10)
  ax.set_xticks(range(3),['Proposed\n(n = 3)','Stefanini\n(n = 3)','CSMUL backend\n(n = 1)'])
  ax.set_ylim(0,405);ax.set_xlim(-.55,2.55);ax.set_yticks([0,100,200,300,400]);ax.grid(axis='y',color='#E5E5E5');ax.set_axisbelow(True);ax.spines[['top','right']].set_visible(False)
 axes[0].set_ylabel('Changed cells outside boundary band')
 fig.legend(*axes[0].get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.5,.005),ncol=2,frameon=False)
 export(fig,'fig09_external_comparison')

def main():
 style();system.system();system.memory_states()
 original.save=export;revised.export=export;revised.map_panel=map_panel
 revised.figure_3();original.figure_04_controlled_duration_response()
 original.figure_06_profile_comparison()
 masks=np.load(OUT/'fig07_lilocbench_spatial_heatmaps.masks.npz')
 frozen={k:masks[k].copy() for k in masks.files}
 def archived_masks(run_ids,reference_only=False):
  row=3 if reference_only else (0 if 'static0_' in run_ids[0] else (1 if 'conservative' in run_ids[0] else 2))
  return frozen[f'row_{row}'].astype(float)
 original.transition_counts=archived_masks
 revised.figure_8();external()
if __name__=='__main__':main()
