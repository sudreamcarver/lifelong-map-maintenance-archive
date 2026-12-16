#!/usr/bin/env python3
"""RAS schematic-led figures, 2026-12-05. Analytical curves, not experiment data.
Figure 1: evidence -> temporal decision -> staged publication with reference feedback.
Figure 2: normalized freshness and publication paths with pre-commit recovery.
"""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/ras-matplotlib')
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'paper/RAS/paper/figures'
sys.path.insert(0,str(Path('/home/carver/.codex/skills/nature-figure/scripts')))
from audit_panel_alignment import require_matplotlib_panel_alignment
BLUE='#222222';GREEN='#222222';ORANGE='#666666';RED='#666666';INK='#202020'
PALEBLUE='#F7F7F7';PALEGREEN='#E6E6E6';PALEORANGE='#F0F0F0';PALERED='#D5D5D5'
plt.rcParams.update({'font.family':'sans-serif','font.sans-serif':['DejaVu Sans'],
 'font.size':8,'pdf.fonttype':42,'svg.fonttype':'none','axes.labelsize':8,'xtick.labelsize':7,'ytick.labelsize':7})
def text(ax,x,y,s,size=8,**kw):
 return ax.text(x,y,s,ha='center',va='center',fontsize=size,color=INK,**kw)
def box(ax,x,y,w,h,s,fc='white',size=8):
 p=FancyBboxPatch((x,y),w,h,boxstyle='square,pad=0.003',fc=fc,ec=INK,lw=.85)
 ax.add_patch(p)
 if s:text(ax,x+w/2,y+h/2,s,size)
 return p
def arrow(ax,points,color=INK,dashed=False):
 for a,b in zip(points[:-2],points[1:-1]):
  ax.plot([a[0],b[0]],[a[1],b[1]],color=color,lw=1.05,ls='--' if dashed else '-')
 ax.add_patch(FancyArrowPatch(points[-2],points[-1],arrowstyle='-|>',mutation_scale=9,lw=1.05,color=color,linestyle='--' if dashed else '-',shrinkA=0,shrinkB=1.5))
def export(fig,stem,**options):
 fig.canvas.draw()
 require_matplotlib_panel_alignment(fig,json_out=OUT/f'{stem}.alignment.json',**options)
 fig.savefig(OUT/f'{stem}.pdf')
 fig.savefig(OUT/f'{stem}.svg')
 fig.savefig(OUT/f'{stem}.png',dpi=600)
 plt.close(fig)
def system():
 fig,ax=plt.subplots(figsize=(7.45,4.15));fig.subplots_adjust(left=.025,right=.975,bottom=.035,top=.965)
 ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
 for x,w,c in [(.002,.266,'#EAF0F5'),(.316,.348,'#EAF1ED'),(.744,.25,'#F4EEE5')]:
  ax.add_patch(Rectangle((x,.125),w,.87,fc=c,ec='#929292',lw=.65,zorder=-5))
 for x,title,c in [(.135,'1  Evidence',BLUE),(.49,'2  Temporal decisions',GREEN),(.845,'3  Publication',RED)]:
  text(ax,x,.964,title,9,weight='bold')
 # Input and evidence stream.
 box(ax,.015,.78,.24,.105,'2D lidar + poses','white')
 box(ax,.015,.58,.24,.105,'Session-quality gate','white')
 box(ax,.015,.36,.24,.12,'Visibility evidence\n$h_i, f_i, u_i, \\rho_i$','white')
 box(ax,.015,.16,.24,.105,r'Reference $r_i$','white')
 arrow(ax,[(.135,.78),(.135,.689)])
 arrow(ax,[(.135,.58),(.135,.485)])
 text(ax,.199,.532,'Accept',7)
 arrow(ax,[(.135,.265),(.135,.354)])
 # Three memories are explicitly parallel, then joined with episode information.
 box(ax,.33,.74,.32,.145,'','white')
 text(ax,.49,.855,'Multi-scale memory',8)
 for x,label,tau,c in [(.35,'Short',.20,ORANGE),(.45,'Mid',.40,BLUE),(.55,'Long',.8,GREEN)]:
  text(ax,x+.03,.816,label,7)
  t=np.linspace(0,1,30)
  ax.plot(x+.06*t,.758+.036*np.exp(-t/tau),color=c,lw=1.4)
 box(ax,.33,.55,.32,.10,'Episodes + revisits\nVisits | Span | Support','white')
 box(ax,.33,.35,.32,.10,'Regions + commit mask','white')
 box(ax,.33,.15,.32,.10,'Hysteretic publication','white')
 arrow(ax,[(.255,.42),(.29,.42),(.29,.81),(.327,.81)])
 for ya,yb in [(.74,.655),(.55,.455),(.35,.255)]:arrow(ax,[(.49,ya),(.49,yb)])
 # Output maps have different eligibility, rather than an undifferentiated fan-out.
 box(ax,.755,.78,.20,.105,r'Planning $M^{\mathrm{plan}}$','white')
 box(ax,.755,.58,.20,.105,r'Reference $M^{\mathrm{ref}}$','white')
 box(ax,.755,.36,.20,.105,r'Localization $M^{\mathrm{loc}}$','white')
 box(ax,.755,.15,.20,.105,'Versions + deltas','white')
 arrow(ax,[(.653,.20),(.69,.20),(.69,.833),(.752,.833)])
 arrow(ax,[(.69,.633),(.752,.633)])
 text(ax,.855,.915,'Semi-static',7)
 text(ax,.855,.722,'Stable',7)
 arrow(ax,[(.855,.58),(.855,.47)])
 arrow(ax,[(.955,.633),(.984,.633),(.984,.20),(.959,.20)])
 # Dashed is exclusively reference feedback. Route below the processing chain.
 arrow(ax,[(.785,.58),(.73,.58),(.73,.06),(.135,.06),(.135,.155)],BLUE,True)
 text(ax,.43,.085,'Reference feedback',7)
 export(fig,'fig01_system_overview')
def memory_states():
 fig,(a,b)=plt.subplots(1,2,figsize=(7.45,3.35),gridspec_kw={'width_ratios':[1,1.9]})
 fig.subplots_adjust(left=.075,right=.985,bottom=.18,top=.85,wspace=.23)
 t=np.linspace(0,10,300)
 for tau,c,label,ls in [(1.5,ORANGE,'Short','-'),(4,BLUE,'Mid','--'),(9,GREEN,'Long','-.')]:
  a.plot(t,np.exp(-t/tau),color=c,label=label,lw=1.6,ls=ls)
 a.set(xlim=(0,10),ylim=(0,1.02),xlabel='Elapsed time (a.u.)',ylabel='Normalized confidence')
 a.set_xticks([0,5,10]);a.set_yticks([0,.5,1]);a.grid(axis='y',color='#E5E7EB',lw=.6)
 a.spines[['top','right']].set_visible(False)
 a.legend(loc='upper right',frameon=False,fontsize=7)
 a.set_title('Memory freshness',fontsize=9,pad=15)
 b.set(xlim=(0,1),ylim=(0,1));b.axis('off');b.set_title('Publication lifecycle',fontsize=9,pad=15)
 for ax,label in [(a,'(a)'),(b,'(b)')]:ax.text(0,1.12,label,transform=ax.transAxes,fontsize=10,weight='bold',va='bottom')
 xs=[.015,.275,.535,.795];w=.19;h=.16
 for x,label in zip(xs,['Baseline','Candidate','Planning','Commit']):text(b,x+w/2,.91,label,7.5,weight='bold')
 for y,title,labs in [(.60,'Addition',['Stable\nfree','Add\ncandidate','Semi-static\noccupied','Stable\noccupied']),(.18,'Removal',['Stable\noccupied','Remove\ncandidate','Semi-static\nfree','Stable\nfree'])]:
  text(b,.105,y+.215,title,8,weight='bold')
  for x,s,c in zip(xs,labs,[PALEBLUE,PALEORANGE,PALEGREEN,PALERED]):box(b,x,y,w,h,s,c,7.3)
  for i in range(3):arrow(b,[(xs[i]+w+.003,y+.09),(xs[i+1]-.004,y+.09)],GREEN)
  # Recovery can return a candidate or a semi-static state directly to baseline.
  arrow(b,[(xs[2]+w/2,y-.006),(xs[2]+w/2,y-.07),(xs[0]+w/2,y-.07),(xs[0]+w/2,y-.006)],RED)
  b.plot([xs[1]+w/2]*2,[y-.006,y-.07],color=RED,lw=1.05)
  b.plot(xs[1]+w/2,y-.07,'o',color=RED,ms=2)
 # One concise legend, below all arrows.
 arrow(b,[(.16,.015),(.23,.015)],GREEN);text(b,.35,.015,'Promote',7)
 arrow(b,[(.56,.015),(.63,.015)],RED);text(b,.76,.015,'Recover',7)
 export(fig,'fig02_temporal_memory_and_fsm')
if __name__=='__main__':system();memory_states()
