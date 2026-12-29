from pathlib import Path
import csv,os
O=Path(Path('/tmp/M3_THRESHOLD_MANUSCRIPT_CURRENT_PATH.txt').read_text().strip());os.environ['MPLCONFIGDIR']=str(O/'REVIEW/mplcache')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=list(csv.DictReader((O/'RESULT_TABLES/THRESHOLD_08_CONFIGURATION_SUMMARY.csv').open()));D={(r['sequence'],r['config']):r for r in R}
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8.5,'axes.labelsize':8.5,'axes.titlesize':9,'xtick.labelsize':8,'ytick.labelsize':8,'pdf.fonttype':42,'ps.fonttype':42})
fig,axes=plt.subplots(2,3,figsize=(6.7,4.15),sharey='row');plans=[(['C1','C0','C2'],[20,30,40],'Min. associations'),(['C3','C0','C4'],[4,6,8],'Min. occupied cells'),(['C5','C0','C6'],[10,15,20],'Min. depth features')]
for i,seq in enumerate(['3_walking_rpy','rgbd_bonn_synchronous']):
 for j,(cfgs,x,label) in enumerate(plans):
  ax=axes[i,j];y=[float(D[seq,c]['ate_m_mean']) for c in cfgs];sd=[float(D[seq,c]['ate_m_sd']) for c in cfgs];ax.errorbar(x,y,yerr=sd,fmt='-',color='.3',lw=.9,capsize=2.5)
  for xx,yy,c in zip(x,y,cfgs):ax.scatter(xx,yy,s=20,color='#d62728' if c=='C0' else '#1f77b4',zorder=3)
  ax.set_xticks(x);ax.set_xlabel(label);ax.set_title('('+chr(97+i*3+j)+') '+('walking_rpy' if i==0 else 'Bonn synchronous'));ax.grid(alpha=.2)
  if j==0:ax.set_ylabel('ATE RMSE (m)')
fig.tight_layout(pad=.9,w_pad=.7,h_pad=1.0)
for ext in ['png','pdf','eps','svg']:fig.savefig(O/'FIGURES'/('Fig8_THRESHOLD_SENSITIVITY.'+ext),dpi=600,bbox_inches='tight')
print('main threshold figure exported')
