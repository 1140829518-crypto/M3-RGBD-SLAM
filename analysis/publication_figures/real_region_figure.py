from pathlib import Path
import csv,hashlib,shutil
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
O=Path(__file__).resolve().parents[1]
W=(Path(__import__('os').environ['M3_EVIDENCE_ROOT']) / '')
p=W/'M3_FINAL_MANUSCRIPT_PREPARATION_20261217_01/EVIDENCE/ILLUSTRATION_PROVENANCE.csv'
r=list(csv.DictReader(p.open()))[0]
for field in ['image','mask','response']:assert hashlib.sha256(Path(r[field]).read_bytes()).hexdigest()==r[field+'_sha']
shutil.copyfile(p,O/'07_FIGURES/REAL_REGION_IMAGE_PROVENANCE.csv')
im=np.array(Image.open(r['image']).convert('RGB'));mask=np.array(Image.open(r['mask']))>0
if mask.ndim==3:mask=mask.any(2)
assert mask.shape==im.shape[:2]
over=im.copy();over[mask]=(im[mask]*.65+np.array([235,30,30])*.35).astype('uint8')
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'ps.fonttype':42})
fig,ax=plt.subplots(1,2,figsize=(7.05,3.25))
ax[0].imshow(im)
for line in Path(r['response']).read_text().splitlines()[1:]:
 v=list(map(float,line.split()));x1,y1,x2,y2=v[:4];ax[0].add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,ec='#e02020',lw=1.2))
ax[1].imshow(over)
for a,t in zip(ax,['(a) Prediction rectangles','(b) Person-union mask']):a.set_title(t,fontsize=9);a.axis('off')
fig.text(.26,.04,'BBOX: membership in a prediction rectangle',ha='center',fontsize=8)
fig.text(.75,.04,'MASK: membership at raw feature pixels',ha='center',fontsize=8)
fig.subplots_adjust(left=.01,right=.99,top=.91,bottom=.10,wspace=.07)
for ext in ['pdf','eps','png']:fig.savefig(O/'07_FIGURES'/('FIG2_SEMANTIC_OUTPUT.'+ext),dpi=600,bbox_inches='tight',facecolor='white')
