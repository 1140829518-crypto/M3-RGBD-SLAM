from pathlib import Path
import os,sys,time,json,csv,hashlib
O=Path(__file__).resolve().parents[1];S=O.parent/'IBGPR_STAGE11_PIXEL_MASK_AND_DIFFERENTIAL_MAPPING_20261216';sys.path.insert(0,str(S/'MODELS/yolov5-7.0'))
PHASE=os.environ.get('M3_VALIDATION_PHASE','FULL');assert PHASE in ('SMOKE','SMOKE_GPU_RETRY','FULL')
sys.path.insert(0,str(S/'MODELS/deps'))
os.environ["MPLCONFIGDIR"]=str(O/"MODELS/mplcache")
os.environ["YOLOV5_CONFIG_DIR"]=str(O/"MODELS/config")
os.environ["YOLOv5_AUTOINSTALL"]="false"
import torch,cv2,numpy as np
from models.experimental import attempt_load
from utils.augmentations import letterbox
from utils.general import non_max_suppression,scale_boxes
from utils.segment.general import process_mask
os.environ['YOLOv5_AUTOINSTALL']='false';torch.set_num_threads(2);cv2.setNumThreads(1)
assert torch.cuda.is_available()
t0=time.perf_counter();model=attempt_load(str(S/'MODELS/yolov5s-seg-retry.pt'),device=torch.device('cuda:0'),fuse=True).eval();torch.cuda.synchronize();load=time.perf_counter()-t0
(O/'LOGS'/(PHASE+'_SEG_READY.json')).write_text(json.dumps({'pid':os.getpid(),'load_s':load,'device':torch.cuda.get_device_name(0),'sha256':hashlib.sha256((S/'MODELS/yolov5s-seg-retry.pt').read_bytes()).hexdigest(),'precision':'FP32','size':640,'classes':model.names}))
seen=set()
with (O/'LOGS'/(PHASE+'_SEG_TIMINGS.csv')).open('x') as f:
 w=csv.DictWriter(f,fieldnames=['run','index','timestamp','image_sha256','preprocess_ms','infer_ms','nms_ms','mask_restore_ms','write_ms','instances','mask_pixels','box_pixels','mask_outside_box_pixels','cuda_peak_bytes','mask_sha256','box_mask_sha256','boxes_sha256','output_path']);w.writeheader()
 while not (O/'LOGS'/(PHASE+'_SEG_STOP')).exists():
  work=False
  active=O/'LOGS/ACTIVE_RUN'
  paths=sorted((O/'RUNS'/active.read_text()).glob('seg_*.request')) if active.exists() else []
  for req in paths:
   if str(req) in seen:continue
   work=True;t0=time.perf_counter();lines=req.read_text().splitlines();idx,ts=lines[0].split();p=Path(lines[1]);im=cv2.imread(str(p));assert im.shape[:2]==(480,640)
   img,ratio,pad=letterbox(im,640,auto=True,stride=int(model.stride.max()));x=torch.from_numpy(np.ascontiguousarray(img[:,:,::-1].transpose(2,0,1))).cuda().float()[None]/255;torch.cuda.synchronize();t1=time.perf_counter()
   with torch.no_grad():
    pred,proto=model(x)[:2];torch.cuda.synchronize();t2=time.perf_counter();d=non_max_suppression(pred,.25,.45,classes=[0],nm=32)[0];torch.cuda.synchronize();t3=time.perf_counter()
    d=d.clone();mask=np.zeros(im.shape[:2],dtype=np.uint8);box=np.zeros_like(mask)
    if len(d):
     assert tuple(x.shape[2:])==im.shape[:2] and tuple(pad)==(0.,0.),'UNSUPPORTED_MASK_COORDINATE_TRANSFORM'
     masks=process_mask(proto[0],d[:,6:],d[:,:4],x.shape[2:],upsample=True);d[:,:4]=scale_boxes(x.shape[2:],d[:,:4],im.shape).round();mask=(masks.any(0).byte().cpu().numpy()*255)
     for z in d.tolist():
      x1,y1,x2,y2=[int(v) for v in z[:4]];box[max(0,y1):min(480,y2),max(0,x1):min(640,x2)]=255
    torch.cuda.synchronize();t4=time.perf_counter()
   # Both arms receive exactly the same two P5 images from the same inference.
   # Only the Stage12 query selects one region; file count and service I/O match.
   out=req.with_suffix('.mask.png');boxout=req.with_suffix('.bbox.pgm')
   det_cpu=d[:,:6].cpu().numpy();rows=det_cpu.tolist()
   out.write_bytes(b'P5\n640 480\n255\n'+mask.tobytes())
   boxout.write_bytes(b'P5\n640 480\n255\n'+box.tobytes())
   text=idx+' '+ts+'\n'+''.join(' '.join(str(a) for a in [*z[:4],int(z[5])])+'\n' for z in rows)
   tmp=req.with_suffix('.response.tmp');tmp.write_text(text);tmp.rename(req.with_suffix('.response'));t5=time.perf_counter()
   w.writerow(dict(run=req.parent.name,index=idx,timestamp=ts,image_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),preprocess_ms=(t1-t0)*1000,infer_ms=(t2-t1)*1000,nms_ms=(t3-t2)*1000,mask_restore_ms=(t4-t3)*1000,write_ms=(t5-t4)*1000,instances=len(d),mask_pixels=np.count_nonzero(mask),box_pixels=np.count_nonzero(box),mask_outside_box_pixels=np.count_nonzero((mask>0)&(box==0)),cuda_peak_bytes=torch.cuda.max_memory_allocated(),mask_sha256=hashlib.sha256(mask.tobytes()).hexdigest(),box_mask_sha256=hashlib.sha256(box.tobytes()).hexdigest(),boxes_sha256=hashlib.sha256(text.encode()).hexdigest(),output_path='PGM_MASK_AND_BBOX_BOTH_ARMS'));f.flush();seen.add(str(req))
  if not work:time.sleep(.002)
(O/'LOGS'/(PHASE+'_SEG_COMPLETE.json')).write_text(json.dumps({'requests':len(seen)}))
