from pathlib import Path
import os,sys,time,json,csv,hashlib
O=Path(os.environ['M3_RUN_ROOT']);S=Path(os.environ['M3_YOLOV5_ROOT']);sys.path.insert(0,str(S))
# Third-party Python dependencies are installed in the user's environment.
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
t0=time.perf_counter();model=attempt_load(os.environ['M3_WEIGHTS'],device=torch.device('cuda:0'),fuse=True).eval();torch.cuda.synchronize();load=time.perf_counter()-t0
(O/'LOGS/SEG_READY.json').write_text(json.dumps({'pid':os.getpid(),'load_s':load,'device':torch.cuda.get_device_name(0),'sha256':hashlib.sha256(Path(os.environ['M3_WEIGHTS']).read_bytes()).hexdigest(),'precision':'FP32','size':640,'classes':model.names}))
seen=set()
with (O/'LOGS/SEG_TIMINGS.csv').open('x') as f:
 w=csv.DictWriter(f,fieldnames=['run','index','timestamp','image_sha256','preprocess_ms','infer_ms','nms_ms','mask_restore_ms','write_ms','instances','mask_pixels','box_pixels','cuda_peak_bytes','mask_sha256','boxes_sha256','output_path']);w.writeheader()
 while not (O/'LOGS/SEG_STOP').exists():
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
   compact='_M3_' in req.parent.name
   out=req.with_suffix('.mask.png')
   if compact:
    # One compact detection transfer; no instance NPZ or PNG compression.
    det_cpu=d[:,:6].cpu().numpy();rows=det_cpu.tolist()
    out.write_bytes(b'P5\n640 480\n255\n'+mask.tobytes())
   else:
    assert cv2.imwrite(str(out),mask)
    if len(d):np.savez_compressed(str(req.with_suffix('.instances.npz')),masks=masks.byte().cpu().numpy(),detections=d[:,:6].cpu().numpy())
    rows=d.tolist()
   text=idx+' '+ts+'\n'+''.join(' '.join(str(a) for a in [*z[:4],int(z[5])])+'\n' for z in rows)
   tmp=req.with_suffix('.response.tmp');tmp.write_text(text);tmp.rename(req.with_suffix('.response'));t5=time.perf_counter()
   w.writerow(dict(run=req.parent.name,index=idx,timestamp=ts,image_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),preprocess_ms=(t1-t0)*1000,infer_ms=(t2-t1)*1000,nms_ms=(t3-t2)*1000,mask_restore_ms=(t4-t3)*1000,write_ms=(t5-t4)*1000,instances=len(d),mask_pixels=np.count_nonzero(mask),box_pixels=np.count_nonzero(box),cuda_peak_bytes=torch.cuda.max_memory_allocated(),mask_sha256=hashlib.sha256(mask.tobytes()).hexdigest(),boxes_sha256=hashlib.sha256(text.encode()).hexdigest(),output_path='PGM_COMPACT'if compact else'PNG_NPZ_LEGACY'));f.flush();seen.add(str(req))
  if not work:time.sleep(.002)
(O/'LOGS/SEG_COMPLETE.json').write_text(json.dumps({'requests':len(seen)}))
