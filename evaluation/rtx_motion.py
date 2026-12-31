"""Record a sequence of measured rigid transforms at 20 Hz in OVRTX."""
import os,sys,json,subprocess,time
from pathlib import Path
os.environ['NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED']='1'
import ovrtx,ovstage
import numpy as np
from PIL import Image
import imageio_ffmpeg as ff
R=Path(__file__).resolve().parent
def capture(renderer,label):
 rec=json.loads((R/'poses'/f'{label}.json').read_text());out=R/'rtx';out.mkdir(exist_ok=True)
 states=rec['states']
 assert len(states)==60,label
 names=rec['paths']+['/Bench/Franka/Palm','/Bench/Franka/Left','/Bench/Franka/Right']
 stage=ovstage.Stage('m_experiments_'+label.replace('-','_'))
 renderer.attach_ovstage(stage)
 ovstage.population.open_usd(stage,str(R/'stages'/f'{label}_195.usda'),ordinal=1)
 stage.advance_write_floor(1,ovstage.Scope.ALL).wait()
 with ovstage.PathDictionary(stage) as pd:
  ids=pd.create_path_list_from_strings(names)
  with stage.query_from_path_list(ids) as q:
   att=pd.intern_token('omni:xform')
   X=np.full((len(names),4,4),np.nan,dtype='d')
   with stage.read_attributes(q,[att],ovstage.OrdinalRange.latest(1)) as read:
    while (g:=read.fetch_next()) is not None:
     col=g.columns[0];v=np.from_dlpack(col.dlpack(0)).reshape(-1,4,4)
     for i in range(g.prim_count): X[g.prim_index(i)]=v[col.data_row_index(i)]
     del v
     stage.release_group(g)
   assert np.isfinite(X).all(),names
   base=np.linalg.inv(np.asarray(states['195']['poses']))@X.transpose(0,2,1)
   dtype=ovstage.numpy_to_dldatatype(X.dtype,lanes=16)
   vout=None
   for j in range(-12,60):
    frame_index=max(j,0)
    seq=j+14
    state=states[str(5*frame_index)]
    X[:]=(np.asarray(state['poses'])@base).transpose(0,2,1)
    tensor=ovstage.make_dltensor(X,dtype=dtype,shape=[len(names)],ndim=1)
    stage.write_attribute(q,att,ordinal=seq,tensors=tensor,is_array=False).wait()
    stage.advance_write_floor(seq,ovstage.Scope.ALL).wait()
    products=renderer.step(render_products={'/Capture/Product'},ordinal=seq,delta_time=.05)
    pixels=None
    for product in products.values():
     for frame in product.frames:
      var=next(v for k,v in frame.render_vars.items() if str(k).endswith('Color')).map(device=ovrtx.Device.CPU)
      pixels=np.from_dlpack(var).copy()[:,:,:3].copy()
      var.unmap();del var,frame
     del product
    del products
    if j<0:continue
    assert pixels is not None
    if j==0:
     vout=subprocess.Popen([ff.get_ffmpeg_exe(),'-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{pixels.shape[1]}x{pixels.shape[0]}','-r','20','-i','-','-an','-c:v','libx264','-threads','2','-crf','16','-preset','veryfast','-movflags','+faststart','-pix_fmt','yuv420p',str(out/f'{label}.mp4')],stdin=subprocess.PIPE)
    if j in (2,20,39,57):Image.fromarray(pixels).save(out/f'{label}_{5*j}.png')
    vout.stdin.write(pixels.tobytes())
   vout.stdin.close();assert vout.wait()==0
  pd.destroy_path_list(ids)
 renderer.detach_ovstage();stage.destroy()
 print('CAPTURE',label,rec['result']['status'],flush=True)
if __name__=='__main__':
 renderer=ovrtx.Renderer()
 for label in sys.argv[1:] or [p.stem for p in sorted((R/'poses').glob('*.json'))]:
  print('START',label,flush=True)
  capture(renderer,label)
 renderer.destroy()
