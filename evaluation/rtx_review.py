from pathlib import Path
import sys,os,time
os.environ['NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED']='1'
import ovrtx,ovstage
import numpy as np
from PIL import Image
root=Path(__file__).resolve().parent
def one(label,renderer):
 stage=ovstage.Stage('m_experiments_'+label.replace('-','_'))
 renderer.attach_ovstage(stage)
 path=root/'stages'/(label+'.usda')
 ovstage.population.open_usd(stage,str(path),ordinal=1)
 pixels=None
 for seq in range(1,int(os.environ.get('STEPS','12'))+1):
  stage.advance_write_floor(seq,ovstage.Scope.ALL).wait()
  results=renderer.step(render_products={'/Capture/Product'},ordinal=seq,delta_time=1./60)
  for product in results.values():
   for frame in product.frames:
    if seq==1:print('Vars',list(frame.render_vars.keys()),flush=True)
    var=next(v for k,v in frame.render_vars.items() if str(k).endswith(('Color','LdrColor'))).map(device=ovrtx.Device.CPU)
    pixels=np.from_dlpack(var).copy()
    var.unmap()
    del var,frame
   del product
  del results
 if pixels is None:raise RuntimeError('No camera output')
 im=Image.fromarray(pixels).convert('RGB')
 im.save(root/'rtx'/(label+'.png'))
 print('CAPTURE',label,pixels.shape,float(pixels[:,:,:3].std()),flush=True)
 renderer.detach_ovstage();stage.destroy()
rend=ovrtx.Renderer()
for label in sys.argv[1:]:one(label,rend)
rend.destroy()
