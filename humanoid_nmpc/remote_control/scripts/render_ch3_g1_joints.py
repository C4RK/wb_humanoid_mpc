import os, sys, numpy as np, mujoco
from PIL import Image
os.environ.setdefault('MUJOCO_GL','glfw')
out=sys.argv[1]
m=mujoco.MjModel.from_xml_path('/home/kunwang/unitree_mujoco/unitree_robots/g1/scene_23dof.xml')
m.vis.global_.offwidth=1200; m.vis.global_.offheight=1200
d=mujoco.MjData(m)
W,H=900,900
r=mujoco.Renderer(m,H,W)
def jadr(n): return m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)]
J={k:jadr(f'left_{k}_joint') for k in ['shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll']}
base={'shoulder_pitch':0.0,'shoulder_roll':0.1,'shoulder_yaw':0.0,'elbow':0.0,'wrist_roll':0.0}
def setq(over):
    d.qpos[:]=m.qpos0; d.qpos[2]=0.79
    q=dict(base); q.update(over)
    for k,v in q.items(): d.qpos[J[k]]=v
    mujoco.mj_forward(m,d)
setq({}); hp=d.xpos[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'left_wrist_roll_rubber_hand')].copy(); print('hand',hp)
cam=mujoco.MjvCamera(); cam.type=mujoco.mjtCamera.mjCAMERA_FREE
def shot(over,az,el,dist,look):
    setq(over)
    cam.azimuth,cam.elevation,cam.distance=az,el,dist; cam.lookat[:]=look
    r.update_scene(d,cam); img=r.render().copy()
    r.enable_segmentation_rendering(); r.update_scene(d,cam); seg=r.render()[:,:,0].copy(); r.disable_segmentation_rendering()
    return img,seg
# geoms of left arm bodies
armbodies=[i for i in range(m.nbody) if mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,i).startswith('left_') and any(s in mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,i) for s in ['shoulder','elbow','wrist','hand','rubber'])]
armgeoms=set(np.where(np.isin(m.geom_bodyid,armbodies))[0])
print([mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,i) for i in armbodies])
cases={
 'pitch':('shoulder_pitch',[-1.3,0.7],(270,-5,1.5,(0.05,0.2,1.0))),
 'roll': ('shoulder_roll',[0.8,1.5],(180,-5,1.6,(0.0,0.3,1.05))),
 'yaw':  ('shoulder_yaw',[-0.9,0.9],(150,-45,1.3,(0.1,0.2,0.9))),
 'elbow':('elbow',[-0.8,1.3],(270,-5,1.4,(0.12,0.2,0.95))),
 'wrist':('wrist_roll',[-1.3,1.3],(170,-20,0.75,tuple(hp+np.array([0.08,0.0,-0.02])))),
}
tint=np.array([235,110,20],float)
for name,(jn,vals,(az,el,dist,look)) in cases.items():
    img0,seg0=shot({},az,el,dist,look)
    comp=img0.astype(float)
    fl=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'floor'); comp[(seg0==-1)|(seg0==fl)]=255
    for v in vals:
        img,seg=shot({jn:v},az,el,dist,look)
        mask=np.isin(seg,list(armgeoms))
        bgm=(seg0==-1)|(seg0==fl); a=np.where(bgm[mask],0.75,0.6)[:,None]; comp[mask]=(1-a)*comp[mask]+a*(0.5*img[mask]+0.5*tint)
    # redraw neutral arm on top
    mask0=np.isin(seg0,list(armgeoms))
    comp[mask0]=img0[mask0]
    Image.fromarray(comp.clip(0,255).astype(np.uint8)).save(f'{out}/g1_{name}.png')
from PIL import ImageOps
for n in cases:
    im=Image.open(f'{out}/g1_{n}.png'); a=np.asarray(im); nz=np.where((a<245).any(2))
    y0,y1,x0,x1=nz[0].min(),nz[0].max(),nz[1].min(),nz[1].max(); p=15
    im.crop((max(0,x0-p),max(0,y0-p),min(a.shape[1],x1+p),min(a.shape[0],y1+p))).save(f'{out}/g1_{n}_crop.png')
print('done')
