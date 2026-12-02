"""Calibrated cylindrical panorama for visualization; original detection views stay intact."""
import math
from functools import lru_cache
import cv2
import numpy as np


def _rotation(rpy):
    r, p, y = np.radians(rpy)
    cr,sr,cp,sp,cy,sy = math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],
                     [-sp,cp*sr,cp*cr]],dtype=np.float32)


def _geometry(width,height,fov,rotations,out_width,out_height):
    if width<2 or height<1 or not rotations or not 0<fov<180:
        raise ValueError('invalid stitch geometry')
    half=math.radians(fov)/2
    focal=width/(2*math.tan(half))
    yaws=[math.radians(r[2]) for r in rotations]
    left,right=min(yaws)-half,max(yaws)+half
    ow=int(out_width or round(focal*(right-left)))
    oh=int(out_height or height)
    if ow<2 or oh<1:raise ValueError('invalid panorama dimensions')
    centre=-math.tan(math.radians(float(np.mean([r[1] for r in rotations]))))
    return focal,left,right,ow,oh,centre


@lru_cache(maxsize=2)
def _cached_maps(width,height,fov,rotations,out_width,out_height,blend_px):
    focal,left,right,ow,oh,centre=_geometry(width,height,fov,rotations,out_width,out_height)
    theta=left+(np.arange(ow,dtype=np.float32)+.5)/ow*(right-left)
    vertical=centre+((np.arange(oh,dtype=np.float32)+.5)*height/oh-height*.5)/focal
    rays=np.empty((oh,ow,3),dtype=np.float32)
    rays[...,0],rays[...,1],rays[...,2]=np.cos(theta)[None,:],np.sin(theta)[None,:],vertical[:,None]
    maps=[]
    for rpy in rotations:
        local=rays@_rotation(rpy)
        forward=local[...,0]
        safe=np.where(forward>1e-6,forward,1.)
        x=(width*.5+focal*local[...,1]/safe).astype(np.float32)
        y=(height*.5+focal*local[...,2]/safe).astype(np.float32)
        valid=(forward>1e-6)&(x>=0)&(x<=width-1)&(y>=0)&(y<=height-1)
        edge=np.minimum(x,width-1-x)
        weights=(.05+.95*np.clip(edge/max(1.,blend_px),0,1))*valid
        maps.append((x,y,weights.astype(np.float32)))
    return tuple(maps)


def stitch_views(frames,width,height,fov_deg,cameras,output_width=None,blend_px=96,output_height=None):
    """Project full camera rotations onto one cylinder and feather overlaps.

    The calibrated UE cameras have a shared optical centre. Unsupported upper
    and lower panorama pixels remain black; they are not synthesized.
    """
    if len(frames)!=len(cameras):raise ValueError('camera frame count does not match calibration')
    rotations=tuple(tuple(float(x) for x in c['rpy_deg']) for c in cameras)
    geometry=_geometry(width,height,float(fov_deg),rotations,output_width,output_height)
    maps=_cached_maps(width,height,float(fov_deg),rotations,geometry[3],geometry[4],float(blend_px))
    accum=np.zeros((geometry[4],geometry[3],3),np.float32)
    total=np.zeros(accum.shape[:2],np.float32)
    for frame,(mx,my,weight) in zip(frames,maps):
        image=np.asarray(frame)
        if image.shape!=(height,width,3):raise ValueError('camera frame shape does not match calibration')
        projected=cv2.remap(image,mx,my,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
        accum+=projected.astype(np.float32)*weight[...,None]
        total+=weight
    accum/=np.maximum(total[...,None],1e-6)
    return np.clip(accum,0,255).astype(np.uint8)


def project_box_xyxy(box,view_index,width,fov_deg,cameras,output_width,height=None,output_height=None):
    if not 0<=int(view_index)<len(cameras):raise ValueError('invalid camera view index')
    height=int(height or width)
    rotations=tuple(tuple(float(x) for x in c['rpy_deg']) for c in cameras)
    focal,left,right,ow,oh,centre=_geometry(width,height,float(fov_deg),rotations,output_width,output_height)
    x1,y1,x2,y2=map(float,box)
    xs,ys=np.linspace(x1,x2,8),np.linspace(y1,y2,8)
    uv=np.concatenate([np.column_stack((xs,np.full(8,y1))),np.column_stack((xs,np.full(8,y2))),
                       np.column_stack((np.full(8,x1),ys)),np.column_stack((np.full(8,x2),ys))])
    local=np.column_stack((np.ones(len(uv)),(uv[:,0]-width*.5)/focal,(uv[:,1]-height*.5)/focal))
    rays=local@_rotation(rotations[int(view_index)]).T
    px=(np.arctan2(rays[:,1],rays[:,0])-left)/(right-left)*ow-.5
    py=((rays[:,2]/np.hypot(rays[:,0],rays[:,1])-centre)*focal+height*.5)*oh/height-.5
    return float(px.min()),float(py.min()),float(px.max()),float(py.max())
