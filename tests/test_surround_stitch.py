import sys
from pathlib import Path
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'/'evtol_targeting'))
from evtol_targeting.surround_stitch import stitch_views, project_box_xyxy, _rotation, _cached_maps


CAMERAS=[
    {'name':'front_left','rpy_deg':[0.,12.,-60.]},
    {'name':'front_center','rpy_deg':[0.,12.,0.]},
    {'name':'front_right','rpy_deg':[0.,12.,60.]},
]


class PixelStitch(unittest.TestCase):
    def test_overlapping_views_are_projected_into_one_continuous_image(self):
        w,h=240,80
        # Each camera has a distinct but smooth horizontal ramp. The overlap
        # must be populated by a blend, rather than separated black/tile seams.
        frames=[]
        for bias in (20,80,140):
            x=np.linspace(0,80,w,dtype=np.uint8)[None,:,None]
            frames.append(np.repeat(np.repeat(np.clip(x+ bias,0,255),h,axis=0),3,axis=2))
        pano=stitch_views(frames,w,h,70.,CAMERAS,output_width=650,blend_px=30)
        self.assertEqual(pano.shape,(h,650,3))
        self.assertTrue(np.isfinite(pano).all())
        self.assertGreater(float(pano.mean()),1.)
        # No vertical tile boundary exists at the two nominal joins.
        grad=np.abs(np.diff(pano.astype(np.int16),axis=1)).mean(axis=(0,2))
        self.assertLess(float(np.percentile(grad,99)),80.)

    def test_projection_maps_detection_box_to_stitched_coordinates(self):
        p=project_box_xyxy([100.,10.,140.,30.],1,240,70.,CAMERAS,650)
        self.assertLess(p[0],p[2]);self.assertGreater(p[0],200.);self.assertLess(p[2],450.)
        left=project_box_xyxy([100.,10.,140.,30.],0,240,70.,CAMERAS,650)
        right=project_box_xyxy([100.,10.,140.,30.],2,240,70.,CAMERAS,650)
        self.assertLess(left[0],p[0]);self.assertGreater(right[2],p[2])

    def test_invalid_frame_count_and_shape_are_rejected(self):
        with self.assertRaises(ValueError):stitch_views([],240,80,70.,CAMERAS)
        with self.assertRaises(ValueError):stitch_views([np.zeros((80,240,3),np.uint8)]*2,240,80,70.,CAMERAS)
        with self.assertRaises(ValueError):stitch_views([np.zeros((80,240),np.uint8)]*3,240,80,70.,CAMERAS)

    def test_same_world_rays_align_in_overlap_including_pitch_and_vertical_projection(self):
        w,h,ow=240,160,650
        f=w/(2*np.tan(np.radians(35)))
        yy,xx=np.mgrid[:h,:w]
        rays=np.stack((np.ones_like(xx),(xx-w*.5)/f,(yy-h*.5)/f),axis=-1)
        frames=[]
        for camera in CAMERAS:
            world=rays@_rotation(camera['rpy_deg']).T
            angle=np.arctan2(world[...,1],world[...,0])
            vertical=world[...,2]/np.hypot(world[...,0],world[...,1])
            frames.append(np.stack((100+angle*30,120+vertical*30,np.full_like(angle,160)),axis=-1).clip(0,255).astype(np.uint8))
        pano=stitch_views(frames,w,h,70.,CAMERAS,output_width=ow)
        theta=np.radians(-95)+(np.arange(ow)+.5)/ow*np.radians(190)
        expected=100+theta*30
        # Centre strip is covered by all calibrated views, including overlap.
        np.testing.assert_allclose(pano[h//2,10:-10,0],expected[10:-10],atol=2.)
        self.assertLess(float(np.max(np.abs(np.diff(pano[h//2,:,0].astype(float))))),3.)
        before=_cached_maps.cache_info().hits
        stitch_views(frames,w,h,70.,CAMERAS,output_width=ow)
        self.assertGreater(_cached_maps.cache_info().hits,before)


if __name__=='__main__':unittest.main()
