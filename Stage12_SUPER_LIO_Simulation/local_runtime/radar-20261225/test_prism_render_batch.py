import importlib.util
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'))
spec=importlib.util.spec_from_file_location('world_markers',ROOT/'sim/src/world_markers.py')
world=importlib.util.module_from_spec(spec);spec.loader.exec_module(world)


class PrismBatchTest(unittest.TestCase):
    def test_rotated_boxes_keep_exact_bounds_surface_and_volume(self):
        self.assertTrue(hasattr(world,'prism_triangle_vertices'),'batched visual geometry is not implemented')
        rng=np.random.default_rng(25)
        for _ in range(20):
            x,y=rng.uniform(-20,20,2);hx,hy=rng.uniform(.05,.3,2)
            yaw=rng.uniform(-np.pi,np.pi);z0=rng.uniform(0,3);height=rng.uniform(.1,1)
            points=world.prism_triangle_vertices([(x,y,hx,hy,yaw,z0,z0+height)])
            self.assertEqual(points.shape,(36,3))
            centered=points-np.array([x,y,z0+height/2])
            c,s=np.cos(yaw),np.sin(yaw)
            local=centered@np.array([[c,-s,0],[s,c,0],[0,0,1]])
            self.assertTrue(np.allclose(local.min(axis=0),[-hx,-hy,-height/2]))
            self.assertTrue(np.allclose(local.max(axis=0),[hx,hy,height/2]))
            triangles=centered.reshape(-1,3,3)
            normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
            self.assertTrue(np.all(np.sum(normals*triangles.mean(axis=1),axis=1)>0))
            area=np.linalg.norm(normals,axis=1).sum()/2
            self.assertAlmostEqual(area,8*hx*hy+4*height*(hx+hy),places=9)
            volume=np.sum(triangles[:,0]*np.cross(triangles[:,1],triangles[:,2]))/6
            self.assertAlmostEqual(volume,4*hx*hy*height,places=9)


if __name__=='__main__':unittest.main()
