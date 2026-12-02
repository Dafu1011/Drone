"""Whole-dataset startup regression: all public starts, no target truth."""
from pathlib import Path
from types import SimpleNamespace
import unittest

from .district import DistrictAtlas
from .flight_start import dataset_ground_start
from .m1.camera_fov import Camera,Pose
from .planner import Config,Planner
from .search_targets import task_catalog,load_task,load_dataset_start,scene_world,configure_navigation


class DatasetStartupTests(unittest.TestCase):
    def test_every_dataset_task_has_a_default_mapped_start(self):
        root=Path(__file__).resolve().parents[1];catalog=task_catalog(root);atlas=DistrictAtlas(root)
        count=0;groups=0
        self.assertEqual({s['id'] for s in catalog['scenes']},{'Scene'+str(i) for i in range(1,7)})
        for scene in catalog['scenes']:
            world=scene_world(atlas,scene['id']);planner=Planner(world,Camera(),Config(),Pose(0,0,20))
            configure_navigation(SimpleNamespace(world=world,planner=planner));checked=set()
            for task in scene['taskIds']:
                start=load_dataset_start(root,task,scene['id']);load_task(root,task,scene['id']);count+=1
                initial=tuple(start['initialNED'])
                if initial in checked:continue
                checked.add(initial);groups+=1
                with self.subTest(scene=scene['id'],task=task):
                    pose,report=dataset_ground_start(planner,initial,20)
                    self.assertLessEqual(report['horizontalAdjustmentMetres'],15.)
                    self.assertEqual(report['maximumAdjustmentMetres'],15.)
                    i,j=world.index(pose.position[:2]);self.assertEqual(world.calibration_labels[j,i],1)
        self.assertEqual(count,catalog['taskCount']);self.assertEqual(count,605);self.assertEqual(groups,30)
