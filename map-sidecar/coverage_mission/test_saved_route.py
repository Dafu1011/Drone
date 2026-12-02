import copy
import unittest
import numpy as np

from .saved_route import SavedRouteBuilder
from .m1.camera_fov import Camera, Pose
from .world import demo_world


class SavedRouteTests(unittest.TestCase):
    def preview(self):
        frames = [dict(pose=Pose(x,y,20,yaw,-45).public(),kind=kind,time=t)
            for t,(x,y,yaw,kind) in enumerate([(15,15,0,'start'),(25,15,90,'transit'),
                (25,15,90,'observe'),(25,25,0,'transit'),(25,25,0,'observe'),(15,15,0,'complete')])]
        return dict(id='selected-purple', options=dict(speed=5,hfov=120),
                    layers=[dict(z=20,height=20,route=dict(frames=frames,points=[f['pose'] for f in frames],duration=20))])

    def args(self, world):
        return dict(world=world,current=Pose(10,15,20,0,-45),home=Pose(10,15,20,0,-45),
                    camera=Camera(hfov=90),seen=np.zeros(world.target.size,bool),budget_remaining=600,
                    navigation=world,options=dict(speed=2,clearance=3))

    def test_pins_original_order_and_camera_headings_and_accounts_connectors(self):
        preview=self.preview(); original=copy.deepcopy(preview)
        builder=SavedRouteBuilder(preview); preview['layers'][0]['route']['frames'][2]['pose']['x']=80
        result=builder(**self.args(demo_world('single',1)))
        frames=result['route']['frames']; source=[f for f in frames if f['sourceFrame'] is not None]
        self.assertEqual([f['pose'] for f in source],[f['pose'] for f in original['layers'][0]['route']['frames']])
        self.assertEqual(result['routeExecution']['sourceObservationCount'],2)
        self.assertGreater(result['routeExecution']['requiredBudget'],result['route']['duration'])
        self.assertEqual(frames[-1]['pose']['x'],10)
        self.assertEqual(frames[0]['pose']['x'],10)
        self.assertAlmostEqual(result['routeExecution']['actualFov'],90)
        self.assertEqual(result['routeExecution']['sourcePoints'][2]['x'],25)
        self.assertTrue(all(not f.get('visibleCells') for f in frames))

    def test_rejects_unsafe_observation_instead_of_dropping_it(self):
        world=demo_world('single',1)
        preview=self.preview(); preview['layers'][0]['route']['frames'][2]['pose']=Pose(50,50,20,90,-45).public()
        with self.assertRaisesRegex(ValueError,'observation/turn'):
            SavedRouteBuilder(preview)(**self.args(world))

    def test_unsafe_interpolation_can_detour_without_reordering_observations(self):
        world=demo_world('single',1)
        preview=self.preview(); preview['layers'][0]['route']['frames'][1]['pose']=Pose(50,50,20,90,-45).public()
        result=SavedRouteBuilder(preview)(**self.args(world))
        self.assertEqual(result['routeExecution']['safetyDetours'][0]['skippedTransitFrames'],[1])
        self.assertEqual([f['sourceFrame'] for f in result['route']['frames'] if f['kind']=='observe'],[2,4])
        args=self.args(world); args['options']['allowSafetyDetours']=False
        with self.assertRaises(ValueError): SavedRouteBuilder(preview)(**args)


if __name__=='__main__': unittest.main()
