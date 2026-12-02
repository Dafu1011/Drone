import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from . import search_cli
from .search_targets import load_task,load_dataset_start,task_catalog,scene_bounds
from .world import demo_world,atlas_world


ROOT=Path(__file__).resolve().parents[1]
SHORTCUT=dict(default_mode='fly',default_budget=600,default_start='dataset')


class TaskRoutingTests(unittest.TestCase):
    def test_all_dataset_tasks_route_by_scene_id_and_keep_target_truth_private(self):
        rows=json.loads((ROOT.parent/'CityAVOS/data/target_information_605.json').read_text(encoding='utf-8-sig'))
        catalog=task_catalog(ROOT)
        self.assertEqual(catalog['taskCount'],len(rows))
        self.assertEqual({x['id'] for x in catalog['scenes']},{'Scene'+str(r['scene_id']) for r in rows})
        self.assertEqual(sum(x['taskCount'] for x in catalog['scenes']),len(rows))
        for row in rows:
            with self.subTest(task=row['mission_id']):
                task=load_task(ROOT,row['mission_id']);start=load_dataset_start(ROOT,row['mission_id'])
                self.assertEqual(task['region'],'Scene'+str(row['scene_id']))
                self.assertEqual(start['region'],task['region']);self.assertEqual(start['taskId'],task['id'])
                self.assertTrue(Path(task['reference']).is_file())
                self.assertNotIn('target_pos',task);self.assertNotIn('target_pos',start)
                self.assertNotIn('initialNED',task)

    def test_task90_resolves_scene2_and_wrong_explicit_scene_still_fails(self):
        self.assertEqual(load_task(ROOT,'090')['region'],'Scene2')
        self.assertEqual(load_task(ROOT,90,'Scene2')['id'],'90')
        with self.assertRaisesRegex(ValueError,'belongs to Scene2'):load_task(ROOT,90,'Scene3')
        with self.assertRaisesRegex(ValueError,'Unknown target task'):load_task(ROOT,999999)
        for value in ('x',0,-1,'90.1',True):
            with self.subTest(value=value),self.assertRaises(ValueError):load_task(ROOT,value)

    def test_ambiguous_dataset_ids_are_not_silently_routed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'map-sidecar';data=Path(tmp)/'CityAVOS/data';data.mkdir(parents=True)
            (data/'target_information_605.json').write_text(json.dumps([dict(mission_id='1',scene_id='1')]*2))
            with self.assertRaisesRegex(ValueError,'duplicate'):task_catalog(root)

    def test_scene_bounds_include_all_public_starts_and_preserve_existing_scene3_comparisons(self):
        atlas=json.loads((ROOT/'data/atlas-current.json').read_text(encoding='utf-8-sig'))
        rows=json.loads((ROOT.parent/'CityAVOS/data/target_information_605.json').read_text(encoding='utf-8-sig'))
        for item in atlas['regions']:
            if not item['id'].startswith('Scene'):continue
            bounds=scene_bounds(ROOT,item['id'],item['bounds'])
            if item['id'] in ('Scene1','Scene3'):self.assertEqual(bounds,item['bounds'])
            for row in rows:
                if 'Scene'+str(row['scene_id'])!=item['id']:continue
                north,east=row['initial_pos'][:2]
                with self.subTest(region=item['id'],task=row['mission_id']):
                    self.assertTrue(bounds[0]<east<bounds[2] and bounds[1]<north<bounds[3])
        source=[dict(mission_id=1,scene_id=2,initial_pos=[20,5,-10,0,0,0],target_pos=[1e6]*3)]
        with patch('coverage_mission.search_targets._task_rows',return_value=(ROOT,source)):
            self.assertEqual(scene_bounds(ROOT,'Scene2',[0,0,10,10]),[0,0,10,30])

    def test_north_scene_atlas_loader_honors_expanded_roi(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);folder=root/'data/atlases/test';folder.mkdir(parents=True)
            manifest=dict(version='test',sceneId='test',fingerprint='test',regions=[dict(id='Scene4',bounds=[0,0,4,4])],
                          tiles=[dict(id='tile',status='captured',bounds=[-2,-2,6,6],resolution=1)])
            (root/'data/atlas-current.json').write_text(json.dumps(manifest))
            np.savez(folder/'tile-dsm.npz',elevation=np.zeros((8,8)))
            w=atlas_world(root,'Scene4',1,bounds=[-1,-1,5,5])
            self.assertEqual(w.bounds,[-1,-1,5,5]);self.assertEqual(w.surface.shape,(6,6))
            self.assertTrue(w.known.all())

    def test_short_entry_and_explicit_legacy_flags(self):
        args,_=search_cli.parse_args(['90'],**SHORTCUT)
        self.assertEqual((args.task,args.region,args.mode,args.budget,args.start),('90',None,'fly',600,'dataset'))
        args,_=search_cli.parse_args(['--task','266','--mode','fly','--region','Scene3','--budget','300','--start','current'],**SHORTCUT)
        self.assertEqual((args.task,args.region,args.budget,args.start),('266','Scene3',300,'current'))
        args,_=search_cli.parse_args(['90','--mode','observe'],**SHORTCUT)
        self.assertEqual(args.start,'current')
        args,_=search_cli.parse_args(['90','--no-auto-takeoff'],**SHORTCUT)
        self.assertEqual(args.start,'current')
        args,_=search_cli.parse_args(['--mode','synthetic'],**SHORTCUT)
        self.assertEqual((args.task,args.start),('1','current'))
        args,_=search_cli.parse_args([])
        self.assertEqual((args.mode,args.budget,args.start),('synthetic',300,'current'))

    def test_missing_or_duplicate_task_does_not_start_default_flight(self):
        for argv in ([],['90','--task','90']):
            with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit) as e:
                search_cli.parse_args(argv,**SHORTCUT)
            self.assertEqual(e.exception.code,2)

    def test_check_mode_resolves_map_without_controller_or_recording_side_effects(self):
        with patch.object(search_cli,'DistrictAtlas'),patch.object(search_cli,'scene_world',return_value=demo_world()) as world,\
             patch.object(search_cli,'load_dataset_start',return_value=dict(initialNED=[50,12,-20,0,0,0])),\
             patch('coverage_mission.airsim_adapter.AirSimAdapter') as adapter,patch.object(search_cli,'LocalVisualDetector') as detector,\
             patch.object(search_cli,'LivePublisher') as publisher,patch.object(search_cli,'save_result') as save:
            output=io.StringIO()
            with contextlib.redirect_stdout(output):search_cli.main(['90','--check'],**SHORTCUT)
            self.assertIn('90 -> Scene2',output.getvalue());self.assertIn('Check passed',output.getvalue())
            self.assertIn('plannedGroundENU',output.getvalue())
            self.assertEqual(world.call_args.args[1],'Scene2')
            adapter.assert_not_called();detector.assert_not_called();publisher.assert_not_called();save.assert_not_called()

    def test_check_fails_when_dataset_start_cannot_be_used(self):
        with patch.object(search_cli,'DistrictAtlas'),patch.object(search_cli,'scene_world',return_value=demo_world()),\
             patch('coverage_mission.airsim_adapter.AirSimAdapter') as adapter,\
             contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()) as output:
            with self.assertRaises(SystemExit) as e:search_cli.main(['90','--check'],**SHORTCUT)
            self.assertEqual(e.exception.code,1)
            self.assertIn('outside the selected Scene ROI',output.getvalue());adapter.assert_not_called()

    def test_scene_listing_has_no_flight_or_map_load(self):
        with patch.object(search_cli,'DistrictAtlas') as atlas,patch.object(search_cli,'LivePublisher') as publisher,\
             contextlib.redirect_stdout(io.StringIO()) as output:
            search_cli.main(['--list-scenes'],**SHORTCUT)
        for scene in range(1,7):self.assertIn('Scene'+str(scene),output.getvalue())
        atlas.assert_not_called();publisher.assert_not_called()


if __name__=='__main__':unittest.main()
