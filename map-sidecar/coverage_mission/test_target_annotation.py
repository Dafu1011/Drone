import json,tempfile,unittest
from pathlib import Path
from .target_annotation import annotation,reference_path
from .search_targets import load_task


class TargetAnnotationTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();parent=Path(self.temp.name)
        self.root=parent/'map-sidecar';self.root.mkdir();self.project=parent/'CityAVOS'
        images=self.project/'data/target_image/Scene2';images.mkdir(parents=True)
        (images/'sample.png').write_bytes(b'fixture')
        self.rows=[dict(mission_id='99',scene_id='2',target_pos=[6713.2,-5336.1,-.05],target_text='reference parking lot',
                       target_image_path='data/target_image/Scene2/sample.png')]
        self.save()
    def tearDown(self):self.temp.cleanup()
    def save(self):
        (self.project/'data/target_information_605.json').write_text(json.dumps(self.rows),encoding='utf8')
    def test_ned_marker_conversion_does_not_modify_online_task(self):
        before=load_task(self.root,'99');result=annotation(self.root,'99','Scene2')
        self.assertEqual(result['pointENU'],[-5336.1,6713.2,.05])
        self.assertTrue(result['displayOnly']);self.assertEqual(result['simulatorPresence'],'unverified')
        self.assertEqual(before,load_task(self.root,'99'))
        self.assertNotIn('pointENU',before);self.assertNotIn('target_pos',before)
        self.assertEqual(reference_path(self.root,'99').name,'sample.png')
    def test_wrong_scene_unknown_task_and_invalid_point_are_rejected(self):
        for task,region in [('99','Scene3'),('267',None),('../99',None)]:
            with self.assertRaises(ValueError):annotation(self.root,task,region)
        for point in ([1,2],[1,float('nan'),3],[True,2,3]):
            self.rows[0]['target_pos']=point;self.save()
            with self.assertRaises(ValueError):annotation(self.root,'99')
    def test_reference_cannot_escape_dataset_image_directory(self):
        (self.project/'secret.png').write_bytes(b'not a reference')
        self.rows[0]['target_image_path']='secret.png';self.save()
        with self.assertRaises(ValueError):reference_path(self.root,'99')

if __name__=='__main__':unittest.main()
