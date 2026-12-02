import io
import json
import unittest
from unittest.mock import Mock,patch
import numpy as np
from .m1.camera_fov import Camera,Pose
from .search_targets import LocalVisualDetector


class ContextTests(unittest.TestCase):
    def detector(self,description):
        d=LocalVisualDetector.__new__(LocalVisualDetector)
        d.task=dict(description=description);d.reference='data:image/png;base64,fixture';d.opener=Mock()
        return d

    def response(self,value):
        return io.BytesIO(json.dumps(dict(choices=[dict(message=dict(content=json.dumps(value)))])).encode())

    def frame(self):
        camera=Camera(64,48);pose=Pose(0,0,20,0,-90)
        return dict(rgb=b'original full frame',stamp=123,camera=camera,pose=pose,R=camera.rotation(pose),depth=np.full((48,64),20.))

    def primary(self):return self.response(dict(present=True,score=.95,bbox=[.4,.4,.6,.6]))

    def test_matching_object_with_wrong_landmark_is_rejected_before_localization(self):
        d=self.detector('A purple sign next to the ICBC logo')
        d.opener.open.side_effect=[self.primary(),self.response(dict(visible_names=['China Merchants Bank']))]
        with patch('coverage_mission.search_targets.localize') as localize:
            result=d.detect(self.frame(),20)
        self.assertTrue(result['valid']);self.assertFalse(result['present']);self.assertFalse(result['contextVerified'])
        self.assertEqual(result['rejectionReason'],'description_context_mismatch');localize.assert_not_called()
        self.assertEqual(d.opener.open.call_count,2)
        request=d.opener.open.call_args.args[0];messages=json.loads(request.data)['messages']
        self.assertNotIn('ICBC',json.dumps(messages));self.assertEqual(len(messages[0]['content']),2)

    def test_matching_context_still_requires_depth_localization(self):
        d=self.detector('A purple sign next to the ICBC logo')
        d.opener.open.side_effect=[self.primary(),self.response(dict(visible_names=['ICBC'])),self.response(dict(matches=True))]
        result=d.detect(self.frame(),20)
        self.assertTrue(result['contextVerified']);np.testing.assert_allclose(result['pointENU'],[0,0,0],atol=1e-8)

    def test_same_brand_without_reference_identity_cannot_become_a_detection(self):
        d=self.detector('A purple sign next to the ICBC logo')
        d.reference_matcher=Mock();d.reference_matcher.check.return_value=(False,dict(inliers=0,verified=False))
        d.opener.open.side_effect=[self.primary(),self.response(dict(visible_names=['ICBC'])),self.response(dict(matches=True))]
        with patch('coverage_mission.search_targets.localize') as localize:
            result=d.detect(self.frame(),20)
        self.assertFalse(result['present']);self.assertTrue(result['contextVerified'])
        self.assertFalse(result['appearanceVerified']);localize.assert_not_called()
        self.assertEqual(result['rejectionReason'],'reference_identity_not_verified')

    def test_unstructured_context_result_is_not_accepted_as_true(self):
        d=self.detector('A purple sign next to the ICBC logo')
        d.opener.open.side_effect=[self.primary(),self.response(dict(visible_names=['ICBC'])),self.response(dict(matches='false'))]
        with self.assertRaisesRegex(ValueError,'description verification'):d.detect(self.frame(),20)

    def test_verification_shares_original_detection_deadline(self):
        d=self.detector('A purple sign next to the ICBC logo');d.opener.open.return_value=self.primary()
        with patch('coverage_mission.search_targets.time.monotonic',side_effect=[0.,0.,21.]):
            with self.assertRaises(TimeoutError):d.detect(self.frame(),20)
        self.assertEqual(d.opener.open.call_count,1)

    def test_object_name_without_relational_context_keeps_primary_detection(self):
        d=self.detector('A coffee shop named CENTRAL ALL-STAR');d.opener.open.return_value=self.primary()
        result=d.detect(self.frame(),20)
        self.assertTrue(result['present']);self.assertNotIn('contextVerified',result)
        self.assertEqual(d.opener.open.call_count,1)

    def test_specific_bank_name_is_not_confused_with_bank_of_china(self):
        self.assertEqual(LocalVisualDetector.landmark_name('Industrial and Commercial Bank of China'),'ICBC')
        self.assertEqual(LocalVisualDetector.landmark_name('中国工商银行'),'ICBC')
        self.assertEqual(LocalVisualDetector.landmark_name('招商銀行'),'CMB')
        self.assertIsNone(LocalVisualDetector.landmark_name('unreadable'))

    def test_landmark_reading_time_cannot_extend_original_deadline(self):
        d=self.detector('A sign next to ICBC');d.opener.open.return_value=self.response(dict(visible_names=['ICBC']))
        with patch('coverage_mission.search_targets.time.monotonic',side_effect=[0.,21.]):
            with self.assertRaises(TimeoutError):d.verify_context(b'rgb',[.1,.1,.2,.2],20)
        self.assertEqual(d.opener.open.call_count,1)


if __name__=='__main__':unittest.main()
