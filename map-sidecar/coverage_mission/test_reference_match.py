import unittest
from unittest.mock import Mock,patch
import cv2
import numpy as np
from .reference_match import ReferenceMatcher


class ReferenceMatchTests(unittest.TestCase):
    def fixture(self,seed=123):
        rng=np.random.default_rng(seed);image=np.full((200,300,3),220,np.uint8)
        for x,y,r in rng.integers([10,10,2],[290,190,12],size=(100,3)):
            cv2.circle(image,(int(x),int(y)),int(r),tuple(map(int,rng.integers(0,200,3))),-1)
        return image

    def png(self,image):return cv2.imencode('.png',image)[1].tobytes()

    def test_same_reference_survives_perspective_change(self):
        reference=self.fixture();source=np.float32([[0,0],[299,0],[299,199],[0,199]])
        target=np.float32([[70,40],[340,60],[320,250],[50,230]])
        image=cv2.warpPerspective(reference,cv2.getPerspectiveTransform(source,target),(400,300))
        matched,details=ReferenceMatcher(self.png(reference)).check(self.png(image),[.1,.1,.9,.9])
        self.assertTrue(matched,details)

    def test_unrelated_instance_and_wrong_candidate_box_are_rejected(self):
        reference=self.fixture();matcher=ReferenceMatcher(self.png(reference))
        self.assertFalse(matcher.check(self.png(self.fixture(999)),[0,0,1,1])[0])
        frame=np.zeros((400,600,3),np.uint8);frame[100:300,250:550]=reference
        self.assertFalse(matcher.check(self.png(frame),[0,0,.2,.2])[0])
