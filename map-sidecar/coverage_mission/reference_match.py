"""Conservative instance check for planar signs: reciprocal SIFT + RANSAC.

No dataset positions. Failure means insufficient identity evidence, not absence.
"""
import cv2
import numpy as np


class ReferenceMatcher:
    def __init__(self,image):
        self.image=cv2.imdecode(np.frombuffer(image,np.uint8),cv2.IMREAD_GRAYSCALE)
        if self.image is None:raise ValueError('Invalid reference image')
        self.extractor=cv2.SIFT_create(nfeatures=3000,contrastThreshold=.02)
        self.keypoints,self.descriptors=self.extractor.detectAndCompute(self.image,None)

    def check(self,rgb,bbox):
        image=cv2.imdecode(np.frombuffer(rgb,np.uint8),cv2.IMREAD_GRAYSCALE)
        if image is None:raise ValueError('Invalid candidate image')
        evidence=dict(method='reciprocal_sift_ransac',mutualMatches=0,inliers=0,verified=False)
        keypoints,descriptors=self.extractor.detectAndCompute(image,None)
        if self.descriptors is None or descriptors is None or min(len(descriptors),len(self.descriptors))<2:
            return False,{**evidence,'reason':'insufficient_features'}
        matcher=cv2.BFMatcher()
        forward=matcher.knnMatch(self.descriptors,descriptors,k=2)
        reverse=matcher.knnMatch(descriptors,self.descriptors,k=2)
        back={(a.queryIdx,a.trainIdx) for a,b in reverse if a.distance<.7*b.distance}
        h,w=image.shape;x,y,X,Y=np.asarray(bbox)*[w,h,w,h]
        padding=np.array([max(8.,(X-x)*.2),max(8.,(Y-y)*.3)])
        good=[];used=set()
        for a,b in forward:
            if a.distance>=.7*b.distance or (a.trainIdx,a.queryIdx) not in back:continue
            q=np.asarray(keypoints[a.trainIdx].pt)
            if np.any(q<[x,y]-padding) or np.any(q>[X,Y]+padding):continue
            # Multiple orientation descriptors at the same pixel are not
            # independent geometric evidence.
            key=tuple(np.round(q/2).astype(int))
            if key in used:continue
            used.add(key);good.append(a)
        evidence['mutualMatches']=len(good)
        if len(good)<10:return False,{**evidence,'reason':'insufficient_mutual_features'}
        a=np.float32([self.keypoints[m.queryIdx].pt for m in good])
        b=np.float32([keypoints[m.trainIdx].pt for m in good])
        matrix,mask=cv2.findHomography(a,b,cv2.RANSAC,2.)
        if matrix is None or mask is None:return False,{**evidence,'reason':'no_consistent_geometry'}
        selected=mask.ravel().astype(bool);count=int(selected.sum())
        span=np.ptp(a[selected],axis=0)/[self.image.shape[1],self.image.shape[0]] if count else np.zeros(2)
        verified=count>=10 and count/len(good)>=.6 and span[0]>=.15 and span[1]>=.08
        evidence.update(inliers=count,inlierRatio=round(count/len(good),3),referenceSpan=span.tolist(),
                        verified=bool(verified),reason='matched' if verified else 'insufficient_spatial_evidence')
        return bool(verified),evidence
