import numpy as np
from scipy.ndimage import label

class Coverage:
    def __init__(self,world):
        self.world=world; n=world.w*world.h
        self.seen=np.zeros(n,bool); self.count=np.zeros(n,np.uint32)
        self.last_seen=np.full(n,-1.); self.first_seen=np.full(n,-1.)
        self.observations=0; self.repeat=0; self.false_predicted=0; self.predicted_count=0
        self.current=None; self.history=[]; self.events=[]

    def observe(self,prediction,confirmed,elapsed,pose):
        confirmed=np.asarray(confirmed,bool)&self.world.target.ravel()&prediction['visible']
        new=confirmed&~self.seen
        self.repeat+=int((confirmed&self.seen).sum()); self.observations+=int(confirmed.sum())
        self.count[confirmed]+=1; self.last_seen[confirmed]=elapsed; self.first_seen[new]=elapsed
        self.seen|=confirmed; self.current=prediction
        self.events.append(dict(t=round(elapsed,3),pose=pose.public(),new=np.flatnonzero(new).tolist(),
                                visible=np.flatnonzero(prediction['visible']).tolist(),
                                blocked=np.flatnonzero(prediction['blocked']).tolist(),
                                unknown=np.flatnonzero(prediction['unknown']).tolist()))
        self.history.append(dict(t=round(elapsed,3),area=round(float(self.seen.sum()*self.world.resolution**2),3)))
        return int(new.sum())

    def metrics(self):
        area=self.world.resolution**2; target=self.world.target.ravel(); remaining=target&~self.seen
        labels,n=label(remaining.reshape(self.world.h,self.world.w))
        sizes=np.bincount(labels.ravel())[1:]
        return dict(targetArea=round(float(target.sum()*area),2),coveredArea=round(float(self.seen.sum()*area),2),
                    coverage=round(float(self.seen.sum()/max(1,target.sum())),5),remainingArea=round(float(remaining.sum()*area),2),
                    largestUnseenArea=round(float(sizes.max()*area),2) if n else 0,
                    unknownArea=round(float((target&~self.world.known.ravel()).sum()*area),2),
                    repeatRatio=round(self.repeat/max(1,self.observations),5),
                    predictionFalsePositiveRate=round(self.false_predicted/max(1,self.predicted_count),6),
                    observedFrames=len(self.history),areaMeaning='grid-sampled area estimate')

    def states(self):
        target=self.world.target.ravel(); states=np.zeros(len(target),np.uint8)
        states[target]=1; states[target&~self.world.known.ravel()]=4
        if self.current:
            states[self.current['unknown']&target]=4
            states[self.current['blocked']&target]=3
        states[self.seen]=2  # historical coverage ALWAYS wins over current occlusion
        return states.tolist()
