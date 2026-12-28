"""Lesson-assisted steering. Only strengthen a turn supported by both lane edges."""
import numpy as np
from lesson import features
from compare_lessons import nearest
from drive import road_steering

class Assist:
    def __init__(self, archive):
        with np.load(archive) as data:
            x=data['examples']
            self.x=x/np.maximum(np.linalg.norm(x,axis=1,keepdims=True),1e-6)
            self.y=data['labels']

    def predict(self,frame,path,wheel):
        v=features(frame)
        scores=np.einsum('ij,j->i',self.x,v/max(np.linalg.norm(v),1e-6))
        ids=np.argpartition(-scores,14)[:15]
        hint=self.y[ids].mean()
        direction=np.sign(wheel-50)
        width=frame.shape[1]
        if (len(path)>=5 and scores[ids].mean()>.65 and direction*hint>=.6
            and (path[-1][0]-width/2)*direction>.035*width
            and (path[-1][0]-path[0][0])*direction>.012*width
            and (path[0][0]-width/2)*direction>-.035*width):
            return float(np.clip(wheel+direction*min(24,abs(hint)*30),0,100))
        return wheel
