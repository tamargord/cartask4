"""Clockwise paper circuits. POINTS retains the Dec 24 right-straight start."""
import math
import numpy as np
import cv2

POINTS = np.array([
 (660,730),(655,820),(654,880),(635,974),(597,1052),(535,1109),
 (449,1164),(350,1182),(237,1195),(208,1185),(173,1144),(153,1090),
 (162,1035),(207,984),(266,967),(301,971),(338,998),(411,1018),
 (450,1010),(493,978),(514,940),(513,887),(504,851),(474,834),
 (426,824),(355,842),(284,835),(226,806),(151,749),(101,688),
 (76,617),(67,528),(83,465),(123,404),(183,345),(244,313),
 (303,305),(377,311),(454,330),(517,358),(561,410),(619,496),
 (648,557),(662,636)],float)


# Dashed center in docs/track-2026-12-25/06.jpeg, starting up the left straight.
DEC25 = np.array([
 (220,800),(220,680),(218,595),(226,546),(251,491),(286,449),
 (327,410),(365,388),(400,365),(435,358),(530,357),(700,359),
 (726,362),(765,384),(791,410),(805,451),(806,485),(796,515),
 (777,544),(744,579),(710,622),(678,667),(662,713),(655,762),
 (660,792),(676,822),(712,877),(735,918),(750,956),(757,996),
 (751,1032),(735,1075),(706,1117),(669,1158),(636,1182),
 (600,1196),(544,1204),(480,1206),(434,1203),(390,1192),
 (348,1176),(302,1150),(267,1124),(241,1093),(227,1060),
 (222,1008),(219,920)],float)


class PaperTrack:
    def __init__(self, width=.66, *, dec25=False):
        points, pixels = (DEC25, 48) if dec25 else (POINTS, 76)
        # Smooth a periodic
        # arc-length interpolation so the join has no heading jump.
        p = np.vstack((points, points[0])) * [1,-1] * width / pixels
        d = np.r_[0,np.linalg.norm(np.diff(p,axis=0),axis=1).cumsum()]
        t = np.arange(0,d[-1],.01)
        xy = np.column_stack([np.interp(t,d,v) for v in p.T])
        n = max(1,round(width*22))
        xy = sum(np.roll(xy,i,axis=0) for i in range(-n,n+1))/(2*n+1)
        self.xy = xy - xy.min(axis=0)
        self.width = width
        self.s = np.r_[0,np.linalg.norm(np.diff(self.xy,axis=0),axis=1).cumsum()]
        self.length = self.s[-1]+math.dist(self.xy[0],self.xy[-1])

    def pose(self, reverse):
        x,y = self.xy[0]
        dx,dy = self.xy[1]-self.xy[-1]
        return float(x),float(y),math.atan2(dy,dx)+math.pi*reverse

    def coordinates(self,x,y):
        delta = self.xy - (x,y)
        ds = np.einsum('ij,ij->i',delta,delta)
        i = ds.argmin()
        return self.s[i],math.sqrt(ds[i])

    def clearance(self,x,y):
        from simulator import CAR_RADIUS
        return self.width/2-self.coordinates(x,y)[1]-CAR_RADIUS

    def surface(self, ppm, margin):
        w,h = np.ceil((self.xy.max(axis=0)+2*margin)*ppm).astype(int)
        tex = np.full((h,w,3),222,np.uint8)
        pts = np.rint((self.xy+margin)*ppm).astype(np.int32)
        ink = (42,32,31)
        for size,color in [(self.width,ink),(self.width*.93,(222,222,222))]:
            cv2.polylines(tex,[pts],True,color,round(size*ppm),cv2.LINE_AA)
        spacing = self.length/round(self.length/.18)
        for a in np.arange(0,self.length,spacing):
            i,j = np.searchsorted(self.s,[a,a+.084])
            cv2.polylines(tex,[pts[i:j]],False,ink,round(.034*ppm),cv2.LINE_AA)
        return tex

class PaperController:
    """Pure pursuit using only camera detections and simulated camera calibration."""
    def update(self, frame):
        from overlay import find_dashes, ANALYSIS_WIDTH
        height,dashes = find_dashes(frame)
        pitch = math.radians(3)
        focal = ANALYSIS_WIDTH*405/640
        points = []
        for x,y,area in dashes:
            v = (y-height/2)/focal
            depth = .115/(math.sin(pitch)+v*math.cos(pitch))
            forward = .08+depth*(math.cos(pitch)-v*math.sin(pitch))
            right = depth*(x-ANALYSIS_WIDTH/2)/focal
            if .28 < forward < .84 and abs(right)<.26 and area>8:
                points.append((forward,right,round(x*frame.shape[1]/ANALYSIS_WIDTH),
                               round(y*frame.shape[0]/height)))
        if not points:
            return [],50.,0.
        points.sort()
        f,r,_,_ = min(points,key=lambda p:abs(p[0]-.44)+.3*abs(p[1]))
        angle = math.atan2(.30*r,f*f+r*r)
        turn = max(-1.,min(1.,angle/math.radians(28)))
        return [(x,y) for _,_,x,y in points],50+50*turn,52-25*abs(turn)
