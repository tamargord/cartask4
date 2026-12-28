"""Offline geometry test. No radio, live camera or motor access.
Coordinates use the controller's nominal lane width. No metric claims.
"""
import cv2, numpy as np, json, argparse
from pathlib import Path
from autonomy import Settings, Lane, Command
from corridor_mpc import plan

def borders(image,corners,size,trace=None):
    w,h=size
    H=cv2.getPerspectiveTransform(np.float32(corners),np.float32([[0,0],[w-1,0],[w-1,h-1],[0,h-1]]))
    img=cv2.warpPerspective(image,H,(w,h))
    if trace:
        out,inside=[np.int32(np.array(line)*w/600) for line in trace]
        return corridor(img,out,inside)
    gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    ink=(cv2.subtract(cv2.blur(gray,(17,17)),gray)>27).astype('uint8')
    ink=cv2.morphologyEx(ink,cv2.MORPH_CLOSE,np.ones((5,5),'uint8'))
    cs=cv2.findContours(ink,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)[0]
    loops=sorted([c for c in cs if cv2.contourArea(c)>.15*w*h],key=cv2.contourArea,reverse=True)
    if len(loops)!=4:raise ValueError('Check border continuity and perspective corners')
    out,inside=loops[1:3]
    return corridor(img,out,inside)

def corridor(img,out,inside):
    ink=img[:,:,0]
    road=cv2.drawContours(np.zeros_like(ink),[out],0,1,-1)
    cv2.drawContours(road,[inside],0,0,-1)
    width=road.sum()/np.mean([cv2.arcLength(c,True) for c in (out,inside)])
    return img,road,float(width)

def run(profile,radius,save=False,geometry=None):
    cfg=Settings(algorithm='mpc',**json.loads(Path('car.json').read_text()))
    im,mask,w=geometry if geometry is not None else borders(cv2.imread(profile['image']),profile['corners'],profile['size'],profile.get('trace'))
    im=im.copy()
    if save and 'trace' in profile:
        cv2.polylines(im,[np.int32(np.array(line)*im.shape[1]/600) for line in profile['trace']],True,(232,115,20),2,cv2.LINE_AA)
    scale=w/cfg.width
    pos=np.array(profile['start'],float)
    yaw=np.deg2rad(profile['heading'])
    dt=.04
    prev=Command()
    path=[]
    angle=0.
    status='step limit'
    z=profile.get('first',.89)*(1+np.arange(23)*.055)
    u=np.arange(-200,201)*.01
    length,breadth=np.array(profile['body_width_units'])*w
    field=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    least=1e6
    straight=50+cfg.trim
    queue=[straight]*profile['delay_frames']
    for i in range(4000):
        f=np.array([np.cos(yaw),np.sin(yaw)])
        r=np.array([-f[1],f[0]])
        path.append(pos.copy())
        box=np.int32(np.round([pos+a*length*f/2+b*breadth*r/2 for a,b in [(-1,-1),(-1,1),(1,1),(1,-1)]]))
        x,y,b,h=cv2.boundingRect(box)
        body=cv2.fillConvexPoly(np.zeros((h,b),'uint8'),(box-[x,y]).astype('int32'),1)
        if x<0 or y<0 or x+b>mask.shape[1] or y+h>mask.shape[0]:
            status='outside photo';break
        gap=field[y:y+h,x:x+b][body>0].min()
        least=min(least,float(gap/w))
        if gap<=0:
            status='border contact';break
        # Ideal border observations in the car frame; the map never enters plan().
        xy=pos+scale*(f*z[:,None,None]+r*u[None,:,None])
        rows=cv2.remap(mask,xy.astype('float32'),None,cv2.INTER_NEAREST)
        pairs=[]
        anchor=0.
        for row in rows:
            spans=np.flatnonzero(np.diff(row,prepend=0,append=0)).reshape(-1,2)
            opts=[(u[a],u[b]) for a,b in spans if a and b<len(u) and u[a]-.12<anchor<u[b]+.12]
            if not opts:break
            pair=min(opts,key=lambda p:abs(sum(p)/2-anchor))
            pairs.append(pair)
            anchor=sum(pair)/2
        if len(pairs)<4:
            status='insufficient view';break
        l,rgt=np.array(pairs).T
        lane=Lane(np.c_[l,z[:len(l)]],np.c_[rgt,z[:len(l)]],None,1.,min(-l[0],rgt[0])-cfg.body_radius,0.,False)
        result=plan(lane,cfg,prev,dt) if lane.clearance>0 else None
        if result is None:
            status='no clear plan';break
        prev=Command(wheel=result[0],speed=22)
        queue.append(prev.wheel)
        steer=queue.pop(0)-straight
        step=profile['widths_per_step']
        angle+=step*steer/((straight if steer<0 else 100-straight)*radius)
        pos+=step*w*f
        yaw=np.deg2rad(profile['heading'])+angle
        if abs(angle)>5.5 and np.linalg.norm(pos-path[0])<profile.get('finish_tolerance',.15)*w:
            status='lap';break
    if save:
        cv2.polylines(im,[np.int32(path)],False,(60,140,5),4,cv2.LINE_AA)
        cv2.polylines(im,[box],True,(15,35,245),3,cv2.LINE_AA)
        cv2.imwrite(profile.get('preview','output/photo-path.png'),im)
    return dict(radius_in_lane_widths=radius,status=status,steps=i,minimum_gap_in_widths=round(least,3))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('profile',nargs='?',default='photo_reference.json')
    args=p.parse_args()
    profile=json.loads(Path(args.profile).read_text(encoding='utf-8-sig'))
    results=[run(profile,r,i==1) for i,r in enumerate(profile['radius_trials'])]
    print(results)
    Path('output/photo-results.json').write_text(json.dumps(results,indent=2))
