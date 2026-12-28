"""Render a forward camera from the board. Only the evaluator knows the map."""
import cv2 as cv
import numpy as np
from autonomy import Pilot, Settings, camera_model


def simulate(radius=100,reverse=False,model=None,offset=0,record=False,seed=None):
    photo = cv.resize(cv.imread('docs/road28.jpg'),(1000,700))
    mask = cv.resize(cv.imread('road28-mask.png',0),(1000,700),interpolation=cv.INTER_NEAREST)
    if seed is not None:
        rng = np.random.default_rng(seed)
        y,x = np.indices(mask.shape,dtype=np.float32)
        dx = rng.uniform(-24,24)*np.sin(y/110)*np.sin(np.pi*x/1000)
        dy = rng.uniform(-22,22)*np.sin((x-296)/100)*np.sin(np.pi*y/700)
        mapping = np.float32(np.dstack((x+dx,y+dy)))
        mask = cv.remap(mask,mapping,None,cv.INTER_NEAREST)
        photo = cv.remap(photo,mapping,None,cv.INTER_LINEAR)
        photo = cv.convertScaleAbs(photo,alpha=rng.uniform(.75,1.12))
    field = cv.distanceTransform(mask,cv.DIST_L2,5)
    model = model or camera_model()
    cfg = Settings(algorithm='dashes',wheelbase=.15,lock=np.degrees(np.arctan(.15*205/radius)),
                   top=34,corner=17)
    pilot = Pilot(cfg,model)
    pos = np.array([296.,74.+offset])
    yaw = np.pi if reverse else 0.
    queue = [(0.,0.)]*2
    least = 999
    history = []
    if record:
        from race_log import draw
        import subprocess
        video = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo',
            '-pix_fmt','bgr24','-s','1140x360','-r','25','-i','-','-c:v','libx264',
            '-pix_fmt','yuv420p','-movflags','+faststart','output/dash-drive.mp4'],stdin=subprocess.PIPE)
    # Only the lower rows can see the road. Keep the optical model and
    # output resolution identical while avoiding a warp of the hidden sky.
    frame = np.full((360,640,3),170,np.uint8)
    lower = np.asarray(model['H'])@np.array([[1,0,0],[0,1,171],[0,0,1]])
    for tick in range(2200):
        u,v = np.cos(yaw),np.sin(yaw)
        transform = np.array([[-v*205,u*205,pos[0]],[u*205,v*205,pos[1]],[0,0,1]])
        cv.warpPerspective(photo,transform@lower,(640,189),dst=frame[171:],
            flags=cv.INTER_LINEAR|cv.WARP_INVERSE_MAP,borderValue=(170,170,170))
        cmd = pilot.update(frame,tick*.04,.04)
        pilot.dashes.render = record
        box = np.rint(np.array([[-34,-18],[34,-18],[34,18],[-34,18]])@[[u,v],[-v,u]]+pos).astype(np.int32)
        x,y,w,h = cv.boundingRect(box)
        body = cv.fillConvexPoly(np.zeros((h,w),np.uint8),box-(x,y),1)
        gap = field[y:y+h,x:x+w][body>0].min()
        least = min(least,gap)

        history.append([tick,*pos,yaw,gap,cmd.wheel,cmd.speed])
        if record and tick%2==0:
            board = photo.copy()
            cv.polylines(board,[np.int32(np.array(history)[:,1:3])],False,(0,255,170),6)
            cv.fillConvexPoly(board,box,(52,35,13))
            cv.arrowedLine(board,tuple(np.int32(pos-22*np.array([u,v]))),
                           tuple(np.int32(pos+22*np.array([u,v]))),(0,200,255),7)
            panel = cv.resize(board,(500,360))
            view = draw(frame,cmd,pilot.detector.ground,tick*.04,0,0,25,labels=False)
            cv.putText(view,f'CAMERA ONLY    2x     {tick*.04:.1f} s',(18,42),0,.7,(25,25,25),2)
            cv.putText(view,f'Body clearance   {gap:.0f} mm',(18,82),0,.65,(25,25,25),2)
            video.stdin.write(np.hstack((panel,view)).tobytes())
        if gap<=0 or not cmd.speed or (abs(yaw-(np.pi if reverse else 0))>5.8 and abs(pos[1]-74)<55 and (pos[0]-296)*(-1 if reverse else 1)>=0 and abs(pos[0]-296)<15):
            status = 'contact' if gap<=0 else 'lost' if not cmd.speed else 'lap'
            break
        queue.append((cmd.wheel,cmd.speed))
        wheel,speed = queue.pop(0)
        step = speed*.04*1.8*205/100
        pos += step*np.array([u,v])
        yaw += step*np.tan(np.radians(cfg.lock*(wheel-50)/50))/(205*.15)
    else:
        status = 'timeout'
    if record:
        video.stdin.close()
        if video.wait():
            raise RuntimeError("video export failed")
        cv.polylines(photo,[np.int32(np.array(history)[:,1:3])],False,(0,255,170),4)
        cv.imwrite('output/dash.jpg',photo)
        cv.imwrite('output/view.jpg',frame)
    return status,tick,round(float(least),1),pos.round(),round(yaw,2)


if __name__=='__main__':
    from pathlib import Path
    Path('output').mkdir(exist_ok=True)
    for rev in (False,True):
        print(rev,simulate(reverse=rev,record=not rev))
