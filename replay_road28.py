"""Render the recorded simulation at 6x using FFmpeg."""
import subprocess
import cv2 as cv
import numpy as np

frames = np.loadtxt('output/road28-drive.csv',delimiter=',',skiprows=1)
photo = cv.resize(cv.imread('docs/road28.jpg'),(1000,700))
trail = np.rint(frames[:,1:3]).astype(np.int32)
video = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo',
    '-pix_fmt','bgr24','-s','1000x780','-r','25','-i','-','-c:v','libx264',
    '-pix_fmt','yuv420p','-movflags','+faststart','output/road28.mp4'],stdin=subprocess.PIPE)
for i in [*range(0,len(frames)-1,6),len(frames)-1]:
    tick,x,y,yaw,gap,laps = frames[i]
    im = cv.copyMakeBorder(photo,80,0,0,0,cv.BORDER_CONSTANT,value=(35,25,19))
    road = im[80:]
    if i:
        cv.polylines(road,[trail[:i+1]],False,(75,48,21),7,cv.LINE_AA)
        cv.polylines(road,[trail[:i+1]],False,(193,255,64),3,cv.LINE_AA)
    def car(points,color):
        c,s = np.cos(yaw),np.sin(yaw)
        pts = np.array(points)@[[c,s],[-s,c]]+[x,y]
        cv.fillConvexPoly(road,np.rint(pts).astype(np.int32),color,cv.LINE_AA)
    car([(-34,-18),(34,-18),(34,18),(-34,18)],(45,30,14))
    car([(-30,-14),(30,-14),(30,14),(-30,14)],(15,184,255))
    car([(-16,-11),(12,-11),(12,11),(-16,11)],(67,46,25))
    car([(0,-8),(10,0),(0,8)],(255,255,255))
    for label,value,left in [('ROAD  28','Simulation   /   6x',24),('LAPS',f'{laps:.2f} / 3',296),
                              ('ELAPSED',f'{tick*.04:.2f} s',510),
                              ('MIN CLEARANCE',f'{frames[:i+1,4].min():.1f} mm',740)]:
        cv.putText(im,label,(left,26),0,.48,(193,255,64),1,cv.LINE_AA)
        cv.putText(im,value,(left,59),0,.76,(250,250,250),2,cv.LINE_AA)
    video.stdin.write(im.tobytes())
cv.imwrite('output/road28-finish.png',im)
video.stdin.close()
if video.wait():
    raise RuntimeError('Video export failed')
