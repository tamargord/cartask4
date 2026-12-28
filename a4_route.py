"""Manual border traces from 899 x 1599 overhead photograph. Offline only."""
from photo_sim import *
outer=[(183,857),(192,767),(204,663),(215,550),(225,457),(243,395),(261,363),(284,340),(317,321),(363,302),(414,290),(455,290),(482,296),(538,316),(576,340),(611,380),(642,435),(652,466),(656,514),(644,580),(617,639),(623,654),(648,673),(693,706),(730,740),(754,779),(772,813),(787,869),(790,917),(783,963),(758,1007),(702,1066),(654,1107),(626,1121),(571,1129),(500,1125),(412,1105),(354,1097),(300,1076),(240,1029),(214,993),(195,942)]
inner=[(240,856),(250,741),(263,624),(276,522),(287,462),(302,426),(345,381),(372,365),(417,349),(465,352),(510,365),(548,391),(568,427),(589,502),(582,545),(569,577),(548,614),(546,640),(554,673),(571,698),(612,732),(658,771),(678,800),(707,865),(708,897),(696,936),(667,981),(639,1007),(574,1036),(519,1043),(474,1037),(404,1016),(341,991),(299,966),(260,916),(246,886)]
sheet=[[443,730],[624,747],[606,1010],[416,990]]
corners=[[239,271],[781,293],[801,1151],[147,1105]]
H=cv2.getPerspectiveTransform(np.float32(corners),np.float32([[0,0],[1,0],[1,1],[0,1]]))
def project(points):
    return cv2.perspectiveTransform(np.float32([points]),H)[0]
a,b,c,d=project(sheet)
size=np.array([420/(b[0]-a[0]+c[0]-d[0]),594/(d[1]-a[1]+c[1]-b[1])])
def xy(points):
    return project(points)*size
def length(points):
    return float(np.linalg.norm(np.diff(xy(points+[points[0]]),axis=0),axis=1).sum())
im=np.full((round(size[1]),round(size[0]),3),(40,31,23),np.uint8)
edges=[np.int32(np.round(xy(t))) for t in (outer,inner)]
im,mask,w=corridor(im,*edges)
im[mask>0]=(192,221,242)
cv2.polylines(im,edges,True,(68,165,250),2,cv2.LINE_AA)
cv2.polylines(im,[np.int32(xy(sheet))],True,(138,120,108),2)
front,rear,left,right=xy([[744,805],[751,863],[732,833],[763,829]])
pos=(front+rear)/2
heading=np.rad2deg(np.arctan2(*(front-rear)[::-1]))
print('sheet-derived mm',size,'mean width',w,'loop',(length(outer)+length(inner))/2,'body',np.linalg.norm(front-rear),np.linalg.norm(left-right),'heading',heading)
for t,at in [('A4 reference',(325,735)),('27 DEC   /   BORDER MAP',(165,330)),('Estimated dimensions',(165,365))]:
    cv2.putText(im,t,at,0,.67,(238,235,222),1,cv2.LINE_AA)
cv2.arrowedLine(im,tuple(np.int32(rear)),tuple(np.int32(front)),(175,62,28),7,cv2.LINE_AA,tipLength=.32)
cv2.imwrite('output/a4-map.png',im)
p=dict(start=pos,heading=heading,body_width_units=[68/w,36/w],widths_per_step=.025,delay_frames=3,finish_tolerance=.35)
results=[]
for first in [.89,.55,.35]:
    for radius in [100,150,200,250,300]:
        res=run(dict(p,first=first),radius/w,geometry=(im,mask,w))
        results.append([first,radius,res['status'],res['steps'],round(res['minimum_gap_in_widths']*w)])
print(results)
Path('output/a4-trials.json').write_text(json.dumps(results,indent=2))
straight=xy([[218,810]])[0]
for first in [.89,.55,.35]:
    for radius in [100,150,200,250,300]:
        res=run(dict(p,start=straight,heading=89,first=first),radius/w,geometry=(im,mask,w))
        results.append([first,radius,res['status'],res['steps'],round(res['minimum_gap_in_widths']*w)])
print(results[15:])
import csv
with open('output/a4-trials.csv','w',newline='') as stream:
    writer=csv.writer(stream)
    writer.writerow(['start','near_view_mm','assumed_radius_mm','outcome','steps','estimated_min_gap_mm'])
    for i,(first,radius,outcome,steps,gap) in enumerate(results):
        writer.writerow(['photo' if i<15 else 'straight',round(first*w/.64),radius,outcome,steps,gap])
