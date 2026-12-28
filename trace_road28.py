import cv2 as cv,numpy as np
from pathlib import Path
photo=cv.imdecode(np.fromfile(next((Path.home()/'Downloads').glob('*7.10.42 PM.jpeg')),np.uint8),1)
H=cv.getPerspectiveTransform(np.float32([[1001,390],[1016,1556],[185,1671],[166,300]]),np.float32([[0,0],[1400,0],[1400,1000],[0,1000]]))
im=cv.warpPerspective(photo,H,(1400,1000))
gray=cv.cvtColor(im,cv.COLOR_BGR2GRAY)
ink=cv.morphologyEx(np.uint8(gray<80),cv.MORPH_CLOSE,np.ones((7,7),np.uint8))
cs=sorted(cv.findContours(ink,cv.RETR_LIST,cv.CHAIN_APPROX_NONE)[0],key=cv.contourArea,reverse=True)
mask=cv.drawContours(np.zeros_like(gray),cs,1,1,-1)
cv.drawContours(mask,cs,2,0,-1)
cv.imwrite('road28-mask.png',mask*255)
cv.imwrite('docs/road28.jpg',im)
