# Makes assets/splash from the splash artwork: splash.jpg without its painted label, bar and icons (the game draws
# live ones), icons.png their shapes. Usage, from a folder with splash/ in it: splash_prep.py ARTWORK
import sys

import cv2
import numpy as np

im=cv2.imread(sys.argv[1]); print(im.shape)
H,W=im.shape[:2]; k=W/1672
def R(x0,y0,x1,y1): return [int(round(v*k)) for v in (x0,y0,x1,y1)]
out=im.copy()
# The label and the icons: their light strokes out, filled from round them.
g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY).astype(np.float32)
bg=cv2.medianBlur(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),0*2+61).astype(np.float32)
m=np.zeros((H,W),np.uint8)
for r in (R(778,752,894,786),R(560,838,1100,895)):
    x0,y0,x1,y1=r; m[y0:y1,x0:x1]=((g-bg)[y0:y1,x0:x1]>14)*255
m=cv2.dilate(m,np.ones((5,5),np.uint8))
out=cv2.inpaint(out,m,4,cv2.INPAINT_TELEA)
# The icons on their own: white, their strokes in the alpha.
x0,y0,x1,y1=R(560,838,1100,895); base=cv2.GaussianBlur(cv2.cvtColor(out,cv2.COLOR_BGR2GRAY),(0,0),3).astype(np.float32)
a=np.clip((g-base-10)/(150-base),0,1)[y0:y1,x0:x1]
cuts=[(580,650),(688,760),(797,874),(914,981),(1028,1080)]
cells=[]
for a0,a1 in cuts:
    c=a[:, a0-560:a1-560]; cell=np.zeros((57,80),np.float32); o=(80-c.shape[1])//2; cell[:,o:o+c.shape[1]]=c; cells.append(cell)
sheet=cv2.resize(np.hstack(cells),None,fx=2,fy=2,interpolation=cv2.INTER_CUBIC); sheet=np.clip(sheet,0,1)
rgba=np.full(sheet.shape+(4,),255,np.uint8); rgba[...,3]=(sheet*255).astype(np.uint8); cv2.imwrite('splash/icons.png',rgba)
# The bar: what is just above and below blended, with the soil's own grain.
for r in (R(494,780,1180,830),):
    x0,y0,x1,y1=r; h=y1-y0
    top=cv2.GaussianBlur(out[y0-10:y0,x0:x1],(0,0),4).mean(0); bot=cv2.GaussianBlur(out[y1:y1+10,x0:x1],(0,0),4).mean(0)
    t=np.linspace(0,1,h)[:,None,None]; b=top[None]*(1-t)+bot[None]*t
    sy=int(700*k); s=out[sy:sy+h,x0:x1].astype(float); f=cv2.GaussianBlur(s,(0,0),9)
    fill=b+(s-f)*np.clip(b.mean(2,keepdims=True)/np.maximum(f.mean(2,keepdims=True),8),0,1)*0.8
    w=np.zeros((H,W),np.float32); w[y0+3:y1-3,x0+3:x1-3]=1; w=cv2.GaussianBlur(w,(0,0),2.5)[y0:y1,x0:x1,None]
    out[y0:y1,x0:x1]=np.clip(out[y0:y1,x0:x1]*(1-w)+fill*w,0,255)
# the garbled plate on the boom
m2=np.zeros((H,W),np.uint8); p=(np.array([[286,281],[330,269],[333,287],[290,301]])*k).astype(np.int32); cv2.fillPoly(m2,[p],255)
out=cv2.inpaint(out.astype(np.uint8),m2,5,cv2.INPAINT_TELEA)
s=2560/W; big=cv2.resize(out,(2560,int(round(H*s))),interpolation=cv2.INTER_LANCZOS4)
big=np.clip(big.astype(float)+0.45*(big.astype(float)-cv2.GaussianBlur(big,(0,0),1.6)),0,255).astype(np.uint8)
cv2.imwrite('splash/splash.jpg',big,[cv2.IMWRITE_JPEG_QUALITY,88]); print(big.shape)
