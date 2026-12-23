"""Chase-camera render of a canyon mission solved by the UC-08 driver.

    python render_canyon.py OUTPUT_DIR --out canyon_run.gif [--still T out.png]

Terrain is drawn from the same no-fly walls the optimiser received (see make_canyon_case.py).
The aircraft is drawn larger than life so that it can be seen."""
import argparse, csv, sys
import numpy as np, pyvista as pv
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
ap=argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('--out',default='canyon_run.gif'); ap.add_argument('--still',nargs='*',type=float); ap.add_argument('--frames',type=int,default=96); a=ap.parse_args()
R=list(csv.DictReader(open(f'{a.run}/C-01_uf.csv'))); D={k:np.array([float(r[k]) for r in R]) for k in R[0]}
T=D['t']; L=24000.; W=480.
f=lambda x:1250*np.sin(2*np.pi*x/11000.)*np.sin(np.pi*np.clip(x/L,0,1))**.35
# ---- terrain (x, distance to the centreline)
rng=np.random.default_rng(4)
xs=np.arange(-2600,L+9000,170.); ds=np.array([0,75,330,W-15,W+45,W+150,W+250,W+320,W+520,W+800,W+1200,W+1800,W+2700,W+4200.]); hz=np.array([0,0,4,22,235,262,285,520,560,610,640,700,760,820.])
d=np.r_[-ds[:0:-1],ds]; h=np.r_[hz[:0:-1],hz]
X,DD=np.meshgrid(xs,d,indexing='ij'); H=np.tile(h,(len(xs),1)).astype(float)
amp=np.interp(np.abs(d),[0,W,W+45,W+320,W+4200],[2,4,26,75,190]); j=rng.normal(size=H.shape)
wave=np.sin(X/900.+np.sign(DD))*np.cos(X/2300.)
H+=j*amp*.55+wave*amp*.9; H=np.maximum(H,0)
jy=np.where(np.abs(DD)>W+20,rng.uniform(0,55,H.shape)*np.sign(DD),0)
Y=f(X)+DD+jy; P=np.c_[X.ravel(),-Y.ravel(),H.ravel()]
n,m=H.shape; q=np.arange(n*m).reshape(n,m); A,B,C,E=q[:-1,:-1],q[1:,:-1],q[1:,1:],q[:-1,1:]
F=np.concatenate([np.stack([A,B,C],-1).reshape(-1,3),np.stack([A,C,E],-1).reshape(-1,3)])
terr=pv.PolyData(P,np.c_[np.full(len(F),3),F].ravel())
cen=P[F].mean(1); nr=np.cross(P[F[:,1]]-P[F[:,0]],P[F[:,2]]-P[F[:,0]]); nr/=np.linalg.norm(nr,axis=1)[:,None]; nr*=np.sign(nr[:,2:]+1e-9)
hexc=lambda s:np.array([int(s[i:i+2],16) for i in (1,3,5)])/255.
pal=np.array([hexc(c) for c in ('#4a2c3f','#8d4038','#c8633c','#e08a4a','#b9573a','#eda55d','#f3bd78')])
band=np.clip(cen[:,2]/760*6+rng.normal(size=len(cen))*.18,0,5.99); i0=band.astype(int); base=pal[i0]*(1-(band-i0))[:,None]+pal[i0+1]*(band-i0)[:,None]
dc=np.abs(-cen[:,1]-f(cen[:,0])); dq=np.abs((d[:-1]+d[1:])/2); river=np.tile(np.tile(dq<80,n-1),2); base[dc<W-10]=hexc('#6b3d42')
sun=np.array([.35,.80,.42]); sun/=np.linalg.norm(sun); lam=np.clip(nr@sun,0,1)[:,None]
lit=base*(np.array([.36,.33,.50])+np.array([1.05,.86,.62])*lam); lit[river]=hexc('#3c6c93')
HZ=hexc('#f2a069'); TOP=hexc('#2a2f63')
# ---- generic delta jet, nose along +x, right wing along -Y, metres
def jet():
    v=[(9.5,0,0),(3,-.9,.35),(3,.9,.35),(3,0,1.05),(3,0,-.7),(-7,-1.1,.2),(-7,1.1,.2),(-7,0,.8),(-7,0,-.55),
       (3.2,-1,0),(-4.2,-6.2,0),(-6.2,-6.0,0),(-6.4,-1,0),(3.2,1,0),(-4.2,6.2,0),(-6.2,6.0,0),(-6.4,1,0),
       (-3.6,-1.0,.5),(-6.6,-1.9,3.4),(-7.7,-1.9,3.4),(-7,-1.0,.5),(-3.6,1.0,.5),(-6.6,1.9,3.4),(-7.7,1.9,3.4),(-7,1.0,.5),
       (5.4,0,.8),(3.6,-.45,1.0),(3.6,.45,1.0),(1.2,0,1.25),(3.4,0,1.75)]
    t=[(0,1,3),(0,3,2),(0,4,1),(0,2,4),(1,5,7),(1,7,3),(3,7,6),(3,6,2),(1,4,8),(1,8,5),(4,2,6),(4,6,8),(5,8,6),(5,6,7),
       (9,10,11),(9,11,12),(13,15,14),(13,16,15),(17,18,19),(17,19,20),(21,23,22),(21,24,23),(25,29,26),(25,27,29),(26,29,28),(27,28,29)]
    return np.array(v,float),np.array(t),np.array([0]*14+[1]*4+[2]*4+[3]*4)
V,TR,G=jet(); JC=np.array([hexc('#c9d2de'),hexc('#aeb9c9'),hexc('#8d9ab0'),hexc('#ffd27a')]); SC=9.
pl=pv.Plotter(off_screen=True,window_size=(1280,720)); pl.set_background(tuple(HZ),top=tuple(TOP)); pl.enable_anti_aliasing('ssaa')
pl.add_mesh(terr,scalars=np.zeros((len(F),3)),rgb=True,lighting=False,name='t')
jm=pv.PolyData(V.copy(),np.c_[np.full(len(TR),3),TR].ravel()); jm.cell_data['c']=np.zeros((len(TR),3)); pl.add_mesh(jm,scalars='c',rgb=True,lighting=False)
I=lambda k,t:np.interp(t,T,D[k]); pos=lambda t:np.array([I('x',t),-I('y',t),I('h',t)])
nod=pv.PolyData(np.c_[D['x'],-D['y'],D['h']]); pl.add_mesh(nod,color='#a9d0ff',point_size=11,render_points_as_spheres=True,lighting=False)
tt=np.linspace(0,T[-1],1500); full=np.array([pos(t) for t in tt]); pl.add_mesh(pv.lines_from_points(full),color='#a9d0ff',line_width=2.5,opacity=.75,lighting=False)
def body(t):
    g,c,b=(np.radians(I(k,t)) for k in ('gamma_deg','chi_deg','bank_deg'))
    fw=np.array([np.cos(g)*np.cos(c),-np.cos(g)*np.sin(c),np.sin(g)]); r0=np.array([-np.sin(c),-np.cos(c),0]); u0=np.cross(r0,fw)
    return fw,r0*np.cos(b)-u0*np.sin(b),u0*np.cos(b)+r0*np.sin(b)
def FT(s):
    from matplotlib import font_manager as fm
    return ImageFont.truetype(fm.findfont(fm.FontProperties(family=['Inter','DejaVu Sans'],weight='semibold')),s)
def frame(t,trail=[None]):
    p=pos(t); fw,rt,up=body(t); Q=p+SC*(V[:,:1]*fw-V[:,1:2]*rt*-1*-1+V[:,2:]*up); jm.points=Q
    nn=np.cross(Q[TR[:,1]]-Q[TR[:,0]],Q[TR[:,2]]-Q[TR[:,0]]); nn/=np.linalg.norm(nn,axis=1)[:,None]
    jm.cell_data['c']=np.clip(JC[G]*(.62+.6*np.abs(nn@sun))[:,None],0,1)
    if trail[0] is not None: pl.remove_actor(trail[0])
    s=np.linspace(max(0,t-5),t,60); q=np.array([pos(u) for u in s])-fw*SC*7.2; q=q[np.r_[True,np.linalg.norm(np.diff(q,axis=0),axis=1)>1]]
    trail[0]=pl.add_mesh(pv.lines_from_points(q if len(q)>1 else np.array([p-fw,p])).tube(radius=3.4),color='#ffb454',lighting=False)
    pb=pos(max(t-1.9,0)) if t>1.9 else p-fw*420*(1-t/1.9)+(pos(0)-p)*(t/1.9)*0-fw*0
    if t<=1.9: pb=pos(0)-np.array([1,0,0])*220*(1.9-t)
    cam=pb+np.array([0,0,150]); look=pos(min(t+2.2,T[-1])) if t+2.2<=T[-1] else pos(T[-1])+np.array([1,0,0])*300*(t+2.2-T[-1])
    foc=.55*p+.45*look; roll=np.radians(I('bank_deg',t))*.22; vd=(foc-cam)/np.linalg.norm(foc-cam); rr=np.cross(vd,[0,0,1]); rr/=np.linalg.norm(rr); uu=np.cross(rr,vd)
    pl.camera_position=[cam,foc,uu*np.cos(roll)+rr*np.sin(roll)]; pl.camera.view_angle=58; pl.camera.clipping_range=(5,40000)
    z=np.linalg.norm(cen-cam,axis=1); k=(1-np.exp(-(z/7500.)**1.3))[:,None]; terr.cell_data['Data']=np.clip(lit*(1-k)+HZ*k,0,1)
    pl.render(); im=Image.fromarray(pl.screenshot(return_img=True)[:,:,:3]).resize((880,495),Image.LANCZOS); d=ImageDraw.Draw(im,'RGBA')
    x0=24
    for lab,val in (('SPEED',f"{I('V',t):.0f} m/s"),('HEIGHT',f"{I('h',t):.0f} m"),('BANK',f"{abs(I('bank_deg',t)):.0f}° {'R' if I('bank_deg',t)>0 else 'L'}")):
        d.rounded_rectangle((x0,425,x0+118,475),8,fill=(10,18,38,190)); d.text((x0+12,432),lab,font=FT(11),fill=(150,178,214)); d.text((x0+12,447),val,font=FT(19),fill=(255,255,255)); x0+=128
    d.rounded_rectangle((620,399,858,475),8,fill=(10,18,38,190)); mx=lambda x:632+x/L*214; my=lambda y:437-y/2300*27*-1
    for s in (-1,1): d.line([(mx(u),my(f(u)+s*W)) for u in np.linspace(0,L,90)],fill=(224,138,74,255),width=2)
    d.line([(mx(u),my(v)) for u,v in zip(D['x'],D['y'])],fill=(127,180,255,255),width=2); a_,b_=mx(I('x',t)),my(I('y',t)); d.ellipse((a_-4,b_-4,a_+4,b_+4),fill=(255,180,84,255))
    return im
if __name__=='__main__':
    if a.still:
        for i,t in enumerate(a.still): frame(t).save(str(Path(a.out).with_name(f'still_{i}.png')))
    else:
        ims=[frame(t) for t in np.linspace(1.0,T[-1]-3.5,a.frames)]
        sheet=Image.new('RGB',(880,495*6)); [sheet.paste(ims[i*len(ims)//6],(0,495*i)) for i in range(6)]
        q0=sheet.quantize(108,method=Image.Quantize.MEDIANCUT); keep=[c for h_ in ('#ffffff','#eef2f8','#c9d2de','#aeb9c9','#8d9ab0','#6f7b90','#525d73','#ffb454','#ffd27a','#a9d0ff','#7fb4ff','#96b2d6') for c in (int(h_[k:k+2],16) for k in (1,3,5))]
        pal_=Image.new('P',(1,1)); pal_.putpalette((q0.getpalette()[:108*3]+keep+[0]*768)[:768]); g=[i.quantize(palette=pal_,dither=Image.Dither.NONE) for i in ims]
        g[0].save(a.out,save_all=True,append_images=g[1:],duration=70,loop=0,optimize=False)
