"""Draw the two outdoor routes, tread support counts and PCT stair profile."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def plot(root, folder):
    audit = json.loads((folder/'audit.json').read_text())
    image = Image.new('RGB',(2880,2620),'#f4f7fa')
    d = ImageDraw.Draw(image)
    ink, muted, blue, orange, green = '#152e44','#46617a','#124ccd','#c65310','#067966'

    def text(x,y,s,size=18,color=ink,anchor='lm'):
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size*2,index=2)
        d.text((2*x,2*y),s,font=font,fill=color,anchor=anchor)

    def line(coords,color,width):
        d.line([(2*x,2*y) for x,y in coords],fill=color,width=width*2,joint='curve')

    def path(name):
        return np.loadtxt(folder/(name+'.csv'), delimiter=',',skiprows=1)

    text(42,46,'04   /   同一份三维点云，哪些路能走通？',32)
    text(1397,47,'BuildingFull   ·   Point-LIO   /   0.10 m',18,muted,'rm')
    text(42,100,'室外路径    /    上方为入口目标，下方为绕障目标',21)
    for x,color,label in [(890,blue,'PCT  A*'),(1065,orange,'DFKI 图搜索')]:
        line([(x,100),(x+45,100)],color,4)
        text(x+55,100,label,18,color)
    text(1390,100,'●  圆柱',18,muted,'rm')
    # Plot the lowest layer as context only. The planner uses all layers.
    with np.load(root/'tomograms/building.npz') as tomo:
        x,y = [(np.arange(n)-n//2)*tomo['resolution']+c for n,c in zip(tomo['cost'].shape[1:],tomo['center'])]
        xi,yi = np.where((x>=-2)&(x<35))[0],np.where((y>=-14)&(y<3))[0]
        cost = tomo['cost'][0][np.ix_(xi,yi)].T[::-1]
        z = tomo['ground'][0][np.ix_(xi,yi)].T[::-1]
        rgb = np.full((*z.shape,3),255,dtype='u1')
        rgb[cost>20] = [209,220,230]
        rgb[~np.isfinite(z)] = [232,237,242]
        scale = 7.2
        image.paste(Image.fromarray(rgb).resize((round(len(xi)*scale),round(len(yi)*scale)),Image.Resampling.NEAREST),(108,260))
        def xy(a,b):
            return (54+(a-x[xi[0]]+.05)*36,130+(y[yi[-1]]+.05-b)*36)

    for a,b,r in audit['cylinders_m']:
        if -2<=a<35 and -14+r<=b<3:
            u,v=xy(a,b)
            d.ellipse(((u-r*36)*2,(v-r*36)*2,(u+r*36)*2,(v+r*36)*2),fill='#5b7082')
    for x0 in (5,15,25):
        u,_=xy(x0,0)
        text(u,151,f'{x0} m',16,muted,'mm')
        for b in (-1.25,1.25):
            u,v=xy(x0,b)
            d.rectangle((u*2-14,v*2-14,u*2+14,v*2+14),fill=ink)
    for name,color in [('dfki10',orange),('building',blue)]:
        for key in ['arches','detour']:
            line([xy(*p[:2]) for p in path(name+'_'+key)],color,3)
    for a,b in [(.05,.05),(33.05,.85),(28.05,-11.95)]:
        u,v=xy(a,b)
        d.ellipse((2*u-12,2*v-12,2*u+12,2*v+12),fill=ink)
    text(54,769,'底图为 PCT 最低切片。浅蓝表示高代价，浅灰表示缺测。深色方块为门柱。',16,muted)
    text(42,833,'楼梯踏面    /    每个参考区内的低代价格数',21)
    text(42,872,'从下往上排列，短横线表示原始点云在参考区内无回波。',16,muted)
    for j,(title,entries) in enumerate(zip(['一 → 二楼','二 → 三楼','三 → 四楼'],
        [audit['probes'][:10],audit['probes'][10:21],audit['probes'][21:]])):
        v = 937+76*j
        text(44,v,title,18)
        for i,t in enumerate(entries):
            u = 175+i*49
            color = green if t['low_cost'] else (orange if t['raw'] else muted)
            d.rounded_rectangle((2*u-43,2*v-46,2*u+43,2*v+46),radius=9,fill=color)
            text(u,v,str(t['low_cost']) if t['raw'] else '–',17,'white','mm')
    text(42,1161,'绿色有候选格，橙色有观测但没有低代价格。',16,muted)
    text(765,833,'三楼到四楼    /    上行路径的高度变化',21)
    text(765,872,'横轴为累计三维路径长度，纵轴为地图系地面高度。',16,muted)
    q = path('building_up34')
    dist = np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
    for z0 in [2.2,3.,3.8]:
        v = 1112-(z0-2.2)*114
        line([(843,v),(1388,v)],'#c7d4df',1)
        text(828,v,f'{z0:.1f} m',16,muted,'rm')
    line([(843+a*13,1112-(b-2.2)*114) for a,b in zip(dist,q[:,2])],blue,3)
    for s in (0,10,20,30,40):
        text(843+s*13,1158,f'{s} m',16,muted,'mm')
    line([(43,1211),(1395,1211)],'#c7d4df',1)
    text(43,1256,'仅验证静态规划。封闭三至四楼的楼梯中段后，PCT 上下行均无解。',20)
    text(1395,1256,'NavLab   /   04',20,muted,'rm')
    image.resize((1440,1310),Image.Resampling.LANCZOS).save(folder/'comparison.png')


if __name__ == '__main__':
    plot(*map(Path,sys.argv[1:]))
