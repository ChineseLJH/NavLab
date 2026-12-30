"""Static scientific figure for the 04 stair audit. Each column covers one tread inset."""
import csv
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont


def plot(folder):
    with (folder/'stairs.csv').open() as f:
        rows = list(csv.DictReader(f))
    img = Image.new('RGB',(2220, 1640),'#ffffff')
    draw = ImageDraw.Draw(img)
    ink, gray = '#162d45', '#466178'
    blue, amber, green = '#1658aa', '#aa4815', '#007661'

    def label(x,y,s,size=17,fill=ink,anchor='lm'):
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size*2,index=2)
        draw.text((2*x,2*y),s,fill=fill,font=font,anchor=anchor)

    label(30,34,'楼梯上的点来自哪里？',28)
    label(1080,35,'BuildingFull 04    /    每列为一级台阶的中心区',17,gray,'rm')
    label(30,77,'原始回波方向',17)
    for x, color, s in [(194,blue,'雷达在点上方'),(378,amber,'雷达在点下方'),(580,gray,'无回波')]:
        label(x,77,'●  '+s,17,color)
    label(1080,77,'低代价格数    /    每区共 80 格',17,gray,'rm')
    for j,key in enumerate(['12','23','34']):
        y = 124+217*j
        group = [r for r in rows if r['flight']==key]
        front = [r for r in group if r['map']=='front']
        hba = [r for r in group if r['map']=='hba']
        label(30,y,key[0]+' 楼 → '+key[1]+' 楼',20)
        for i,s in enumerate(['回波来源占比','前端 · 膨胀前','前端 · 膨胀后','HBA · 膨胀后']):
            label(30,y+39+39*i,s,16,gray)
        for i,(r,h) in enumerate(zip(front,hba,strict=True)):
            x=191+i*81
            label(x+36,y,r['step'],17,ink,'mm')
            total=int(r['returns'])
            fill=blue if total else '#e4e9ef'
            draw.rectangle((2*x,2*y+58,2*x+144,2*y+98),fill=fill)
            if total and int(r['from_below']):
                width=round(144*int(r['from_below'])/total)
                draw.rectangle((2*x,2*y+58,2*x+width,2*y+98),fill=amber)
            if not total:
                label(x+36,y+39,'—',14,gray,'mm')
            for k,value in enumerate([r['before'],r['after'],h['after']]):
                top = y+63+k*39
                opacity = int(value)/80
                bg = tuple(round(a+(b-a)*opacity) for a,b in zip((235,244,242),(0,118,97)))
                draw.rectangle((2*x,2*top,2*x+144,2*top+62),fill=bg)
                label(x+36,top+15,value,17,'white' if opacity>.59 else green,'mm')
    label(30,779,'橙色表示从下往上扫描，可能打在楼梯底面。数字为 PCT 代价 ≤ 20 的格数，无法单独证明能落足。',17,gray)
    img.save(folder/'stairs.png')


if __name__ == '__main__':
    plot(Path(sys.argv[1]))
