"""Lay out the three CAD views and dimension marks for a Korean technical sheet."""
import base64, sys
from pathlib import Path
import gi
gi.require_version('Rsvg','2.0')
from gi.repository import Rsvg
src=Path(sys.argv[1])
out=Path(__file__).resolve().parent
def pic(name,x,y,w,h):
    encoded=base64.b64encode((src/(name+'.png')).read_bytes()).decode()
    return f'<image x="{x}" y="{y}" width="{w}" height="{h}" xlink:href="data:image/png;base64,{encoded}"/>'
def label(x,y,txt,size=31,bold=600,color='#142f42',anchor='middle'):
    return f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{bold}" text-anchor="{anchor}" fill="{color}">{txt}</text>'
svg=f'''<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="2320" height="1780" font-family="Noto Sans CJK KR" xml:lang="ko">
<rect width="2320" height="1780" fill="#fcfdfd"/>
<rect x="58" y="45" width="8" height="89" fill="#087970"/>
{label(94,68,'INPUT SHAPER    /    M0609 + RG2',28,700,'#006f6c','start')}
{label(91,133,'레고 미로 실험용 진자와 골인 컵',54,700,'#122c3c','start')}
{label(2255,122,'조립도    /    V1      ·      단위  mm',32,500,'#3b5464','end')}
{pic('suspended',58,185,720,1500)}
{pic('kit',812,185,1450,603)}
{pic('seated',812,936,1450,603)}
<path d="M515 591H672 M488 1306H672" fill="none" stroke="#315461" stroke-width="2" stroke-dasharray="6,7"/>
<path d="M652 591V899 M652 996V1306" fill="none" stroke="#315461" stroke-width="2.6"/>
<path fill="#315461" d="M652 591l-8 20h16z M652 1306l-8-20h16z"/>
{label(652,943,'150 mm',36,700)}
{label(652,982,'유효 길이',26,500)}
{label(1055,842,'RG2 손잡이',34,700)}
{label(1055,889,'28 × 22 × 38',29,500,'#425e6a')}
{label(1444,842,'공',34,700)}
{label(1444,889,'지름 24',29,500,'#425e6a')}
{label(1908,842,'골인 컵',34,700)}
{label(1908,889,'입구 내경 40   ·   높이 21',29,500,'#425e6a')}
{label(1184,1595,'골인 후 안착',34,700)}
{label(1184,1645,'공 중심 높이 14   ·   컵 밑면 기준',28,500,'#425e6a')}
{label(1890,1595,'중앙 단면',34,700)}
{label(1890,1645,'공 아래 매듭 홈 지름 7   ·   깊이 5',28,500,'#425e6a')}
{label(60,1740,'손잡이 하단에서 공 중심까지 150 mm',29,600,'#19394a','start')}
{label(814,1740,'회색 RG2 손가락과 지름 1 mm 줄은 조립 위치를 보여 주는 참고 형상입니다.',28,500,'#425e6a','start')}
</svg>'''
for ratio,dest in [(1,out/'assembly.png'),(.48,src/'check.png')]:
    scaled=svg.replace('width="2320" height="1780"',f'width="{int(2320*ratio)}" height="{int(1780*ratio)}" viewBox="0 0 2320 1780"',1)
    pix=Rsvg.Handle.new_from_data(scaled.encode()).get_pixbuf()
    pix.savev(str(dest),'png',[],[])
    print(dest,pix.get_width(),pix.get_height())
