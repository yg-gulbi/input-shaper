"""Embed the three print meshes in a self-contained assembly viewer."""
from pathlib import Path
import base64
import json
import logging
import struct

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
NAMES = ("rg2_handle", "ball_38", "goal_cup")
PAGE = r"""<!doctype html>
<html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>진자 조립 미리보기 · Input Shaper V2</title>
<style>
*{box-sizing:border-box}body{margin:0;color:#173146;background:#f4f7f9;font:15px/1.6 system-ui,sans-serif;word-break:keep-all}
main{max-width:1150px;margin:auto;padding:24px}h1,h2,p{margin:0}small,footer{color:#5b7081;font-size:13px}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:16px}
b{font-size:12px;letter-spacing:2px;color:#007e76}h1{font-size:26px;letter-spacing:-1.2px}h2{font-size:18px;letter-spacing:-.6px}
article{display:grid;grid-template-columns:1fr 330px;background:white;border:1px solid #dbe4e9;border-radius:20px;overflow:hidden}
figure{position:relative;margin:0;background:radial-gradient(#dbe4e8 .8px,transparent 1px) center/20px 20px,linear-gradient(#fafdfe,#ebf2f6);min-height:clamp(540px,76vh,830px)}
canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:none;cursor:grab}canvas:active{cursor:grabbing}
aside{padding:25px;display:flex;flex-direction:column;gap:19px;border-left:1px solid #dee7ea}
nav,.row{display:flex;gap:6px;align-items:center}nav{justify-content:space-between}.row>*{flex:1}
button{font:inherit;cursor:pointer;border:1px solid #dae4e9;border-radius:10px;background:white;color:inherit;padding:8px 12px;font-weight:600}
button:hover{border-color:#007e76}button[aria-pressed=true]{background:#134653;border-color:#134653;color:white}
button:disabled{cursor:auto;opacity:.55}section{display:grid;gap:8px}#list button{text-align:left;display:flex;gap:11px;align-items:center}
i{display:inline-block;width:11px;height:11px;border-radius:50%;background:var(--color);border:1px solid #ffffff50}
#details{font-size:14px;color:#486174}#details strong{font-size:16px;color:#173146}
#view{position:absolute;left:18px;top:14px;pointer-events:none;font-size:14px;color:#3e596b;font-weight:700}
#tools{position:absolute;bottom:12px;left:50%;transform:translateX(-50%);display:flex;gap:5px;white-space:nowrap;align-items:center}
#tools button{padding:6px 13px;font-size:14px}#tools output{font-size:13px;min-width:42px;text-align:center}
input{width:100%;accent-color:#007e76}#height{color:#007e76;font-weight:700;font-variant-numeric:tabular-nums}
footer{margin-top:auto;border-top:1px solid #dae4e9;padding-top:14px}#status{font-size:13px;color:#385665}
@media(max-width:760px){main{padding:12px}article{display:block}figure{min-height:55svh}aside{padding:16px;gap:13px;border-top:1px solid #dee7ea}header{margin-bottom:8px}h1{font-size:21px}#list{grid-template-columns:1fr 1fr}#list h2{grid-column:span 2}header small{display:none}#view{font-size:12px;left:12px;top:10px}}
</style>
<main>
<header><div><b>INPUT SHAPER &nbsp; / &nbsp; V2</b><h1>진자 조립 미리보기</h1></div><small>출력용 STL 3종 · 치수 단위 mm</small></header>
<article>
<figure>
<canvas id="scene" aria-label="진자 조립 모델. 드래그로 회전하고 휠로 확대합니다. 방향키로도 회전할 수 있습니다." tabindex="0"></canvas>
<div id="view"></div>
<div id="tools"><button id="minus" aria-label="축소">−</button><output id="scale"></output><button id="plus" aria-label="확대">＋</button><button id="reset">시점 초기화</button></div>
</figure>
<aside>
<section><nav><h2>공 중심 높이</h2><output id="height"></output></nav>
<div class="row"><button id="air">공중</button><button id="rim">입구</button><button id="land">안착</button></div>
<input id="slide" type="range" min="21" max="60" value="60" step="1" aria-label="컵 받침 하단 기준 공 중심 높이">
<div id="status" aria-live="polite"></div></section>
<section id="list"><h2>모델 선택</h2></section>
<div id="details"></div>
<footer>드래그로 회전하고 휠 또는 두 손가락으로 확대합니다. 높이를 바꾸면 전체 조립 상태가 표시됩니다.<br>줄과 조립 위치는 설계 기준을 나타냅니다. 실제 흔들림은 시뮬레이션하지 않습니다.</footer>
</aside></article></main>
<script>
'use strict';
const data=__MESHES__;
const el=id=>document.getElementById(id), canvas=el('scene'), ctx=canvas.getContext('2d');
const names=['전체 조립','RG2 손잡이','진자 공','목표 컵'];
const colors=['#90a3af','#139e94','#ff9039','#7494b3','#425460'];
const notes=[
'<strong>손잡이 하단 ↔ 공 중심 150 mm</strong><br>줄 Ø1 · 양끝 스토퍼 영역 Ø4 × 3.5<br>공 Ø38 · 컵 내경 Ø40 · 한쪽 여유 1 mm<br>공의 가장 넓은 부분이 입구를 지날 때 두 중심축이 1 mm 벗어나면 공이 컵에 닿습니다. 출력 오차를 제외한 설계 기준입니다.',
'<strong>28 × 22 × 38 mm</strong><br>양쪽 파지 홈 · 줄 관통공 Ø2.2<br>위쪽 매듭 홈 Ø8 · 깊이 6',
'<strong>지름 38 mm</strong><br>평평한 바닥에서 중심까지 18 mm<br>관통공 Ø2.2 · 아래 매듭 홈 Ø7 · 깊이 5',
'<strong>받침 Ø56 · 몸통 Ø46 mm</strong><br>입구 내경 Ø40 · 높이 29<br>바닥 두께 3'
];
function readSTL(encoded){
 const raw=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0)), v=new DataView(raw.buffer);
 const count=v.getUint32(80,true), out=new Float32Array(12*count);
 for(let i=0;i<count;i++)for(let j=0;j<12;j++)out[i*12+j]=v.getFloat32(84+i*50+j*4,true);
 return out;
}
const parts=data.map(readSTL);
function cylinder(radius,length){
 const triangles=[],n=32;
 for(let i=0;i<n;i++){
  const a=2*Math.PI*i/n,b=2*Math.PI*(i+1)/n;
  const point=(r,z)=>[radius*Math.cos(r),radius*Math.sin(r),z];
  const normal=[Math.cos((a+b)/2),Math.sin((a+b)/2),0];
  triangles.push(...normal,...point(a,0),...point(b,0),...point(b,length),
                 ...normal,...point(a,0),...point(b,length),...point(a,length),
                 0,0,1,0,0,length,...point(a,length),...point(b,length),
                 0,0,-1,0,0,0,...point(b,0),...point(a,0));
 }
 return new Float32Array(triangles);
}
const cord=cylinder(.5,195),stopper=cylinder(2,3.5);
let mode=0,h=60,az,pitch,zoom,dx=0,dy=0,frame=0;
function request(){if(!frame)frame=requestAnimationFrame(draw)}
function reset(){az=.54;pitch=[.34,.44,-.44,.67][mode];zoom=1;dx=dy=0;request()}
function resize(){
 const ratio=Math.min(2,Math.max(1.5,window.devicePixelRatio||1));
 canvas.width=Math.round(canvas.clientWidth*ratio);canvas.height=Math.round(canvas.clientHeight*ratio);request();
}
// Orthographic projection and a per-pixel depth buffer allow offline use without WebGL.
function draw(){
 frame=0;
 const W=canvas.width,H=canvas.height,d=W/canvas.clientWidth;
 if(!W||!H)return;
 const ca=Math.cos(az),sa=Math.sin(az),cp=Math.cos(pitch),sp=Math.sin(pitch);
 const center=[124,19,18,14.5][mode];
 const k=zoom*Math.min((H-116*d)/[255,61,54,68][mode],W/[95,65,58,78][mode]);
 const image=ctx.createImageData(W,H), pixels=image.data, depth=new Float32Array(W*H).fill(-Infinity);
 function paint(mesh,offset,index){
  const rgb=parseInt(colors[index].slice(1),16), r=rgb>>16,g=rgb>>8&255,b=rgb&255;
  const p=new Float64Array(9);
  for(let i=0;i<mesh.length;i+=12){
   const nx=ca*mesh[i]+sa*mesh[i+1],nf=sa*mesh[i]-ca*mesh[i+1];
   const ny=cp*mesh[i+2]-sp*nf,nz=sp*mesh[i+2]+cp*nf;
   if(nz<=0)continue;
   for(let j=0;j<9;j+=3){
    const x=mesh[i+j+3],y=mesh[i+j+4],z=mesh[i+j+5]+offset-center,f=sa*x-ca*y;
    p[j]=W/2+dx*d+k*(ca*x+sa*y);p[j+1]=H/2+(dy-6)*d-k*(cp*z-sp*f);p[j+2]=sp*z+cp*f;
   }
   const minX=Math.max(0,Math.ceil(Math.min(p[0],p[3],p[6]))),maxX=Math.min(W-1,Math.floor(Math.max(p[0],p[3],p[6])));
   const minY=Math.max(0,Math.ceil(Math.min(p[1],p[4],p[7]))),maxY=Math.min(H-1,Math.floor(Math.max(p[1],p[4],p[7])));
   const ax=p[3]-p[0],ay=p[4]-p[1],bx=p[6]-p[0],by=p[7]-p[1],det=ax*by-ay*bx;
   if(Math.abs(det)<1e-8)continue;
   const light=.55+.55*Math.max(0,-.44*nx+.74*ny+.51*nz)+.10*Math.max(0,nx);
   const shine=40*Math.pow(Math.max(0,-.25*nx+.42*ny+.87*nz),24)+8*(1-nz);
   for(let y=minY;y<=maxY;y++)for(let x=minX;x<=maxX;x++){
    const dx=x-p[0],dy=y-p[1],u=(dx*by-dy*bx)/det,v=(dy*ax-dx*ay)/det;
    if(u<-.000001||v<-.000001||u+v>1.000001)continue;
    const z=p[2]+(p[5]-p[2])*u+(p[8]-p[2])*v,q=y*W+x;
    if(z<=depth[q])continue;
    depth[q]=z;pixels[q*4]=r*light+shine;pixels[q*4+1]=g*light+shine;
    pixels[q*4+2]=b*light+shine;pixels[q*4+3]=255;
   }
  }
 }
 if(!mode||mode===1)paint(parts[0],mode?0:h+150,1);
 if(!mode||mode===2)paint(parts[1],mode?0:h-18,2);
 if(!mode||mode===3)paint(parts[2],0,3);
 if(!mode){paint(cord,h-13,4);paint(stopper,h-16.5,4);paint(stopper,h+182,4)}
 ctx.putImageData(image,0,0);
 if(!mode&&zoom<=1.1&&Math.abs(pitch)<.96){
  const x=W/2+dx*d-Math.max(42*d,29*k), top=H/2+(dy-6)*d-k*cp*(h+150-center),bottom=top+150*k*cp;
  ctx.strokeStyle='#7695a4';ctx.fillStyle='#496675';ctx.lineWidth=d;
  ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,bottom);
  for(const y of [top,bottom]){ctx.moveTo(x-4*d,y);ctx.lineTo(x+4*d,y)}
  ctx.stroke();ctx.font='600 '+(13*d)+'px system-ui';ctx.textAlign='right';ctx.fillText('150 mm',x-8*d,(top+bottom)/2+4*d);
 }
 el('scale').textContent=Math.round(100*zoom)+'%';
}
function choose(index){
 mode=index;buttons.forEach((b,i)=>b.setAttribute('aria-pressed',String(i===mode)));
 el('details').innerHTML=notes[mode];el('view').textContent=names[mode]+'  /  mm';reset();
}
const buttons=names.map((name,i)=>{
 const b=document.createElement('button');b.innerHTML='<i style="--color:'+colors[i]+'"></i>'+name;
 b.onclick=()=>choose(i);el('list').append(b);return b;
});
function move(z){
 if(mode)choose(0);h=+z;el('slide').value=h;el('height').textContent=h+' mm';
 for(const [id,z] of Object.entries(positions))el(id).setAttribute('aria-pressed',String(h===z));
 el('status').textContent=h===21?'공이 바닥에 닿고 가장 넓은 부분은 입구보다 8 mm 아래에 있습니다.':
  h===29?'공의 가장 넓은 부분이 입구와 같은 높이입니다. 실물 시험에서는 이 순간의 수평 흔들림을 확인하세요.':
  '공 중심은 입구보다 '+Math.abs(h-29)+' mm '+(h>29?'위':'아래')+'에 있습니다. 공 하단과 컵 안쪽 바닥 사이는 '+(h-21)+' mm입니다.';
 request();
}
function magnify(f,point){
 const next=Math.max(.45,Math.min(4,zoom*f)),factor=next/zoom;
 const rect=canvas.getBoundingClientRect();
 const x=point?point.clientX-rect.left-rect.width/2:0,y=point?point.clientY-rect.top-rect.height/2+6:0;
 dx=next<=1?0:x+(dx-x)*factor;dy=next<=1?0:y+(dy-y)*factor;
 zoom=next;request();
}
function rotate(x,y){az+=x*.012;pitch=Math.max(-1.56,Math.min(1.56,pitch+y*.009));request()}
const positions={air:60,rim:29,land:21};
for(const [id,z] of Object.entries(positions))el(id).onclick=()=>move(z);
el('slide').oninput=e=>move(e.target.value);
el('reset').onclick=reset;el('plus').onclick=()=>magnify(1.2);el('minus').onclick=()=>magnify(1/1.2);
canvas.onwheel=e=>{e.preventDefault();magnify(Math.exp(-e.deltaY*.0012),e)};
const pointers=new Map();
function distance(){const [a,b]=pointers.values();return Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY)}
canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);pointers.set(e.pointerId,e)};
canvas.onpointermove=e=>{
 const old=pointers.get(e.pointerId);if(!old)return;
 const pinch=pointers.size===2?distance():0;pointers.set(e.pointerId,e);
 if(pinch){
  const [a,b]=pointers.values();
  magnify(distance()/pinch,{clientX:(a.clientX+b.clientX)/2,clientY:(a.clientY+b.clientY)/2});
 }else rotate(e.clientX-old.clientX,e.clientY-old.clientY);
};
canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=e=>pointers.delete(e.pointerId);
canvas.onkeydown=e=>{
 const delta={ArrowLeft:[-10,0],ArrowRight:[10,0],ArrowDown:[0,10],ArrowUp:[0,-10]}[e.key];
 if(delta){e.preventDefault();rotate(...delta)}
};
choose(0);move(60);resize();new ResizeObserver(resize).observe(canvas);
</script></html>"""

def build():
    meshes = []
    for stem in NAMES:
        data = (ROOT / 'print' / (stem + '.stl')).read_bytes()
        count, = struct.unpack_from('<I', data, 80)
        if not count or len(data) != 84 + 50 * count:
            raise ValueError(f'{stem} requires binary STL')
        logging.info('mesh=%s triangles=%d bytes=%d', stem, count, len(data))
        meshes.append(base64.b64encode(data).decode('ascii'))
    out = HERE / 'index.html'
    out.write_text(PAGE.replace('__MESHES__', json.dumps(meshes)), encoding='utf-8')
    logging.info('saved=%s bytes=%d', out, out.stat().st_size)

if __name__ == '__main__':
    (ROOT / 'logs').mkdir(exist_ok=True)
    logging.basicConfig(filename=ROOT / 'logs/interactive_build.log', level=logging.INFO,
                        format='%(asctime)s %(levelname)s %(message)s')
    logging.info('START V2 units=mm h=21..60 rim=29 offset=150 cord_d=1 cord_length=195 stoppers=4x3.5')
    try:
        build()
    except Exception:
        logging.exception('END failed')
        raise
    logging.info('END success')
