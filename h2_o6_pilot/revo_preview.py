"""Generate a standalone offline preview using the stationary sample."""
import csv,json
from pathlib import Path
from revo_view import header
root=Path(__file__).resolve().parents[1]
source=root/'03_轨迹和日志/revo_20261225_184214_170561.csv'
with source.open() as f:
    reader=csv.reader(f)
    assert next(reader)==header
    rows=[list(map(int,r)) for r in reader]
assert len(rows)==600
baseline=[]
for offset in (2,21):
    vals=[]
    for j in range(offset,offset+18,3):
        assert all(r[j]==rows[0][j] and r[j+1]==0 for r in rows)
        vals.append(rows[0][j])
    baseline.append(vals)
page=r"""<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>Revo 2 Touch · 双手键盘预览</title>
<style>
*{box-sizing:border-box}body{margin:6vh auto;padding:0 4%;max-width:1150px;background:#101b25;color:#edf4fa;font:16px system-ui}header,footer,.head{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap}
small,p,footer{color:#aec0cf;line-height:1.8}h1{font-size:clamp(22px,3vw,32px);margin:6px 0}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(350px,100%),1fr));gap:18px;margin:26px 0}section{--accent:#60dfcc;background:#192937;border:1px solid #314655;padding:20px;border-radius:16px}section+section{--accent:#ffbf70}
h2{margin:0;color:var(--accent);font-size:21px}button{border:1px solid #486177;background:#243949;color:inherit;border-radius:8px;padding:10px;cursor:pointer;font:inherit}button:hover,button:focus-visible{border-color:white}
.row{display:grid;width:100%;grid-template-columns:100px 1fr 52px;align-items:center;gap:10px;margin:9px 0;text-align:left;background:transparent;border-color:transparent}
.on{border-color:var(--accent);background:#213545}
.track{height:9px;background:#0b151e;position:relative;border-radius:6px}
i,b{display:block;height:100%;background:var(--accent);border-radius:6px}b{position:absolute;width:2px;top:-4px;height:17px;background:white}
output{text-align:right;font:18px monospace}.keys{display:flex;gap:10px}.keys button{flex:1}footer{border-top:1px solid #314655;padding-top:18px;font-size:14px}
</style>
<header><div><small>H2 EDU　 /　 REVO 2 TOUCH　 /　 离线模拟</small><h1>双手键盘预览</h1></div><button onclick="step('r')">R　恢复采样姿态</button></header>
<p>按 1–6 选择单个通道，0 选择全部。每次按键调整 25 个模拟单位。白线为实测静止位置，彩条为模拟位置。</p>
<main></main><footer><span>静止基线　2026-12-25　·　600 帧　·　19.96 Hz</span><span>仅本地预览　 /　 无设备连接</span></footer>
<p>显示范围 0–1000。两个拇指通道独立显示，数值增减不代表已验证的实际运动方向。Esc 锁定输入，回车解锁。</p>
<script>
const base=BASELINE, names=['拇指','拇指辅助','食指','中指','无名指','小指'];
let values=base.map(a=>a.slice()),sel=2,locked=false;
function step(k){
 if(k==='escape') locked=true;
 if(k==='enter') locked=false;
 if(!locked){
 if(k==='r')values=base.map(a=>a.slice());
 if(/^[0-6]$/.test(k))sel=Number(k)-1;
 if(['a','s','k','l'].includes(k)){
 const side='as'.includes(k)?0:1;
 values[side]=values[side].map((v,j)=>sel<0||j===sel?Math.min(1000,Math.max(0,v+('ak'.includes(k)?-25:25))):v);
 }}
 render();
}
function render(){
 document.querySelector('main').innerHTML=values.map((v,s)=>{
 const keys=s?['k','l']:['a','s'];
 return '<section><div class="head"><h2>'+(s?'右手':'左手')+'</h2><button onclick="step(\'0\')">'+(locked?'已锁定 · 回车解锁':sel<0?'全部已选':'0　全选')+'</button></div>'+
 v.map((q,j)=>'<button class="row '+(sel<0||sel===j?'on':'')+'" onclick="step(\''+(j+1)+'\')">'+(j+1)+'　'+names[j]+'<span class="track"><i style="width:'+q/10+'%"></i><b style="left:'+base[s][j]/10+'%"></b></span><output>'+q+'</output></button>').join('')+
 '<div class="keys">'+keys.map((k,i)=>'<button onclick="step(\''+k+'\')">'+k.toUpperCase()+(i?'　增加':'　减少')+'</button>').join('')+'</div></section>';
 }).join('');
}
document.addEventListener('keydown',e=>{
 const k=e.key.toLowerCase();
 if(e.ctrlKey||e.altKey||e.metaKey||!(/^[0-6asklr]$/.test(k)||k==='escape'||k==='enter'))return;
 if(k==='enter'&&!locked)return;
 e.preventDefault();if(!e.repeat)step(k);
});
render();
</script></html>"""
(root/'04_离线验证/Revo2键盘预览.html').write_text(page.replace('BASELINE',json.dumps(baseline)))
