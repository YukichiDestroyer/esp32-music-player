import sys, json
sys.path.insert(0, sys.argv[1])
from icons import ICONS, rows

LABELS = {
  'play': '再生中', 'pause': '一時停止', 'bt': 'BT', 'wired': '有線', 'shuffle': 'シャッフル', 'repeat': 'リピート(全曲)',
  'repeat1': 'リピート(1曲)', 'speaker': '音量', 'folder': 'フォルダ', 'note': '曲', 'playlist': 'プレイリスト',
  'queue': '再生中のリスト', 'gear': '設定', 'moon': 'スリープタイマー・暗くなるまで', 'sliders': '音の調整・イコライザー',
  'power': '電源を切る', 'sun': '明るさ', 'palette': 'テーマ', 'clock': '自動で電源を切る', 'screen': '消えるまで',
  'ffwd': '飛ぶ秒数', 'keys': 'ファンクションキー', 'info': '情報', 'speed': '速さ', 'pitch': '高さ',
  'usb': 'USB 給電', 'wait': 'BT 接続待ち',
}
data = {n: rows(n) for n in ICONS}

html = """<!doctype html><html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>アイコンの見本</title>
<style>
body{font-family:sans-serif;background:#202020;color:#eee;margin:16px}
h2{font-size:18px;margin:24px 0 8px}
.grid{display:flex;flex-wrap:wrap;gap:10px}
.cell{width:120px;text-align:center;font-size:12px}
canvas{image-rendering:pixelated;display:block;margin:0 auto 4px}
.screens{display:flex;flex-wrap:wrap;gap:20px}
.screens div{font-size:13px}
</style></head><body>
<h1 style="font-size:20px">step30 アイコンの見本(16×16、1点 = 液晶の1点)</h1>
<p>上は 4倍に拡大したもの。下は液晶と同じ 240×240 の画面を 2倍で描いた見本です(字の形は液晶と少し違います)。</p>
<h2>アイコン一覧(4倍)</h2><div class="grid" id="grid"></div>
<h2>画面の見本(2倍)</h2><div class="screens" id="screens"></div>
<script>
const IC = __DATA__;
const LB = __LABELS__;
function icon(ctx, name, x, y, col, s){ s=s||1; ctx.fillStyle=col;
  IC[name].forEach((r,j)=>{ for(let i=0;i<16;i++) if(r[i]=='#') ctx.fillRect(x+i*s,y+j*s,s,s); }); }
const g=document.getElementById('grid');
for(const n in IC){ const d=document.createElement('div'); d.className='cell';
  const c=document.createElement('canvas'); c.width=c.height=64; const x=c.getContext('2d');
  x.fillStyle='#000'; x.fillRect(0,0,64,64); icon(x,n,0,0,'#fff',4);
  d.appendChild(c); d.appendChild(document.createTextNode(LB[n]||n)); g.appendChild(d); }

const THEMES = {
 'ダーク': {bg:'#000',header:'#1A3A6B',htext:'#fff',text:'#fff',label:'#7b7b7b',bar:'#0ff',barbg:'#333',sel:'#1F5FA8',warn:'#ff0',link:'#0ff',ok:'#0f0',caution:'#fa0'},
 'ライト': {bg:'#F4F4F0',header:'#9CC3EB',htext:'#000',text:'#000',label:'#808080',bar:'#2070D0',barbg:'#D0D0D0',sel:'#C8DFF8',warn:'#9A6A00',link:'#007090',ok:'#008800',caution:'#C05000'},
 '高コントラスト': {bg:'#000',header:'#fff',htext:'#000',text:'#fff',label:'#c0c0c0',bar:'#ff0',barbg:'#404040',sel:'#ff0',warn:'#ff0',link:'#0ff',ok:'#0f0',caution:'#ffa000',mono:'#000'},
};
function battery(ctx,x,y,pct,col){ ctx.strokeStyle=col; ctx.lineWidth=1; ctx.strokeRect(x+0.5,y+0.5,21,11);
  ctx.fillStyle=col; ctx.fillRect(x+22,y+3,2,6); ctx.fillRect(x+2,y+2,Math.round(18*pct/100),8); }
function txt(ctx,s,x,y,col,size,align){ ctx.fillStyle=col; ctx.font=(size||16)+'px sans-serif'; ctx.textAlign=align||'left'; ctx.textBaseline='middle'; ctx.fillText(s,x,y); }
function player(t){ const c=document.createElement('canvas'); c.width=c.height=240; const x=c.getContext('2d');
  x.fillStyle=t.bg; x.fillRect(0,0,240,240);
  x.fillStyle=t.header; x.fillRect(0,0,240,28); txt(x,'ESP32 音楽プレーヤー',112,14,t.htext,15,'center'); battery(x,208,8,72,t.htext);
  txt(x,'曲名',8,42,t.label,14); icon(x,'shuffle',48,34,t.link); icon(x,'repeat',68,34,t.link); txt(x,'x1.25',90,42,t.link,12); txt(x,'3/42',232,42,t.label,12,'right');
  txt(x,'春の歌',8,64,t.text,16);
  icon(x,'play',8,84,t.ok); txt(x,'再生中',28,92,t.ok,16); icon(x,'bt',84,84,t.ok);
  icon(x,'speaker',160,84,t.text); txt(x,'35%',232,92,t.text,16,'right');
  txt(x,'1:23',8,135,t.text,44); txt(x,'/ 4:05',232,150,t.label,14,'right');
  x.fillStyle=t.barbg; x.fillRect(8,180,224,8); x.fillStyle=t.bar; x.fillRect(8,180,76,8);
  for(let k=0;k<3;k++){ x.fillStyle=t.barbg; x.fillRect(k*80+1,218,78,22); txt(x,'F'+(k+1),k*80+4,229,t.link,12); txt(x,['再生','エフェクト','開く'][k],k*80+20,229,t.text,12); }
  return c; }
function list(t){ const c=document.createElement('canvas'); c.width=c.height=240; const x=c.getContext('2d');
  x.fillStyle=t.bg; x.fillRect(0,0,240,240);
  x.fillStyle=t.header; x.fillRect(0,0,240,28); txt(x,'メニュー',120,14,t.htext,15,'center');
  const rows=[['note','曲を選ぶ','>'],['shuffle','シャッフル: オフ',''],['repeat','リピート: 全曲',''],['moon','スリープタイマー','オフ'],
              ['sliders','音の調整','>'],['bt','BT機器','接続中'],['gear','設定','>'],['power','電源を切る','']];
  rows.forEach((r,i)=>{ const y=30+i*23; const sel=i==1; const bg=sel?t.sel:t.bg; x.fillStyle=bg; x.fillRect(0,y,234,23);
    let col=r[0]=='power'?t.caution:t.text; if(sel&&t.mono) col=t.mono;
    icon(x,r[0],4,y+3,col); txt(x,r[1],26,y+12,col,15); if(r[2]) txt(x,r[2],230,y+12,sel&&t.mono?t.mono:t.label,13,'right'); });
  return c; }
function folder(t){ const c=document.createElement('canvas'); c.width=c.height=240; const x=c.getContext('2d');
  x.fillStyle=t.bg; x.fillRect(0,0,240,240);
  x.fillStyle=t.header; x.fillRect(0,0,240,28); txt(x,'Music',120,14,t.htext,15,'center');
  const rows=[['play','このフォルダを再生',t.ok],['folder','アニメ',t.warn],['folder','クラシック',t.warn],['playlist','お気に入り',t.link],
              ['play','春の歌',t.ok],['note','夏の歌',t.text],['note','秋の歌',t.text],['note','冬の歌',t.text]];
  rows.forEach((r,i)=>{ const y=30+i*23; const sel=i==2; x.fillStyle=sel?t.sel:t.bg; x.fillRect(0,y,234,23);
    const col=sel&&t.mono?t.mono:r[2]; icon(x,r[0],4,y+3,col); txt(x,r[1],26,y+12,col,15); });
  return c; }
const sc=document.getElementById('screens');
for(const n in THEMES){ for(const [f,lab] of [[player,'再生画面'],[list,'メニュー'],[folder,'フォルダ']]){
  const d=document.createElement('div'); const c=f(THEMES[n]); c.style.width=c.style.height='480px';
  d.appendChild(c); d.appendChild(document.createTextNode(n+' / '+lab)); sc.appendChild(d); } }
</script></body></html>"""
html = html.replace('__DATA__', json.dumps(data)).replace('__LABELS__', json.dumps(LABELS, ensure_ascii=False))
open(sys.argv[2], 'w', encoding='utf-8').write(html)

# C の配列(1行 = uint16_t、左端が最上位ビット)
out = ['// step30: 16x16 の単色アイコン。tools/icons.py の絵から tools/preview.py で作った(手で直さない)',
       '// 1行 = 2バイト(左の8点が先、左端の点が最上位ビット)。lcd.drawBitmap にそのまま渡せる形', '#pragma once',
       '#include <stdint.h>', '']
names = list(ICONS)
for k, n in enumerate(names):
    out.append('const int IC_%s = %d;' % (n.upper(), k))
out.append('const int IC_COUNT = %d;' % len(names))
out.append('const uint8_t ICON_BITS[IC_COUNT][32] = {')
for n in names:
    vals = []
    for l in rows(n):
        v = int(l.replace('#', '1').replace('.', '0'), 2)
        vals += ['0x%02X' % (v >> 8), '0x%02X' % (v & 0xFF)]
    out.append('  { %s },   // %s' % (', '.join(vals), n))
out.append('};')
open(sys.argv[3], 'w', encoding='utf-8').write('\n'.join(out) + '\n')
