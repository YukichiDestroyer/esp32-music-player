# step139: 電池の絵の見本(battery_preview.png)を作る。
# batshape.h をそのまま JavaScript に読みかえて Edge(ヘッドレス)で描くので、本体と同じ形になる。
#   python battery_preview.py [出す PNG]
# 色は .ino の THEMES から読む
import os, pathlib, re, subprocess, sys, tempfile

here = pathlib.Path(__file__).resolve().parent
root = here.parent
out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else here / 'battery_preview.png').resolve()

js = (root / 'batshape.h').read_text(encoding='utf-8')
js = re.sub(r'//[^\n]*', '', js).replace('#pragma once', '')
js = re.sub(r'namespace bs \{', '', js)
js = js[:js.rindex('}')]
js = re.sub(r'const int (\w+)\[\w+\]\s*=\s*\{([^}]*)\}', r'const \1 = [\2]', js)
js = re.sub(r'const int ', 'const ', js)
js = re.sub(r'inline int (\w+)\(([^)]*)\)', lambda m: 'function %s(%s)' % (m[1], m[2].replace('int ', '')), js)
js = re.sub(r'\bint ', 'let ', js)

ino = next(root.glob('*.ino')).read_text(encoding='utf-8')
body = ino[ino.index('const Theme THEMES[THEME_COUNT] = {'):]
body = body[body.index('{') + 1:body.index('\n};')]
body = re.sub(r'//[^\n]*', '', body)
TFT = dict(BLACK=0, WHITE=0xFFFF, YELLOW=0xFFE0, CYAN=0x07FF, GREEN=0x07E0, GREENYELLOW=0xB7E0, ORANGE=0xFDA0,
           RED=0xF800, MAGENTA=0xF81F, DARKGREY=0x7BEF)
def col(s):
    s = s.strip()
    if s.startswith('RGB565'):
        r, g, b = [int(v, 0) for v in re.findall(r'0x[0-9A-Fa-f]+', s)]
        return '#%02x%02x%02x' % (r, g, b)
    v = TFT[s[4:]] if s.startswith('TFT_') else int(s, 0)
    return '#%02x%02x%02x' % ((v >> 11) * 255 // 31, (v >> 5 & 63) * 255 // 63, (v & 31) * 255 // 31)
themes = []
for m in re.finditer(r'\{\s*"([^"]+)",(.*?)\}', body, re.S):
    f = re.findall(r'RGB565\([^)]*\)|TFT_\w+|0x[0-9A-Fa-f]+|true|false', m[2])
    themes.append([m[1], col(f[0]), col(f[4 - 0]) if False else col(f[4]), col(f[10]), col(f[12]), col(f[15])])
    # 名前・地・字・黄(warn)・緑(ok)・赤(err)。f は bg,header,htext,hwarn,text,label,bar,barbg,sel,edit,warn,link,ok,act,caution,err
assert len(themes) == 11, len(themes)

html = '''<!doctype html><meta charset="utf-8"><body style="margin:0;background:#666"><canvas id="c"></canvas><script>
%s
const T=%s;const S=3,CW=[112,112,112,112,112,150,112],RH=26,LX=130;
const H=['100%%','60%%','15%%','4ブロック 60%%','満充電','充電中','USBのみ'];
const c=document.getElementById('c');c.width=LX+CW.reduce((a,b)=>a+b)*1.0*1+0;let W=LX;for(const w of CW)W+=w;c.width=W;c.height=34+T.length*(RH*S-8);
const g=c.getContext('2d');g.fillStyle='#222';g.fillRect(0,0,c.width,c.height);g.font='15px "Yu Gothic UI",sans-serif';g.textBaseline='middle';g.fillStyle='#fff';
let x=LX;H.forEach((h,i)=>{g.fillText(h,x+6,17);x+=CW[i]});
function shape(t,ox,oy,pct,blk,col,bolt1,warn,bg,glass){const w=BODY_W[t]+NUB_W[t],h=BODY_H[t];
 for(let y=0;y<h;y++)for(let q=0;q<w;q++){const k=pix(t,q,y,pct,blk);if(k==EDGE||k==FILL){g.fillStyle=col;g.fillRect(ox+q*S,oy+y*S,S,S);
  if(glass&&k==FILL){g.fillStyle=y<h/2?'rgba(255,255,255,.3)':'rgba(0,0,0,.28)';g.fillRect(ox+q*S,oy+y*S,S,S)}}}
 if(bolt1){const bx=(BODY_W[t]-BOLT_W)>>1,by=(h-BOLT_H)>>1;for(let y=-1;y<=BOLT_H;y++)for(let q=-1;q<=BOLT_W;q++){const k=bolt(q,y);if(k){g.fillStyle=k==1?warn:bg;g.fillRect(ox+(bx+q)*S,oy+(by+y)*S,S,S)}}}}
T.forEach((a,t)=>{const y0=34+t*(RH*S-8),h=RH*S-8;g.fillStyle=a[1];g.fillRect(LX,y0,W-LX,h);g.fillStyle='#fff';g.font='15px "Yu Gothic UI"';g.fillText(a[0],10,y0+h/2);
 const cy=y0+(h-BODY_H[t]*S)/2;let x=LX;const P=[[100,0,a[2],0],[60,0,a[2],0],[15,0,a[3],0],[60,1,a[2],0],[100,0,a[4],0],[74,0,a[2],1],[74,0,a[2],0]];
 P.forEach((p,i)=>{let ox=x+6;if(i==5){g.fillStyle=a[2];g.font='33px "MS Gothic"';g.save();g.beginPath();g.rect(x,y0,CW[i],h);g.clip();g.font='17px "MS Gothic"';g.fillText('約74%%',x+4,y0+h/2);g.restore();ox=x+58}
  if(i<6)shape(t,ox,cy,p[0],p[1],p[2],p[3],a[3],a[1],t==6);x+=CW[i]})});
</script>''' % (js, __import__('json').dumps(themes, ensure_ascii=False))
html = html.replace(",'USBのみ'", '').replace('CW=[112,112,112,112,112,150,112]', 'CW=[112,112,112,112,112,160]')
with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
    p = pathlib.Path(d) / 'p.html'
    p.write_text(html, encoding='utf-8')
    edge = next(e for e in (r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',
                            r'C:\Program Files\Microsoft\Edge\Application\msedge.exe') if os.path.exists(e))
    subprocess.run([edge, '--headless=new', '--disable-gpu', '--no-first-run', '--hide-scrollbars', '--user-data-dir=' + d + r'\u',
                    '--window-size=850,805', '--screenshot=' + str(out), p.as_uri()], timeout=40,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
print(out, out.exists())
