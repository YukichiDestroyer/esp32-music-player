// step168: 「BT」のタブ(BT の記録を読む・コピー・消す。名前とアドレスは隠せる)、設定に btio・btlg
// step167: 「カセット」の箱に casv・casf・cash
// step166: 設定に「カセット」の箱(cas・casg・casw。CSET・SDEF)、操作の表(FA)に「カセット」
// step51: Wi-Fi モードでスマホ・PC のブラウザに出すページ(1枚だけ。中の JavaScript が /api/... を呼ぶ)
// step159: 「本体」に「インターネットから更新」を足した(/api/net)。netKind は今の版と公開版の比べ方
// step158: 操作の表(FA)に「お気に入り」を足した
// step149: 設定に jack(有線イヤホン)を足した(SETS・SDEF)
// step142: 設定に als・alk(アラームで鳴らすもの・アラーム音)を足した(SETS・SDEF)
// step141: 設定に alm・alh・alt・alv(アラーム)を足した(SETS・SDEF)
// step140: 設定に ledm・ledb・ledg・ledr(LED の役目)を足した(SETS・SDEF)
// step138: 設定に keym(十字キー)・bswp(戻る・メニュー)を足した(SETS・SDEF)
// step135: 開くと clockSync がブラウザの時刻を秒の頭で POST /api/time に送り、上の行に「時計を合わせました」など。設定に topc
// step52: Wi-Fi ツールに移した。「ソフトの更新」は音楽のプログラムを更新する
// 11-19 直し: 音楽のプログラムの名前 step52_wifi_tool.ino.bin にも「Wi-Fi ツールのようです」と出ていた。
//   名前が wifi_tool.ino.bin・wifitool.bin(と「 (1)」付き)のときだけ出す
// step53: 「家の Wi-Fi」を足した(探す・選ぶ・パスワード・覚える・忘れる・家の Wi-Fi で入り直す)
// step54: 「設定」を足した(/api/settings)。下の JavaScript の表(SETS・FA など)の並びは、音楽のプログラムの表と同じにすること
// step55: 「プレイリスト」を足した。行の読み方(plLine)と相対パス(plRel)は、音楽のプログラムの m3uLineToPath・relativePath と同じにすること
// step67: SD カードの一覧に「名前」と、選んで「ここへ動かす」を足した(/api/mv)。動かした曲が入っているプレイリストは plFix が直して保存する
// step68: 「フォルダを送る」と、PC で引っぱって入れる送り方を足した。upStart がフォルダを /api/mkdir で作ってから、1つずつ /api/up で送る
// step77: 設定の「音」に「クロスフェード」(xf)と「重ねない曲」(xfa)を足した(SND・SDEF。値は音楽のプログラムの XF_SECS・XFA_NAMES の何番目か)
// step83: 「画面」に「視覚化の拍」(vzb)、「音」に「重ねる長さ」(xfb)・「拍の頭から」(xfq)を足した(VZB・XFB・XFQ_NAMES の何番目か)
// step84: 「画面」に「USB 暗くなるまで」(dimu)・「USB 消えるまで」(offu)を足した(0 = 電池と同じ、k = 暗くなるまで・消えるまでの k-1 番目)
// step85: 「画面」の表に「電池の記録」(blog。オフ・オン)を足した
// step128: 色に 桜・海・夜・セピア、「画面」に「動き」(anim)を足した
// step119: 「画面」の表に「棒の下がる速さ」(vzf)・「画面いっぱいの絵」(gmf)・「絵の広げ方」(gms)を足した(音楽のプログラムの NAMES の何番目か)
// step130: 目録の案内を「本体が次に起きたときに自動で直す」に変えた
// step70: プレイリストの編集に「目録から探して足す」を足した(catLoad が /.catalog/catalog.bin を読み、catParse が catalog.h と同じ形で読む)
// step127: タグの絵(アルバムアート)を入れる・替える・消す(tgArt*。本体が出す絵 = 表紙(3)、無ければ最初の絵 を入れ替える。消すのは曲の中の絵を全部。
//   選んだ絵はふつう 480 点までに縮めて JPEG にする。Ogg の頭のページの数が変わるときは ogd・ogs で本体に後ろのページの番号を直してもらう)
// step126: タグを WAV・AIFF にも(タグは曲の後ろへ。前のタグは JUNK に名前を変える。/api/tag に いくつもの所)
// step125: タグを FLAC(コメントのかたまり + 余白)・M4A(moov の ilst、場所がずれれば stco・co64 を直す)・Ogg Vorbis/Opus(頭のページを同じ数で作り直す)にも。
//   本体には「ファイルの [off, off+old) を入れ替えて」と頼む(crc・size で読んだときと同じか確かめる)
// step124: タブに分けた(ファイル・プレイリスト・タグ・歌詞・電池・設定・本体。「終わる」はどのタブでも下に出す)。
//   タグ(tg*): /api/part で頭の ID3v2 と後ろの ID3v1 を読み、6つの文字の枠だけ作り直して(ほかの枠は中身のまま)/api/tag で入れ替える。
//     v2.3 なら UTF-16、v2.4(タグが無いときも)なら UTF-8 で書く。元と同じ大きさに入れば余白で埋めて、その場で書き換えになる
//   歌詞(ly*): 曲と同じ名前の .lrc を /api/dl で読み、/api/up で保存(UTF-8)。曲をこの端末に読み込んで、鳴らしながら行の頭に時間を入れられる
//   電池(bat*): /.batlog/bat_NNNN.csv(音楽のプログラムの blogWrite の列)を読んで、電圧・残量・再生中をグラフに
// step69: 設定の「ファイルに書き出す・読み込む」(sexp・simp。中身は /api/settings と同じ値)と、フォルダを中身ごと消す(rmDir → /api/count・/api/rm?all=1)
#pragma once
#include <pgmspace.h>

static const char WIFI_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>音楽プレーヤー</title>
<style>
:root{--bg:#fff;--fg:#222;--sub:#777;--line:#ddd;--acc:#1a73e8;--warn:#c62828;--box:#f5f5f5}
@media (prefers-color-scheme:dark){:root{--bg:#121212;--fg:#eee;--sub:#999;--line:#333;--acc:#8ab4f8;--warn:#ef9a9a;--box:#1e1e1e}}
*{box-sizing:border-box}
body{margin:0;padding:12px 16px 40px;font:16px/1.5 system-ui,sans-serif;background:var(--bg);color:var(--fg);max-width:720px;margin:auto}
h1{font-size:20px;margin:4px 0}
h2{font-size:17px;margin:20px 0 6px}
.sub{color:var(--sub);font-size:13px}
.path{font-weight:bold;word-break:break-all;margin:6px 0}
button,.btn{font:inherit;padding:8px 12px;border:1px solid var(--line);border-radius:8px;background:var(--box);color:var(--fg);cursor:pointer}
button.main{background:var(--acc);color:#fff;border-color:var(--acc)}
button.warn{color:var(--warn)}
button:disabled{opacity:.5}
.bar{display:flex;flex-wrap:wrap;gap:8px;margin:8px 0}
ul{list-style:none;padding:0;margin:0;border-top:1px solid var(--line)}
li{display:flex;align-items:center;gap:8px;padding:8px 0;border-bottom:1px solid var(--line)}
li .n{flex:1;word-break:break-all}
li .n a{color:var(--acc);text-decoration:none}
li .s{color:var(--sub);font-size:13px;white-space:nowrap}
li button{padding:4px 8px;font-size:14px}
progress{width:100%;height:14px}
#msg{min-height:1.5em;margin:6px 0}
.err{color:var(--warn)}
.box{background:var(--box);border-radius:8px;padding:10px 12px}
.row{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:6px 0;border-bottom:1px solid var(--line)}
.row>span{flex:1;min-width:0}
.row select{font:inherit;padding:4px;max-width:62%;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:6px}
.row input[type=range]{flex:1;max-width:55%}
.row .v{width:4.5em;text-align:right;font-variant-numeric:tabular-nums}
h3{font-size:15px;margin:14px 0 2px}
details{margin:10px 0}
summary{cursor:pointer;font-weight:bold;padding:4px 0}
.dirty{color:var(--warn)}
[hidden]{display:none!important}
.plb{display:flex;gap:4px;flex-shrink:0}
.plno{color:var(--sub);font-size:13px;min-width:2.2em;text-align:right}
.bad{color:var(--warn);font-size:13px}
#pled{margin-top:12px;border-top:2px solid var(--line);padding-top:6px}
body.drag #list{outline:3px dashed var(--acc);outline-offset:4px;min-height:60px}
.tabs{display:flex;gap:4px;overflow-x:auto;position:sticky;top:0;z-index:5;background:var(--bg);padding:8px 0 6px;margin:8px 0 0;border-bottom:2px solid var(--line)}
.tabs button{flex:0 0 auto;padding:6px 10px;font-size:15px}
.tabs button.on{background:var(--acc);color:#fff;border-color:var(--acc)}
.row input[type=text]{flex:1;max-width:62%;font:inherit;padding:4px 6px;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:6px}
textarea{width:100%;font:14px/1.6 ui-monospace,monospace;padding:6px;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:6px}
canvas{display:block;width:100%}
.legend{display:flex;flex-wrap:wrap;gap:12px;font-size:13px;margin:4px 0}
.legend i{display:inline-block;width:14px;height:4px;vertical-align:middle;margin-right:4px}
</style></head><body>
<h1>音楽プレーヤー</h1>
<div class="sub" id="info">読んでいます…</div>
<div class="tabs" id="tabs" role="tablist"></div>

<div class="tab" id="t_files">
<h2>SD カード</h2>
<div class="path" id="path">/</div>
<div class="bar">
  <button id="up">上へ</button>
  <button id="mk">新しいフォルダ</button>
  <label class="btn main">曲を送る<input type="file" id="files" multiple hidden></label>
  <label class="btn main" id="dirbtn">フォルダを送る<input type="file" id="dirs" webkitdirectory multiple hidden></label>
  <button id="space">空きを調べる</button>
</div>
<div class="sub" id="dropnote" hidden>PC では、フォルダや曲をこの画面へ引っぱって入れても、今のフォルダへ送れます。</div>
<div class="bar" id="selbar" hidden><button id="mvgo" class="main">選んだものを動かす</button><button id="selnone">選ぶのをやめる</button></div>
<div class="box" id="mvbox" hidden><div id="mvtxt"></div>
  <div class="bar"><button id="mvhere" class="main">ここへ動かす</button><button id="mvcancel">やめる</button></div></div>
<div id="msg"></div>
<progress id="prog" max="100" value="0" hidden></progress>
<div class="bar" id="upbar" hidden><button id="upstop" class="warn">送るのを止める</button></div>
<ul id="list"></ul>
</div>

<div class="tab" id="t_pl" hidden>
<h2>プレイリスト</h2>
<div class="box">
  <div class="sub">SD の一番上と /Playlists にあるものを編集します。「保存」するまで SD は変わりません。曲のファイルは消しません。</div>
  <div class="bar"><button id="plnew" class="main">新しいプレイリスト</button><button id="plreload">読み直す</button></div>
  <ul id="pls"></ul>
  <div id="pled" hidden>
    <h3 id="pltitle"></h3>
    <div id="plmsg"></div>
    <progress id="plprog" max="100" value="0" hidden></progress>
    <div class="bar"><button id="plsave" class="main">保存</button><button id="plundo">保存した状態に戻す</button><button id="plclose">閉じる</button><button id="plrmbad" class="warn" hidden></button></div>
    <ul id="plitems"></ul>
    <div class="bar" id="plpager" hidden><button id="plprev">前へ</button><span class="sub" id="plpg"></span><button id="plnext">次へ</button></div>
    <details id="pladd"><summary>曲を足す</summary>
      <div class="path" id="plbpath">/</div>
      <div class="bar"><button id="plbup">上へ</button><button id="plball">このフォルダの曲を全部足す</button></div>
      <ul id="plblist"></ul>
    </details>
    <details id="plcat"><summary>目録から探して足す</summary>
      <div class="sub" id="catinfo"></div>
      <div class="bar"><input id="catq" type="search" placeholder="曲名・アーティスト・アルバム" aria-label="目録から探す言葉" style="font:inherit;padding:6px;flex:1;min-width:0"><button id="catreload">目録を読み直す</button></div>
      <div class="sub">空白で区切ると、全部の言葉を含む曲を出します。ひらがなとカタカナ、全角と半角は区別しません。</div>
      <div class="bar"><button id="catall" hidden></button></div>
      <ul id="catlist"></ul>
    </details>
  </div>
</div>
</div>

<div class="tab" id="t_tag" hidden>
<h2>曲のタグ</h2>
<div class="box">
  <div class="sub">MP3・FLAC・M4A・Ogg Vorbis・Opus・WAV・AIFF の 曲名・アーティストなどを書き換えます。絵などほかの情報はそのまま残します。「保存」するまで SD は変わりません。</div>
  <details id="tgpick" open><summary>曲を選ぶ</summary>
    <div class="path" id="tgbpath">/</div>
    <div class="bar"><button id="tgbup">上へ</button></div>
    <ul id="tgblist"></ul>
  </details>
  <div id="tged" hidden>
    <h3 id="tgtitle"></h3>
    <div class="sub" id="tginfo"></div>
    <div id="tgform"></div>
    <div id="tgart" hidden><div style="display:flex;gap:10px;align-items:flex-start;margin:8px 0"><img id="tgimg" alt="" style="width:120px;height:120px;object-fit:contain;background:#000;border:1px solid #555"><div class="sub" id="tgartinfo"></div></div>
      <div class="bar"><button id="tgartpick">絵を選ぶ…</button><button id="tgartdel">絵を消す</button><label class="sub"><input type="checkbox" id="tgartraw"> 縮めずにそのまま入れる</label></div>
      <input type="file" id="tgartfile" accept="image/jpeg,image/png" hidden></div>
    <div class="bar"><button id="tgsave" class="main">保存</button><button id="tgundo">保存した状態に戻す</button></div>
    <div id="tgmsg"></div>
    <progress id="tgprog" max="100" value="0" hidden></progress>
  </div>
</div>
</div>

<div class="tab" id="t_ly" hidden>
<h2>歌詞</h2>
<div class="box">
  <div class="sub">曲と同じ名前の .lrc(時間つきの歌詞)を作る・直します。行の頭の [分:秒.百分の一] の時間に、その行を出します。「保存」するまで SD は変わりません。</div>
  <details id="lypick" open><summary>曲を選ぶ</summary>
    <div class="path" id="lybpath">/</div>
    <div class="bar"><button id="lybup">上へ</button></div>
    <ul id="lyblist"></ul>
  </details>
  <div id="lyed" hidden>
    <h3 id="lytitle"></h3>
    <div class="sub" id="lyinfo"></div>
    <textarea id="lytext" rows="14" spellcheck="false" aria-label="歌詞" placeholder="[00:12.50]1行目の歌詞&#10;[00:16.80]2行目の歌詞"></textarea>
    <div class="bar"><button id="lysave" class="main">保存</button><button id="lyundo">保存した状態に戻す</button><button id="lyrm" class="warn" hidden>.lrc を消す</button></div>
    <div id="lymsg"></div>
    <progress id="lyprog" max="100" value="0" hidden></progress>
    <details id="lytime"><summary>曲を聞きながら時間を入れる</summary>
      <div class="sub">先に歌詞を 1行ずつ書いておきます。曲をこの端末に読み込んで鳴らし、歌い出しで「時間を入れる」を押すと、次の行の頭に時間が入ります(前の時間は書き換えます)。読み込んでいる間、本体のほかの操作は待たされます。</div>
      <div class="bar"><button id="lyload">曲を読み込む</button></div>
      <audio id="lyaudio" controls preload="auto" style="width:100%" hidden></audio>
      <div id="lystampbar" hidden>
        <div class="path" id="lycur"></div>
        <div class="bar"><button id="lystamp" class="main">時間を入れる</button><button id="lyback">1行戻る</button><button id="lytop">頭から</button></div>
        <div class="bar"><label class="sub">押すのが遅れる分 <input id="lyofs" type="number" value="0.2" step="0.1" min="0" max="2" style="width:5em;font:inherit"> 秒 引く</label></div>
      </div>
    </details>
  </div>
</div>
</div>

<div class="tab" id="t_bat" hidden>
<h2>電池の記録</h2>
<div class="box">
  <div class="sub">本体の 設定 &gt; 電池の記録 をオンにすると、電池で動いている間 1分ごとに SD の /.batlog に記録します(電源を入れるたびに新しいファイル)。</div>
  <div class="bar"><select id="bfile" aria-label="記録のファイル" style="font:inherit;padding:6px;flex:1;min-width:0"></select><button id="breload">読み直す</button></div>
  <div class="legend"><label><input type="checkbox" id="bshowv" checked><i id="bcolv"></i>電圧</label><label><input type="checkbox" id="bshowp" checked><i id="bcolp"></i>残量</label><span><i id="bcolr"></i>再生中</span></div>
  <canvas id="bcv" aria-label="電池の記録のグラフ"></canvas>
  <div id="binfo" class="sub"></div>
  <h3>メモ</h3>
  <ul id="bnotes"></ul>
</div>
</div>

<div class="tab" id="t_btl" hidden>
<h2>BT の記録</h2>
<div class="box">
  <div class="sub">本体の 設定 &gt; Bluetooth &gt; BT の記録 をオンにすると、Bluetooth の出来事(見つけた・番号・つながった・切れた)を SD の /.btlog に書きます。車などにつながらないときに、ここで読めます。</div>
  <div class="bar"><select id="lfile" aria-label="記録のファイル" style="font:inherit;padding:6px;flex:1;min-width:0"></select><button id="lreload">読み直す</button></div>
  <div class="bar"><label class="sub"><input type="checkbox" id="lmask" checked> 名前とアドレスを隠す</label></div>
  <textarea id="ltext" rows="16" readonly spellcheck="false" aria-label="BT の記録" style="font-family:monospace;font-size:12px;white-space:pre;overflow:auto"></textarea>
  <div class="bar"><button id="lcopy" class="main">全部コピーする</button><button id="lrm" class="warn">このファイルを消す</button></div>
  <div id="lmsg"></div>
</div>
</div>

<div class="tab" id="t_set" hidden>
<h2>設定</h2>
<div class="box">
  <div class="sub">本体の 設定 と同じもの。「保存」すると、Wi-Fi モードを終わったときから効きます(明るさは今の画面にもすぐ効きます)。音量と BT/有線 は変えません。</div>
  <div id="snote"></div>
  <h3>画面・電源</h3><div id="sets">読んでいます…</div>
  <h3>音</h3><div id="snd"></div>
  <h3>カセット</h3><div id="cset"></div>
  <h3>レコード</h3><div id="rset"></div>
  <details><summary>イコライザーのカスタムの値</summary><div class="sub">動かすと、イコライザーが「カスタム」になります。</div><div id="eqb"></div></details>
  <details><summary>ファンクションキー</summary><div id="fks"></div></details>
  <details><summary>プルダウンの中身</summary><div class="sub">「なし」の枠は詰めて出ます。</div><div id="pds"></div></details>
  <div class="bar"><button id="ssave" class="main">保存</button><button id="ssaveq">保存して Wi-Fi モードを終わる</button></div>
  <div class="bar"><button id="sdef">全部 最初の値にする</button><button id="sload">読み直す</button></div>
  <h3>設定のファイル</h3>
  <div class="sub">本体に保存してある設定を、スマホや PC にファイルで残せます。読み込むと画面に入るので、よければ「保存」を押してください。家の Wi-Fi のパスワードは入りません。</div>
  <div class="bar"><button id="sexp">ファイルに書き出す</button><label class="btn">ファイルから読み込む<input type="file" id="simp" accept=".json,application/json" hidden></label></div>
  <div id="smsg"></div>
</div>
</div>

<div class="tab" id="t_dev" hidden>
<h2>インターネットから更新</h2>
<div class="box">
  <div class="sub">GitHub で公開している版を確かめて、音楽のプログラムと Wi-Fi ツール(SD の wifitool.bin)を両方とも入れ替えます。ボタンを押すまで、何も始めません。曲・設定・プレイリストはそのままです。</div>
  <div id="netmsg"></div>
  <progress id="netprog" max="100" value="0" hidden></progress>
  <div class="bar"><button id="netchk">最新版を確認</button><button id="netgo" class="main" hidden></button></div>
</div>

<h2>ファイルから更新</h2>
<div class="box">
  <div class="sub">音楽のプログラムをビルドしてできる「〜.ino.bin」を選ぶ(.merged.bin・.bootloader.bin・.partitions.bin ではない方。例: esp32-music-player-v1.5.ino.bin。wifi_tool.ino.bin・wifitool.bin ではない)。送り終わると本体が再起動して、新しい音楽のプログラムで起きる。</div>
  <div class="bar"><label class="btn">.bin を選んで更新<input type="file" id="fw" accept=".bin" hidden></label></div>
  <div id="fwmsg"></div>
  <progress id="fwprog" max="100" value="0" hidden></progress>
</div>

<h2>ライセンス</h2>
<div class="box">
  <div class="sub">この本体のソフトは GPL v3 で配っています。ソース(GPL v3・RPSL)と、使った部品の著作権の表示(NOTICES.md)は <span id="licurl">https://github.com/YukichiDestroyer/esp32-music-player</span> にあります。</div>
  <div class="sub">Helix DNA Client technology included. Copyright (c) RealNetworks, Inc., 1995-2002. All rights reserved.</div>
</div>

<h2>家の Wi-Fi</h2>
<div class="box">
  <div id="homestat" class="sub">読んでいます…</div>
  <div id="homenote"></div>
  <div id="homeset">
    <div class="bar"><button id="scan">まわりの Wi-Fi を探す</button></div>
    <div class="bar"><select id="ssids" style="font:inherit;padding:6px;max-width:100%"><option value="">(先に探す)</option></select></div>
    <div class="bar"><input id="hpw" type="password" placeholder="家の Wi-Fi のパスワード" autocomplete="off" style="font:inherit;padding:6px;flex:1;min-width:0">
      <label class="sub"><input type="checkbox" id="hshow">見せる</label></div>
    <div class="bar"><button id="hsave" class="main">つないで確かめて覚える</button></div>
    <div class="sub">確かめている間(15秒まで)、スマホが本体の Wi-Fi から一度切れることがあります。切れたら、つなぎ直してください。</div>
  </div>
  <div class="bar"><button id="hre" hidden>家の Wi-Fi で入り直す</button><button id="hforget" class="warn" hidden>忘れる</button></div>
</div>
</div>

<h2>終わる</h2>
<div class="bar"><button id="exit" class="warn">Wi-Fi モードを終わる(本体が再起動)</button></div>
<div class="sub">10分 何もしないと、本体が自分で終わります。曲を足す・動かす・消す・タグを変えたときは、本体が次に起きたときに目録を自動で直します。</div>

<script>
var cur='/', entries=[];
function $(id){return document.getElementById(id)}
function size(b){if(b<1024)return b+' B';if(b<1048576)return (b/1024).toFixed(1)+' KB';if(b<1073741824)return (b/1048576).toFixed(1)+' MB';return (b/1073741824).toFixed(2)+' GB'}
function msg(t,err){var m=$('msg');m.textContent=t;m.className=err?'err':''}
function q(p){return encodeURIComponent(p)}
function post(url){return fetch(url,{method:'POST'}).then(function(r){return r.text().then(function(t){if(!r.ok)throw new Error(t||r.status);return t})})}
var INFO={},CLK='';
function infoShow(){var j=INFO;if(!j.ver)return;
  $('info').textContent='音楽のプログラム '+j.music+' / '+j.ver+' / SD '+size(j.total)+(j.bat>=0?' / 電池 '+j.bat+'%':' / USB 給電')+(CLK?' / '+CLK:'')}
// step135: ブラウザの時刻で本体の時計を合わせる。秒の頭まで待ってから送る(本体は 1秒以上ずれていれば書く)
function clockSync(){setTimeout(function(){var d=new Date(),p=function(n){return (n<10?'0':'')+n};
  var t=d.getFullYear()+p(d.getMonth()+1)+p(d.getDate())+p(d.getHours())+p(d.getMinutes())+p(d.getSeconds());
  fetch('/api/time?t='+t,{method:'POST'}).then(function(r){return r.json()}).then(function(j){
    CLK=!j.ok?'時計: '+(j.msg||'合わせられません'):!j.set?'時計 OK':j.was?'時計を合わせました('+(j.diff>0?'+':'')+j.diff+'秒)':'時計を合わせました';infoShow()}).catch(function(){})},
  1000-new Date().getMilliseconds())}
function info(){fetch('/api/info').then(function(r){return r.json()}).then(function(j){INFO=j;infoShow();
  if(j.broken){var m=$('fwmsg');m.className='err';m.textContent='音楽のプログラムが壊れています。.ino.bin を送って直してください'}}).catch(function(){})}
var sel={},MV=null;   // step67: 選んだもの(名前 → {d})、動かしている途中のもの {dir, items:[{n,d}]}
// 本体が使う物(Wi-Fi ツールの MV_LOCKED と同じ)。名前の変更・動かすはできない
function locked(p){var l=p.toLowerCase();return ['/wifitool.bin','/wifitool.old','/update.bin','/.catalog','/.player','/system volume information'].some(function(t){return l==t||l.indexOf(t+'/')==0})}
function nameOk(n){if(!n||n[0]=='.'||/[\/\\:*?"<>|]/.test(n)||n.indexOf('..')>=0){alert('使えない字があります(/ \\ : * ? " < > | と、頭の点)');return false}if(plBytes(n)>200){alert('名前が長すぎます');return false}return true}
function load(p,keep){   // keep: 出ている知らせを消さない
  if(!keep)msg('読んでいます…');
  fetch('/api/list?path='+q(p)).then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.json()}).then(function(j){
    if(p!=cur)sel={};
    cur=p;entries=j;$('path').textContent=p;
    j.sort(function(a,b){if(a.d!=b.d)return b.d-a.d;return a.n.localeCompare(b.n,'ja')});
    var ul=$('list');ul.innerHTML='';
    j.forEach(function(e){
      var li=document.createElement('li'),n=document.createElement('span');n.className='n';
      var lk=locked(cur+e.n);
      if(!MV&&!lk){var c=document.createElement('input');c.type='checkbox';c.checked=!!sel[e.n];c.setAttribute('aria-label',e.n+' を選ぶ');
        c.onchange=function(){if(c.checked)sel[e.n]={d:e.d};else delete sel[e.n];selBar()};li.appendChild(c)}
      if(e.d){var a=document.createElement('a');a.href='#';a.textContent='📁 '+e.n;a.onclick=function(ev){ev.preventDefault();load(cur+e.n+'/')};n.appendChild(a)}
      else if(MV){n.textContent=e.n}
      else{var a2=document.createElement('a');a2.href='/api/dl?path='+q(cur+e.n);a2.download=e.n;a2.textContent=e.n;n.appendChild(a2)}
      li.appendChild(n);
      if(!e.d){var s=document.createElement('span');s.className='s';s.textContent=size(e.s);li.appendChild(s)}
      if(!MV){
        if(!lk){var r=document.createElement('button');r.textContent='名前';r.onclick=function(){mvRename(e)};li.appendChild(r)}
        if(!(lk&&e.d)){var b=document.createElement('button');b.textContent='消す';b.className='warn';
        b.onclick=function(){if(e.d){rmDir(e.n);return}
          if(!confirm('「'+e.n+'」を消しますか？'))return;
          post('/api/rm?path='+q(cur+e.n)).then(function(){load(cur)}).catch(function(x){msg('消せませんでした: '+x.message,1)})};
        li.appendChild(b)}}
      ul.appendChild(li)});
    if(!keep)msg(j.length?j.length+' 個':'空のフォルダです');
    selBar();mvShow();
  }).catch(function(x){msg('読めませんでした: '+x.message,1)})}
// ---- step69: フォルダを消す(中にファイルがあっても)----
var RMB=false;
function rmDir(n){if(RMB||UP)return;var p=cur+n,dir=cur;
  if(PL&&PL.path.toLowerCase().indexOf((p+'/').toLowerCase())==0&&!plGuard())return;
  msg('中を調べています…');
  fetch('/api/count?path='+q(p)).then(function(r){return r.text().then(function(t){if(!r.ok)throw new Error(t||r.status);return JSON.parse(t)})}).then(function(c){
    if(!c.f&&!c.d){if(!confirm('空のフォルダ「'+n+'」を消しますか？')){msg('');return}}
    else if(!confirm('フォルダ「'+n+'」と、中の ファイル '+c.f+' 個'+(c.d?'・フォルダ '+c.d+' 個':'')+'('+size(c.b)+')を全部消しますか？\n元に戻せません。'+(c.f>=10?'\n\nもう一度聞きます。':''))){msg('');return}
    else if(c.f>=10&&!confirm('本当に「'+n+'」の中の '+c.f+' 個を全部消しますか？')){msg('');return}
    RMB=true;msg('消しています…(数が多いと時間がかかります。このページを閉じないでください)');
    return post('/api/rm?path='+q(p)+'&all=1').then(function(t){var j={};try{j=JSON.parse(t)}catch(x){}
      var s='消しました: '+n;if(j.f)s+='(ファイル '+j.f+' 個'+(j.d>1?'・フォルダ '+(j.d-1)+' 個':'')+')';
      if(j.f)s+='。目録は本体が次に起きたときに直します。プレイリストに残った消した曲は、プレイリストの編集で外せます';
      if(PL&&PL.path.toLowerCase().indexOf((p+'/').toLowerCase())==0){PL=null;$('pled').hidden=true}
      RMB=false;msg(s);if(dir==cur)load(cur,true);plList()})
  }).catch(function(x){RMB=false;msg('消せませんでした: '+x.message,1);if(dir==cur)load(cur,true)})}
// ---- step67: 名前を変える・動かす ----
function selBar(){var n=Object.keys(sel).length;$('selbar').hidden=!n||!!MV;$('mvgo').textContent='選んだ '+n+' 個を動かす'}
function mvShow(){$('mvbox').hidden=!MV;if(!MV)return;var it=MV.items,low=cur.toLowerCase();
  $('mvtxt').textContent='「'+it[0].n+'」'+(it.length>1?' ほか '+(it.length-1)+' 個':'')+' を動かします(元: '+MV.dir+')。行き先のフォルダを開いて「ここへ動かす」を押してください。';
  $('mvhere').disabled=low==MV.dir.toLowerCase()||it.some(function(e){return e.d&&low.indexOf((MV.dir+e.n+'/').toLowerCase())==0})}
$('selnone').onclick=function(){sel={};load(cur)};
$('mvgo').onclick=function(){var ks=Object.keys(sel);if(!ks.length)return;
  if(ks.some(function(k){return !sel[k].d&&plIsList(k)})){alert('プレイリストはほかのフォルダへ動かせません(中の曲の場所がずれるため)。「名前」で名前を変えることはできます');return}
  if(!plGuard())return;MV={dir:cur,items:ks.map(function(k){return {n:k,d:sel[k].d}})};sel={};load(cur)};
$('mvcancel').onclick=function(){MV=null;load(cur)};
$('mvhere').onclick=function(){if(!MV)return;var m=MV,to=cur,i=0,done=[],errs=[],side=0,btn=this;btn.disabled=true;
  function next(){if(i>=m.items.length){MV=null;mvAfter(done,side,errs,'動かしました');return}
    var e=m.items[i++];msg(i+' / '+m.items.length+' 動かしています: '+e.n);
    post('/api/mv?from='+q(m.dir+e.n)+'&to='+q(to+e.n)).then(function(t){try{side+=JSON.parse(t).side||0}catch(x){}done.push({f:m.dir+e.n,t:to+e.n,d:e.d})})
      .catch(function(x){errs.push('「'+e.n+'」'+x.message)}).then(next)}
  next()};
function mvRename(e){var n=prompt('新しい名前',e.n);if(n===null)return;n=n.trim();if(n==e.n||!nameOk(n))return;
  if(!plGuard())return;var f=cur+e.n,t=cur+n;msg('名前を変えています…');
  post('/api/mv?from='+q(f)+'&to='+q(t)).then(function(r){var s=0;try{s=JSON.parse(r).side||0}catch(x){}mvAfter([{f:f,t:t,d:e.d}],s,[],'名前を変えました')})
    .catch(function(x){msg('名前を変えられませんでした: '+x.message,1)})}
// 終わったあと: プレイリストを直して、知らせて、一覧を読み直す
function mvAfter(done,side,errs,verb){
  var song=done.some(function(e){return e.d||plIsAudio(e.f)}),list=done.some(function(e){return !e.d&&plIsList(e.f)});
  var p=song?(msg('プレイリストを確かめています…'),plFix(done)):Promise.resolve({fixed:0,skip:0,lines:0});
  p.then(function(r){
    var t=done.length?verb+' '+done.length+' 個'+(side?'(同じ名前の歌詞・画像・譜面 '+side+' 個も一緒に)':''):'';
    if(r.fixed)t+='。プレイリスト '+r.fixed+' 個の中の場所を直しました';
    if(r.skip)t+='。直せなかったプレイリスト '+r.skip+' 個(UTF-8 でない・保存できない)';
    if(r.lines)t+='。パスが長すぎて直せなかった曲 '+r.lines+' 個';
    if(song)t+='。目録は本体が次に起きたときに直します';
    if(errs.length)t+=(t?'。':'')+'できなかったもの: '+errs.join('、');
    msg(t,errs.length>0);
    if(PL){var np=mvMap(PL.path.slice(1),done);plOpen(np?'/'+np:PL.path)}
    if(song||list)plList();load(cur,true)})}
function mvMap(p,done){var l=p.toLowerCase();for(var i=0;i<done.length;i++){var f=done[i].f.slice(1),t=done[i].t.slice(1),fl=f.toLowerCase();
  if(l==fl||l.indexOf(fl+'/')==0)return t+p.slice(f.length)}return ''}
// 一番上と /Playlists のプレイリストを全部読み、動かした曲の行を新しい場所に書き直して保存する
function plFix(done){var r={fixed:0,skip:0,lines:0};
  function get(d){return fetch('/api/list?path='+q(d)).then(function(x){return x.ok?x.json():[]}).then(function(j){return j.filter(function(e){return !e.d&&e.n[0]!='.'&&plIsList(e.n)}).map(function(e){return d+e.n})}).catch(function(){return []})}
  return get('/').then(function(a){return get('/Playlists/').then(function(b){return a.concat(b)})}).then(function(list){var i=0;
    function next(){if(i>=list.length)return r;var path=list[i++];
      return fetch('/api/dl?path='+q(path),{cache:'no-store'}).then(function(x){return x.ok?x.arrayBuffer():null}).catch(function(){return null}).then(function(b){
        if(!b)return next();
        var text,utf=true;try{text=new TextDecoder('utf-8',{fatal:true}).decode(b)}catch(x){utf=false;text=new TextDecoder('utf-8').decode(b)}
        var P=plParse(text,path),ch=0;
        P.items.forEach(function(e){var np=mvMap(e.p,done);if(!np)return;
          var raw=/^[ \t]*([a-zA-Z]:)?[\\\/]/.test(e.raw)?'/'+np:plRel(P.dir,np);
          if(plBytes(raw)>PL_LINE_MAX){r.lines++;return}e.raw=raw;e.p=np;ch++});
        if(!ch)return next();
        if(!utf){r.skip++;return next()}
        var o=P.head.concat(P.keep);P.items.forEach(function(e){if(e.inf!==null)o.push(e.inf);o.push(e.raw)});
        var f=new File([o.join(P.nl)+P.nl],'playlist.m3u8',{type:'text/plain'});
        return new Promise(function(ok){send('/api/pl/save?path='+q(path)+'&new=0',f,$('prog'),function(){r.fixed++;ok()},function(){r.skip++;ok()})}).then(next)})}
    return next()})}
$('up').onclick=function(){if(cur=='/')return;var p=cur.slice(0,-1);load(p.slice(0,p.lastIndexOf('/')+1))};
$('mk').onclick=function(){var n=prompt('新しいフォルダの名前');if(!n)return;if(/[\/\\:*?"<>|]/.test(n)){msg('使えない字があります',1);return}
  post('/api/mkdir?path='+q(cur+n)).then(function(){load(cur)}).catch(function(x){msg('作れませんでした: '+x.message,1)})};
$('space').onclick=function(){msg('調べています…(大きいカードは時間がかかります)');fetch('/api/space').then(function(r){return r.json()}).then(function(j){msg('空き '+size(j.total-j.used)+' / '+size(j.total))}).catch(function(){msg('調べられませんでした',1)})};
function send(url,file,prog,done,fail){
  var x=new XMLHttpRequest(),fd=new FormData();fd.append('f',file,file.name);
  prog.hidden=false;prog.value=0;
  x.upload.onprogress=function(e){if(e.lengthComputable)prog.value=e.loaded*100/e.total};
  x.onload=function(){prog.hidden=true;if(x.status==200)done(x.responseText);else fail(x.responseText||x.status)};
  x.onerror=function(){prog.hidden=true;fail('通信が切れました')};
  x.onabort=function(){prog.hidden=true;fail('止めました')};
  x.open('POST',url);x.send(fd);return x}
// ---- step68: 送る(ファイルでもフォルダでも)----
// items: [{f:File か null(空のフォルダ), rel:'アルバム/CD1/'(今のフォルダから見た場所。ファイルだけなら '')}]
var UP=null;   // 送っている途中 {stop, x}
var SKIPN=/^(\.|thumbs\.db$|desktop\.ini$)/i;   // 隠しファイル・Windows や Mac が作る物は送らない
function tm(s){s=Math.round(s);return s<60?s+'秒':Math.floor(s/60)+'分'+(s%60?(s%60)+'秒':'')}
function upStart(items,dir){
  if(UP){msg('送っている途中です',1);return}
  if(MV){msg('動かしている途中です。先に「ここへ動かす」か「やめる」を押してください',1);return}
  var bad=[],hid=0,files=[],dirs={};
  items.forEach(function(it){
    var full=it.rel+(it.f?it.f.name:''),parts=full.split('/').filter(function(s){return s!==''});
    if(!parts.length)return;
    if(parts.some(function(s){return SKIPN.test(s)})){hid++;return}
    if(parts.some(function(s){return /[\\:*?"<>|]/.test(s)||s.indexOf('..')>=0})||plBytes(dir+full)+5>240){bad.push(full);return}
    var r='';parts.slice(0,it.f?-1:parts.length).forEach(function(s){r+=s+'/';dirs[r]=1});
    if(it.f)files.push(it)});
  var dl=Object.keys(dirs).sort(function(a,b){return a.split('/').length-b.split('/').length||a.localeCompare(b)});
  if(!files.length&&!dl.length){msg(bad.length?'送れる物がありません(名前に使えない字がある・長すぎる): '+bad.slice(0,5).join('、'):'送る物がありません',1);return}
  UP={stop:false,x:null};$('upbar').hidden=false;
  msg('SD にある物を確かめています…');
  // 送り先のフォルダの中を読んで、同じ名前のファイルを数える(無いフォルダは空として扱う)
  var have={},chk=[''].concat(dl),k=0;
  function look(){if(k>=chk.length)return Promise.resolve();var d=chk[k++];
    return fetch('/api/list?path='+q(dir+d)).then(function(x){return x.ok?x.json():null}).catch(function(){return null}).then(function(j){
      if(j){have[d]={};j.forEach(function(e){have[d][e.n.toLowerCase()]=e.d?2:1})}return look()})}
  look().then(function(){
    var dup=files.filter(function(it){var h=have[it.rel];return h&&h[it.f.name.toLowerCase()]==1});
    if(dup.length){
      if(!confirm(dup.length+' 個は同じ名前のファイルがあります。上書きしますか？\n(「キャンセル」なら、上書きしない送り方を選べます)')){
        if(!confirm('同じ名前の '+dup.length+' 個は飛ばして、残りを送りますか？')){upEnd();msg('送るのをやめました');return}
        files=files.filter(function(it){return dup.indexOf(it)<0})}}
    var need=dl.filter(function(d){return !have[d]}),total=0,i=0,mk=0;
    files.forEach(function(it){total+=it.f.size});
    function mkdirs(){if(UP.stop||mk>=need.length)return Promise.resolve();var d=need[mk++];msg('フォルダを作っています: '+d);
      return post('/api/mkdir?path='+q(dir+d.slice(0,-1))).catch(function(x){if(!/同じ名前/.test(x.message))throw new Error('フォルダ「'+d+'」を作れません: '+x.message)}).then(mkdirs)}
    var t0=0,bytes=0,sent=0,errs=[],row=0,song=false;
    function next(){
      if(UP.stop||i>=files.length||row>=3)return fin();
      var it=files[i++],f=it.f,done=bytes;
      var s=t0?(Date.now()-t0)/1000:0,sp=s>3?bytes/s:0;
      msg(i+' / '+files.length+' 送っています: '+it.rel+f.name+'('+size(f.size)+')。全体 '+size(bytes)+' / '+size(total)+(sp?'、残り 約'+tm((total-bytes)/sp):''));
      if(!t0)t0=Date.now();
      UP.x=send('/api/up?dir='+q(dir+it.rel),f,$('prog'),function(){bytes=done+f.size;sent++;row=0;if(plIsAudio(f.name))song=true;next()},
        function(e){if(UP.stop){i--;return fin()}bytes=done+f.size;row++;errs.push('「'+it.rel+f.name+'」'+e);next()})}
    function fin(){
      var s=t0?(Date.now()-t0)/1000:0,t=sent+' 個 送りました';
      if(sent&&s>0)t+='('+size(bytes)+'、'+tm(s)+'、'+size(bytes/s)+'/秒)';
      if(need.length)t+='。フォルダ '+need.length+' 個を作りました';
      if(UP.stop)t+='。途中で止めました(残り '+(files.length-i)+' 個)';
      else if(row>=3&&i<files.length)t+='。続けて 3 個 送れなかったので止めました(残り '+(files.length-i)+' 個)';
      if(hid)t+='。隠しファイルなど '+hid+' 個は送っていません';
      if(bad.length)t+='。名前に使えない字がある・長すぎるので送らなかった物 '+bad.length+' 個: '+bad.slice(0,5).join('、')+(bad.length>5?' ほか':'');
      if(errs.length)t+='。送れなかった物: '+errs.slice(0,5).join('、')+(errs.length>5?' ほか '+(errs.length-5)+' 個':'');
      if(song)t+='。目録は本体が次に起きたときに直します';
      upEnd();msg(t,errs.length>0||bad.length>0);if(dir==cur)load(cur,true)}
    return mkdirs().then(next)
  }).catch(function(x){upEnd();msg(x.message,1);load(cur,true)})}
function upEnd(){UP=null;$('upbar').hidden=true;$('prog').hidden=true}
$('upstop').onclick=function(){if(!UP)return;UP.stop=true;if(UP.x)UP.x.abort()};
$('files').onchange=function(){var fs=[].slice.call(this.files);this.value='';
  upStart(fs.map(function(f){return {f:f,rel:''}}),cur)};
$('dirs').onchange=function(){var fs=[].slice.call(this.files);this.value='';
  upStart(fs.map(function(f){var p=f.webkitRelativePath||f.name;return {f:f,rel:p.slice(0,p.length-f.name.length)}}),cur)};
if(!('webkitdirectory' in document.createElement('input')))$('dirbtn').hidden=true;
// PC: フォルダや曲を画面へ引っぱって入れる
function walk(en,rel,out){
  if(en.isFile)return new Promise(function(ok){en.file(function(f){out.push({f:f,rel:rel});ok()},function(){ok()})});
  if(!en.isDirectory)return Promise.resolve();
  var sub=rel+en.name+'/',rd=en.createReader(),all=[];out.push({f:null,rel:sub});
  return new Promise(function(ok){(function more(){rd.readEntries(function(a){if(a.length){all=all.concat(a);more()}else ok()},function(){ok()})})()})
    .then(function(){var p=Promise.resolve();all.forEach(function(c){p=p.then(function(){return walk(c,sub,out)})});return p})}
var dragN=0;
function isFiles(e){var t=e.dataTransfer&&e.dataTransfer.types;return !!t&&[].indexOf.call(t,'Files')>=0}
document.addEventListener('dragenter',function(e){if(!isFiles(e))return;dragN++;document.body.className='drag'});
document.addEventListener('dragleave',function(e){if(!isFiles(e))return;if(--dragN<=0){dragN=0;document.body.className=''}});
document.addEventListener('dragover',function(e){if(isFiles(e))e.preventDefault()});
document.addEventListener('drop',function(e){if(!isFiles(e))return;e.preventDefault();dragN=0;document.body.className='';tab('files');
  var dt=e.dataTransfer,ens=[].map.call(dt.items||[],function(it){return it.webkitGetAsEntry?it.webkitGetAsEntry():null}).filter(Boolean),dir=cur;
  if(!ens.length){upStart([].map.call(dt.files,function(f){return {f:f,rel:''}}),dir);return}
  var out=[],p=Promise.resolve();msg('引っぱって入れた物を読んでいます…');
  ens.forEach(function(en){p=p.then(function(){return walk(en,'',out)})});
  p.then(function(){upStart(out,dir)})});
if(!('ontouchstart' in window))$('dropnote').hidden=false;
$('fw').onchange=function(){
  var f=this.files[0];this.value='';if(!f)return;
  if(/merged|bootloader|partitions/.test(f.name)&&!confirm('「'+f.name+'」はプログラムではないかもしれません。送りますか？'))return;
  if(/^wifi_?tool(\.ino)?(\s*\(\d+\))?\.bin$/i.test(f.name)&&!confirm('「'+f.name+'」は Wi-Fi ツールのようです。音楽のプログラムの代わりに入ってしまいます。送りますか？'))return;
  if(!confirm('「'+f.name+'」('+size(f.size)+')で本体を更新しますか？'))return;
  var m=$('fwmsg');m.className='';m.textContent='送っています…(電源を切らないで)';
  send('/api/fw',f,$('fwprog'),function(){m.textContent='更新しました。本体が再起動します。この画面は閉じてください'},
    function(e){m.className='err';m.textContent='更新できませんでした: '+e})};
$('exit').onclick=function(){if(!plGuard())return;if(!confirm('Wi-Fi モードを終わりますか？'))return;
  post('/api/exit').then(function(){document.body.innerHTML='<h1>終わりました</h1><p>本体が再起動します。この画面は閉じてください。</p>'}).catch(function(x){alert('終われません: '+x.message)})};
// step159: インターネットから更新。st は wifi_tool.ino の NET_xxx と同じ番号
var NET={},netTimer=0,netMiss=0;
function verNum(s){var m=/^v(\d+)\.(\d+)(?:\.(\d+))?$/.exec(s||'');return m?(+m[1])*1e6+(+m[2])*1e3+(+(m[3]||0)):-1}
function netKind(cur,tag){var a=verNum(cur),b=verNum(tag);return a<0||b<0?'trial':b>a?'new':b==a?'same':'old'}   // trial: stepNN_… のような試しの版は、番号で比べられない
function netShow(j){NET=j;
  var m=$('netmsg'),go=$('netgo'),pr=$('netprog'),busy=j.st==1||(j.st>=3&&j.st<=5),k=netKind(j.cur,j.tag),t='',w=['音楽のプログラム','Wi-Fi ツール'][j.i];
  if(!j.home&&!busy&&j.st!=6)t='家の Wi-Fi につないだときだけ使えます(下の「家の Wi-Fi」で覚えさせて、入り直してください)。';
  else if(j.st==1)t='GitHub に聞いています…';
  else if(j.st==2)t=(j.broken?'公開されている版は '+j.tag+' です。音楽のプログラムが壊れているので、入れ直してください。':
    k=='new'?'新しい版 '+j.tag+' があります(今は '+j.cur+')。':
    k=='same'?'最新です('+j.cur+')。':
    k=='old'?'公開されている版は '+j.tag+' で、今の '+j.cur+' の方が新しいです。':
    '公開されている版は '+j.tag+' です。今は試しの版('+j.cur+')なので、どちらが新しいかは番号では分かりません。')+' ダウンロードは '+size(j.size)+'。';
  else if(j.st==3)t=w+'を受け取っています… '+j.pct+'%';
  else if(j.st==4)t=w+'が正しく届いたか確かめています… '+j.pct+'%';
  else if(j.st==5)t='本体に書いています… '+j.pct+'%(電源を切らないで)';
  else if(j.st==6)t='更新しました。本体が再起動します。この画面は閉じてください。'+(j.note||'');
  else if(j.st==7)t='できませんでした: '+j.err+(j.broken?'。音楽のプログラムが途中までしか書けていません。電源を切らずに、もう一度更新してください':'。今のソフトは変わっていません');
  m.textContent=t;m.className=j.st==7||j.broken&&!busy?'err':'';
  pr.hidden=!(j.st>=3&&j.st<=5);pr.value=j.pct;
  $('netchk').disabled=busy||!j.home||j.st==6;
  go.hidden=!(j.tag&&j.home&&(j.st==2||j.st==7));
  go.textContent=j.broken||k=='same'?j.tag+' を入れ直す':k=='new'?j.tag+' に更新する':j.tag+' を入れる';go.className=k=='new'||j.broken?'main':'';
  clearTimeout(netTimer);if(busy)netTimer=setTimeout(net,1000)}
function net(){fetch('/api/net').then(function(r){if(!r.ok)throw 0;return r.json()}).then(function(j){netMiss=0;netShow(j)}).catch(function(){
  clearTimeout(netTimer);if(++netMiss<20)netTimer=setTimeout(net,1500);
  else{$('netmsg').className='err';$('netmsg').textContent='本体から返事がありません。本体の画面を見てください'}})}
function netPost(u){netMiss=0;post(u).then(net).catch(function(x){net();alert('できませんでした: '+x.message)})}
$('netchk').onclick=function(){this.disabled=true;$('netmsg').textContent='GitHub に聞いています…';netPost('/api/net/check')};
$('netgo').onclick=function(){if(!plGuard())return;var k=netKind(NET.cur,NET.tag);
  if(!confirm(NET.tag+' を入れますか？ 終わると本体が再起動します。'+(!NET.broken&&(k=='old'||k=='trial')?'\n今の '+NET.cur+' より古くなるかもしれません。':'')))return;
  this.hidden=true;netPost('/api/net/update?tag='+q(NET.tag))};
var homeTimer=0;
function home(){fetch('/api/home').then(function(r){return r.json()}).then(function(j){
  var st=$('homestat');
  if(j.mode=='home')st.textContent='家の Wi-Fi「'+j.saved+'」につないでいます。PC やほかのスマホからも http://'+j.name+' か http://'+j.ip+' で開けます';
  else st.textContent=j.saved?'覚えている家の Wi-Fi:「'+j.saved+'」(今は本体の Wi-Fi)':'家の Wi-Fi は覚えていません。覚えると、次から本体が家の Wi-Fi につなぎます';
  var n=$('homenote');n.textContent=j.note;n.className=/つながりません/.test(j.note)?'err':'';
  $('homeset').hidden=j.mode=='home';
  $('hforget').hidden=!j.saved;$('hre').hidden=!(j.saved&&j.mode!='home');
  $('hsave').disabled=$('scan').disabled=!!j.testing;
  clearTimeout(homeTimer);if(j.testing)homeTimer=setTimeout(home,2000);
}).catch(function(){clearTimeout(homeTimer);homeTimer=setTimeout(home,3000)})}
$('scan').onclick=function(){var b=this;b.disabled=true;b.textContent='探しています…';
  fetch('/api/scan').then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.json()}).then(function(j){
    var s=$('ssids');s.innerHTML='';
    j.sort(function(a,c){return c.r-a.r});
    j.forEach(function(e){var o=document.createElement('option');o.value=e.s;o.textContent=e.s+(e.o?'(パスワードなし)':'')+'  '+(e.r>-60?'強い':e.r>-75?'ふつう':'弱い');s.appendChild(o)});
    if(!j.length){var o=document.createElement('option');o.value='';o.textContent='見つかりません';s.appendChild(o)}
  }).catch(function(x){alert('探せませんでした: '+x.message)}).then(function(){b.disabled=false;b.textContent='まわりの Wi-Fi を探す'})};
$('hshow').onchange=function(){$('hpw').type=this.checked?'text':'password'};
$('hsave').onclick=function(){var s=$('ssids').value,p=$('hpw').value;
  if(!s){alert('先に「まわりの Wi-Fi を探す」で選んでください');return}
  if(p&&p.length<8){alert('パスワードは 8 文字以上です');return}
  var body=new URLSearchParams();body.append('ssid',s);body.append('pw',p);
  fetch('/api/home/set',{method:'POST',body:body}).then(function(r){return r.text().then(function(t){if(!r.ok)throw new Error(t)})})
    .then(function(){$('hpw').value='';home()}).catch(function(x){alert('できませんでした: '+x.message)})};
$('hforget').onclick=function(){if(!confirm('家の Wi-Fi を忘れますか？'))return;post('/api/home/forget').then(home).catch(function(x){alert(x.message)})};
$('hre').onclick=function(){if(!confirm('本体を起き直して、家の Wi-Fi につなぎます。このページは開けなくなるので、スマホを家の Wi-Fi に戻して、本体の画面の http://… を開いてください'))return;
  post('/api/restart').then(function(){document.body.innerHTML='<h1>起き直しています</h1><p>スマホを家の Wi-Fi に戻して、本体の画面に出る http://esp32-player.local か IP を開いてください。</p>'}).catch(function(x){alert(x.message)})};
// ---- step54: 設定。値は音楽のプログラムの表の何番目か(並びを変えないこと) ----
var VL=['なし','90%','80%','70%','60%','50%','40%','30%','20%'];
var LR=['使わない','BT','再生中','注意ランプ(電池とロック)','電池の注意','ロックの合図(押すと 2回)','ロック中','充電中','曲に合わせて','一時停止中','有線で出力','スリープタイマー','いつも点ける'];   // step140
var AH=[],AM=[];for(var ai=0;ai<24;ai++)AH.push(ai+'時');for(ai=0;ai<60;ai+=5)AM.push(ai+'分');   // step141
var SETS=[
 ['bl','明るさ',['1','2','3','4','5']],
 ['sty','スタイル',['クラシック','サイバー','ガラス','大きい字']],
 ['col','色',['スタイルに合わせる','ダーク','ライト','緑','橙','高コントラスト','サイバー','ガラス','桜','海','夜','セピア']],
 ['anim','一覧の動き',['なし','なめらか']],                                  // step128
 ['dim','暗くなるまで',['しない','10秒','15秒','30秒','1分']],
 ['off','消えるまで',['しない','30秒','40秒','1分','2分']],
 ['dimu','USB 暗くなるまで',['電池と同じ','しない','10秒','15秒','30秒','1分']],   // step84
 ['offu','USB 消えるまで',['電池と同じ','しない','30秒','40秒','1分','2分']],     // step84
 ['auto','止めたまま 自動で切る',['しない','5分','10分','20分','30分','60分']],
 ['blog','電池の記録(SD の .batlog)',['オフ','オン']],                         // step85
 ['btw','有線のとき BT',['今まで通り(イヤホンを探す)','探さない']],         // step146
 ['btio','BT の番号の決め方',['自動','入力する(相手の番号を本体に入れる)','聞かない']],   // step168
 ['btlg','BT の記録(SD の .btlog)',['オフ','オン']],
 ['keym','十字キー',['標準(上下 = 1行・音量、左右 = 1画面・曲)','今まで通り(上 = 前、下 = 次)']],   // step138
 ['bswp','戻る・メニュー',['ふつう','入れ替え']],                          // step138
 ['jack','有線イヤホン',['使わない','抜いたら一時停止','一時停止+リモコンのボタン']],   // step149
 ['sks','短く飛ぶ',['5秒','10秒','15秒','30秒']],
 ['skl','長く飛ぶ',['30秒','1分','2分','3分','5分','10分']],
 ['vlw','音量の上限 有線',VL],
 ['vlb','音量の上限 BT',VL],
 ['dsp','時間の所に出すもの',['時間','歌詞','スペクトラム','波形','アルバムアート']],
 ['artv','アート表示',['小さく','全画面','曲名・時間のみ']],
 ['batv','電池の表示',['少しずつ減る','%','4ブロック','電圧']],
 ['topc','上に出すもの(再生画面の真ん中)',['時計','曲番号']],              // step135
 ['vzb','視覚化の拍',['音で見る','BPM(.bpm がある曲)']],              // step83
 ['vzf','棒の下がる速さ',['ゆっくり','普通','速い']],                     // step119
 ['gmf','画面いっぱいの絵',['普通','速い(80MHz)']],
 ['gms','絵の広げ方',['点のまま','なめらか']],
 ['ledm','LED',['全部','注意だけ','消す']],                                // step140
 ['ledb','LED 青',LR],
 ['ledg','LED 緑',LR],
 ['ledr','LED 赤',LR],
 ['alm','アラーム',['オフ','1回だけ','毎日','平日(月〜金)','土日']],            // step141
 ['alh','アラーム 時',AH],
 ['alt','アラーム 分',AM],
 ['alv','アラームの音量',['10%','20%','30%','40%','50%','60%','70%','80%']],
 ['als','アラームで鳴らすもの',['続きの曲','選んだ曲・フォルダ(本体で選ぶ)','アラーム音']],   // step142
 ['alk','アラーム音',['電子音','チャイム','やさしい']]];
var SND=[
 ['shuf','シャッフル',['オフ','オン']],
 ['rep','リピート',['全曲','1曲','しない']],
 ['spd','速さ',[[75,'x0.75'],[90,'x0.9'],[100,'x1.0'],[110,'x1.1'],[125,'x1.25'],[150,'x1.5']]],
 ['pit','高さ',[-6,-5,-4,-3,-2,-1,0,1,2,3,4,5,6].map(function(v){return [v,v>0?'+'+v:v==0?'0(そのまま)':''+v]})],
 ['eqp','イコライザー',['フラット','低音強め','高音強め','ボーカル','ドンシャリ','小音量用','カスタム']],
 ['sur','サラウンド',['オフ','弱い','強い']],                            // step177
 ['rg','音量をそろえる',['オフ','曲ごと','アルバムごと']],
 ['xf','クロスフェード',['オフ','2秒','4秒','6秒']],             // step77
 ['xfa','重ねない曲',['同じフォルダ','同じアルバム','なし']],
 ['xfb','重ねる長さ',['秒で(クロスフェードの秒)','4拍','8拍']],      // step83: .bpm がある曲だけ拍で
 ['xfq','拍の頭から',['オフ','オン']]];                                 // step83
var CSET=[                                                               // step166
 ['cas','カセットモード',['オフ','オン']],
 ['casg','始め・止めの音',['オフ','オン']],
 ['casw','巻き戻し・早送り(左・右を押し続ける)',['オフ','オン']],
 ['casv','カセットの画面',['オフ','オン']],                                // step167
 ['casf','ゆれ(テープの音)',['オフ','弱い','強い']],
 ['cash','サー音(テープの音)',['オフ','小さい','大きい']]];
var RSET=[                                                               // step172
 ['rec','レコードモード(カセットとどちらか)',['オフ','オン']],
 ['recv','レコードの画面',['オフ','オン']],
 ['recg','回り始め・止まる音',['オフ','オン']],
 ['recw','手で回す(左・右を押し続ける)',['オフ','オン']],
 ['recf','ゆれ(レコードの音)',['オフ','弱い','強い']],
 ['recp','プチプチ音',['オフ','小さい','大きい']]];
var EQF=['60Hz','250Hz','1kHz','4kHz','12kHz'];
var SKS=[5,10,15,30],SKL=[30,60,120,180,300,600];
var FA=['なし','シャッフル','リピート','BT/有線','','','プレイリストに追加','速さ','高さ','EQ プリセット','音を元に戻す',
 'フォルダを開く','プレイリストを開く','再生中のリスト','BT機器','イコライザー','設定','画面を消す','スリープタイマー','','','表示','視覚化','譜面','BPM を決める','お気に入り','カセット','区間リピート','レコード'];
var FG=['再生','エフェクト','開く'];
var FKN=['F1 短く押す','F1 長く押す','F2 短く押す','F2 長く押す','F3 短く押す','F3 長く押す'];
var SDEF={bl:3,sty:0,col:0,dim:2,off:2,auto:2,sks:1,skl:1,vlw:0,vlb:0,dsp:1,artv:0,batv:0,rg:1,xf:0,xfa:0,vzb:0,xfb:0,xfq:0,dimu:0,offu:0,blog:0,vzf:1,gmf:0,gms:1,anim:1,topc:0,keym:0,bswp:0,ledm:0,ledb:1,ledg:2,ledr:3,alm:0,alh:7,alt:0,alv:3,als:0,alk:0,btw:1,shuf:0,rep:0,spd:100,pit:0,eqp:0,eqc:[0,0,0,0,0],
 fk:[1,4,2,13,3,20],pd:[1,2,3,4,5,6,18,21,7,8,9,10,15,24,25,27,11,12,13,14,16,17,22,23],jack:2,cas:0,casg:1,casw:1,casv:1,casf:1,cash:1,rec:0,recv:1,recg:1,recw:1,recf:1,recp:1,sur:0,btio:0,btlg:0};
var SV=null;
function sec(s){return s>=60&&s%60==0?(s/60)+'分':s+'秒'}
function faName(a){var s=(a==4||a==5)?SKS[SV.sks]:(a==19||a==20)?SKL[SV.skl]:0;if(s)return sec(s)+((a==4||a==19)?'戻る':'進む');return FA[a]}
function fkName(c){return c==0?'なし':c<=3?FG[c-1]+' ▼':faName(c-3)}
function mkSel(opts,val,onch){var s=document.createElement('select');
  opts.forEach(function(o,i){var e=document.createElement('option');if(Array.isArray(o)){e.value=o[0];e.textContent=o[1]}else{e.value=i;e.textContent=o}s.appendChild(e)});
  s.value=val;s.onchange=onch;return s}
function row(label,el){var d=document.createElement('div');d.className='row';var l=document.createElement('span');l.textContent=label;d.appendChild(l);d.appendChild(el);return d}
function smsg(t,cls){var m=$('smsg');m.className=cls||'';m.textContent=t}
function sdirty(){smsg('まだ保存していません','dirty')}
function srender(){
  var a=$('sets');a.innerHTML='';
  SETS.forEach(function(t){a.appendChild(row(t[1],mkSel(t[2],SV[t[0]],function(){SV[t[0]]=+this.value;if(t[0]=='sks'||t[0]=='skl')srenderKeys();sdirty()})))});
  var b=$('snd');b.innerHTML='';
  SND.forEach(function(t){var s=mkSel(t[2],SV[t[0]],function(){SV[t[0]]=+this.value;sdirty()});s.id='s_'+t[0];b.appendChild(row(t[1],s))});
  var cs=$('cset');cs.innerHTML='';
  CSET.forEach(function(t){cs.appendChild(row(t[1],mkSel(t[2],SV[t[0]],function(){SV[t[0]]=+this.value;if(t[0]=='cas'&&SV.cas&&SV.rec){SV.rec=0;srender()}sdirty()})))});
  var rs=$('rset');rs.innerHTML='';                                       // step172
  RSET.forEach(function(t){rs.appendChild(row(t[1],mkSel(t[2],SV[t[0]],function(){SV[t[0]]=+this.value;if(t[0]=='rec'&&SV.rec&&SV.cas){SV.cas=0;srender()}sdirty()})))});
  var e=$('eqb');e.innerHTML='';
  EQF.forEach(function(f,i){var r=document.createElement('input');r.type='range';r.min=-12;r.max=12;r.step=1;r.value=SV.eqc[i];
    var v=document.createElement('span');v.className='v';
    function show(){var x=SV.eqc[i];v.textContent=(x>0?'+':'')+x+'dB'}
    show();
    r.oninput=function(){SV.eqc[i]=+this.value;show();SV.eqp=6;$('s_eqp').value=6;sdirty()};
    var d=row(f,r);d.appendChild(v);e.appendChild(d)});
  srenderKeys()}
function srenderKeys(){
  var a=$('fks');a.innerHTML='';
  var ch=[];for(var c=0;c<30;c++)ch.push([c,fkName(c)]);
  FKN.forEach(function(n,i){a.appendChild(row(n,mkSel(ch,SV.fk[i],function(){SV.fk[i]=+this.value;sdirty()})))});
  var b=$('pds');b.innerHTML='';
  var fa=[];for(var k=0;k<27;k++)fa.push([k,faName(k)]);
  FG.forEach(function(g,gi){var h=document.createElement('h3');h.textContent=g+' ▼';b.appendChild(h);
    for(var r=0;r<8;r++)(function(ix){b.appendChild(row((ix%8+1)+'番目',mkSel(fa,SV.pd[ix],function(){SV.pd[ix]=+this.value;sdirty()})))})(gi*8+r)})}
function sload(){$('sets').textContent='読んでいます…';
  fetch('/api/settings').then(function(r){if(!r.ok)throw new Error(r.status);return r.json()}).then(function(j){SV=j;srender();smsg('');
    var n=$('snote');n.textContent=j.rs?'':'まだ本体で曲を再生していないので、「音」の設定は効きません(本体で一度 曲を開いてから Wi-Fi モードに入り直してください)';n.className=j.rs?'':'err'})
  .catch(function(x){$('sets').textContent='読めませんでした: '+x.message})}
function ssave(){var b=new URLSearchParams();
  SETS.concat(SND,CSET,RSET).forEach(function(t){b.append(t[0],SV[t[0]])});
  ['fk','pd','eqc'].forEach(function(k){b.append(k,SV[k].join(','))});
  return fetch('/api/settings',{method:'POST',body:b}).then(function(r){return r.text().then(function(t){if(!r.ok)throw new Error(t||r.status)})})}
$('ssave').onclick=function(){if(!SV)return;ssave().then(function(){smsg('保存しました。Wi-Fi モードを終わると効きます')}).catch(function(x){smsg('保存できませんでした: '+x.message,'err')})};
$('ssaveq').onclick=function(){if(!SV||!plGuard())return;ssave().then(function(){return post('/api/exit')}).then(function(){
  document.body.innerHTML='<h1>保存して終わりました</h1><p>本体が再起動して、新しい設定で起きます。この画面は閉じてください。</p>'}).catch(function(x){smsg('できませんでした: '+x.message,'err')})};
$('sdef').onclick=function(){if(!SV||!confirm('全部 最初の値にしますか？(まだ保存はしません)'))return;var rs=SV.rs;SV=JSON.parse(JSON.stringify(SDEF));SV.rs=rs;srender();sdirty()};
$('sload').onclick=sload;
// ---- step69: 設定をファイルに書き出す・読み込む ----
var SKIND='esp32-music-player-settings';
function sok(k,v){var t=SETS.concat(SND,CSET,RSET).filter(function(x){return x[0]==k})[0];if(!t||typeof v!='number'||v%1)return false;
  var o=t[2];return Array.isArray(o[0])?o.some(function(x){return x[0]===v}):v>=0&&v<o.length}
function aok(a,n,lo,hi){return Array.isArray(a)&&a.length==n&&a.every(function(v){return typeof v=='number'&&v%1==0&&v>=lo&&v<=hi})}
var SARR=[['fk',6,0,31,'ファンクションキー'],['pd',24,0,28,'プルダウンの中身'],['eqc',5,-12,12,'イコライザーのカスタムの値']];
$('sexp').onclick=function(){var dirty=$('smsg').className=='dirty';
  fetch('/api/settings').then(function(r){if(!r.ok)throw new Error(r.status);return r.json()}).then(function(j){
    var s={};SETS.concat(SND,CSET,RSET).forEach(function(t){s[t[0]]=j[t[0]]});SARR.forEach(function(a){s[a[0]]=j[a[0]]});
    var d=new Date(),z=function(n){return (n<10?'0':'')+n},day=d.getFullYear()+'-'+z(d.getMonth()+1)+'-'+z(d.getDate());
    var o={kind:SKIND,ver:1,date:day+' '+z(d.getHours())+':'+z(d.getMinutes()),music:INFO.music||'',tool:INFO.ver||'',settings:s};
    var name='player-settings-'+day.replace(/-/g,'')+'-'+z(d.getHours())+z(d.getMinutes())+'.json';
    var u=URL.createObjectURL(new Blob([JSON.stringify(o,null,1)],{type:'application/json'}));
    var a=document.createElement('a');a.href=u;a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(function(){URL.revokeObjectURL(u)},10000);
    smsg('「'+name+'」に書き出しました'+(dirty?'(本体に保存してある値。画面で変えてまだ保存していない値は入っていません)':''))})
  .catch(function(x){smsg('書き出せませんでした: '+x.message,'err')})};
$('simp').onchange=function(){var f=this.files[0];this.value='';if(!f)return;
  if(!SV){smsg('先に設定を読んでください(「読み直す」)','err');return}
  if(f.size>65536){smsg('「'+f.name+'」は設定のファイルではないようです(大きすぎます)','err');return}
  var rd=new FileReader();
  rd.onerror=function(){smsg('「'+f.name+'」を読めませんでした','err')};
  rd.onload=function(){var o=null;try{o=JSON.parse(rd.result)}catch(x){}
    if(!o||o.kind!==SKIND||!o.settings||typeof o.settings!='object'){smsg('「'+f.name+'」はこの本体の設定のファイルではないようです','err');return}
    var s=o.settings,nv=JSON.parse(JSON.stringify(SV)),ch=0,bad=[],miss=0;
    SETS.concat(SND,CSET,RSET).forEach(function(t){var k=t[0];if(!(k in s)){miss++;return}if(!sok(k,s[k])){bad.push(t[1]);return}if(nv[k]!==s[k]){nv[k]=s[k];ch++}});
    SARR.forEach(function(a){var k=a[0];if(!(k in s)){miss++;return}if(!aok(s[k],a[1],a[2],a[3])){bad.push(a[4]);return}if(nv[k].join()!=s[k].join()){nv[k]=s[k].slice();ch++}});
    var t='「'+f.name+'」'+(o.date?'('+o.date+' に書き出した物)':'')+'。今と違う所 '+ch+' 個';
    if(bad.length)t+='。値がおかしいので今のままにする所: '+bad.join('、');
    if(miss)t+='。ファイルに無いので今のままにする所 '+miss+' 個';
    if(!ch){smsg(t+'。変える所はありません',bad.length?'err':'');return}
    if(!confirm(t+'\n\n画面に入れますか？(まだ本体には保存しません)'))return;
    SV=nv;srender();smsg(t+'。画面に入れました。まだ保存していません。よければ「保存」を押してください','dirty')};
  rd.readAsText(f)};
// ---- step55: プレイリスト ----
var PL=null,plPage=0,plBDir='/',plBList=[];
var PL_PAGE=100,PL_LINE_MAX=255;
function plIsList(n){return /\.m3u8?$/i.test(n)}
function plIsAudio(n){return /\.(mp3|wav|flac|m4a|ogg|opus|aif|aiff|aifc)$/i.test(n)}
function plBytes(s){return new TextEncoder().encode(s).length}
function plNorm(p){var o=[];p.split('/').forEach(function(s){if(s=='..')o.pop();else if(s&&s!='.')o.push(s)});return o.join('/')}
function plDirOf(path){return path.slice(1,path.lastIndexOf('/')>0?path.lastIndexOf('/'):1)}
// 音楽のプログラムの relativePath と同じ
function plRel(dir,t){var from=dir?dir+'/':'',c=0,k;for(k=0;k<from.length&&t[k]==from[k];k++)if(from[k]=='/')c=k+1;
  var o='';for(k=c;k<from.length;k++)if(from[k]=='/')o+='../';o+=t.slice(c);if(/^[# \t]/.test(o))o='./'+o;return o}
// 音楽のプログラムの m3uLineToPath と同じ。曲の行でなければ ''
function plLine(raw,dir){if(plBytes(raw)>PL_LINE_MAX)return '';
  var s=raw.replace(/^[ \t]+/,'').replace(/[\r \t]+$/,'');
  if(!s||s[0]=='#'||s.indexOf('://')>=0)return '';
  s=s.replace(/\\/g,'/');if(/^[a-zA-Z]:/.test(s))s=s.slice(2);
  var p=plNorm(s[0]=='/'?s:(dir?dir+'/':'')+s);return p&&plIsAudio(p)?p:''}
// 曲の行と、そのすぐ前の #EXTINF を組にする。ほかの行(コメント・URL など)は keep に取っておいて、保存するときに頭へ書く
function plParse(text,path){var dir=plDirOf(path),nl=text.indexOf('\r\n')>=0?'\r\n':'\n',ls=text.split(/\r?\n/),head=[],keep=[],items=[],inf=null,first=true;
  ls.forEach(function(l){if(!l.trim())return;
    if(first){first=false;if(/^#EXTM3U/i.test(l)){head.push(l);return}}
    if(/^#EXTINF/.test(l)){if(inf!==null)keep.push(inf);inf=l;return}
    var p=plLine(l,dir);
    if(p){items.push({p:p,raw:l,inf:inf,bad:false});inf=null}
    else{if(inf!==null){keep.push(inf);inf=null}keep.push(l)}});
  if(inf!==null)keep.push(inf);
  return {path:path,dir:dir,nl:nl,head:head,keep:keep,items:items,dirty:false}}
function plText(){var o=PL.head.concat(PL.keep);PL.items.forEach(function(e){if(e.inf!==null)o.push(e.inf);o.push(e.raw)});
  if(!o.length)o.push('#EXTM3U');return o.join(PL.nl)+PL.nl}
function plMsg(t,err){var m=$('plmsg');m.textContent=t;m.className=err?'err':''}
function plGuard(){return !(PL&&PL.dirty)||confirm('プレイリスト「'+plBase(PL.path)+'」はまだ保存していません。変更を捨てますか？')}
function plBase(p){return p.slice(p.lastIndexOf('/')+1)}
window.addEventListener('beforeunload',function(e){if(PL&&PL.dirty){e.preventDefault();e.returnValue=''}});
function plBtn(t,f,cls){var b=document.createElement('button');b.textContent=t;if(cls)b.className=cls;b.onclick=f;return b}
function plList(){var ul=$('pls');ul.textContent='読んでいます…';
  function get(d){return fetch('/api/list?path='+q(d)).then(function(r){return r.ok?r.json():[]}).then(function(j){return j.filter(function(e){return !e.d&&e.n[0]!='.'&&plIsList(e.n)}).map(function(e){return d+e.n})}).catch(function(){return []})}
  get('/').then(function(a){return get('/Playlists/').then(function(b){return a.concat(b)})}).then(function(a){
    a.sort(function(x,y){return x.localeCompare(y,'ja')});ul.innerHTML='';
    if(!a.length){var e=document.createElement('li');e.textContent='プレイリストはまだありません';ul.appendChild(e)}
    a.forEach(function(p){var li=document.createElement('li'),n=document.createElement('span');n.className='n';n.textContent=plBase(p);
      var s=document.createElement('span');s.className='s';s.textContent=p.indexOf('/Playlists/')==0?'Playlists':'一番上';
      var w=document.createElement('span');w.className='plb';
      w.appendChild(plBtn('開く',function(){if(plGuard())plOpen(p)}));
      w.appendChild(plBtn('名前',function(){plRename(p)}));
      w.appendChild(plBtn('消す',function(){plDelete(p)},'warn'));
      li.appendChild(n);li.appendChild(s);li.appendChild(w);ul.appendChild(li)})})}
function plOpen(path){plMsg('読んでいます…');$('pled').hidden=false;
  return fetch('/api/dl?path='+q(path),{cache:'no-store'}).then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.arrayBuffer()}).then(function(b){
    var text;try{text=new TextDecoder('utf-8',{fatal:true}).decode(b)}catch(e){PL=null;$('pled').hidden=false;$('pltitle').textContent=plBase(path);$('plitems').innerHTML='';$('plpager').hidden=true;plMsg('UTF-8 ではないので編集できません。パソコンで UTF-8 にして保存してください',1);return}
    PL=plParse(text,path);plPage=0;plRender();plMsg(PL.items.length+' 曲');plCheck();if($('pladd').open)plBrowse(plBDir);if($('plcat').open&&CAT)catFind();
    $('pled').scrollIntoView({block:'nearest'})}).catch(function(x){plMsg('読めませんでした: '+x.message,1)})}
// 見つからない曲に印を付ける(フォルダごとに一覧を読む)
function plCheck(){if(!PL)return;var me=PL,dirs={},names=[];me.items.forEach(function(e){var k=e.p.lastIndexOf('/'),d=k<0?'':e.p.slice(0,k).toLowerCase();if(!dirs[d]){dirs[d]=k<0?'/':'/'+e.p.slice(0,k)+'/';names.push(d)}});
  var seen={},i=0;
  function next(){if(PL!==me)return;
    if(i>=names.length||i>=60){if(i>=names.length){me.items.forEach(function(e){e.bad=!seen[e.p.toLowerCase()]});plRender()}return}
    var d=names[i++],path=dirs[d];
    fetch('/api/list?path='+q(path)).then(function(r){return r.ok?r.json():[]}).catch(function(){return []}).then(function(j){j.forEach(function(e){if(!e.d)seen[((path=='/'?'':path.slice(1))+e.n).toLowerCase()]=1});next()})}
  next()}
function plDirty(){PL.dirty=true;plMsg(PL.items.length+' 曲(まだ保存していません)');$('plmsg').className='dirty'}
function plMove(i,to){var a=PL.items;to=Math.max(0,Math.min(a.length-1,to));if(to==i)return;var e=a.splice(i,1)[0];a.splice(to,0,e);plPage=Math.floor(to/PL_PAGE);plDirty();plRender()}
function plRender(){if(!PL)return;$('pltitle').textContent=plBase(PL.path);
  var a=PL.items,pages=Math.max(1,Math.ceil(a.length/PL_PAGE));if(plPage>=pages)plPage=pages-1;
  var ul=$('plitems'),st=plPage*PL_PAGE,end=Math.min(a.length,st+PL_PAGE);ul.innerHTML='';
  if(!a.length){var e0=document.createElement('li');e0.textContent='曲が入っていません。下の「曲を足す」から入れてください';ul.appendChild(e0)}
  for(var x=st;x<end;x++)(function(i){var e=a[i],li=document.createElement('li'),no=document.createElement('span'),n=document.createElement('span');
    no.className='plno';no.textContent=i+1;n.className='n';n.textContent=plBase(e.p).replace(/\.[^.]+$/,'');
    var sub=document.createElement('div');sub.className=e.bad?'bad':'sub';sub.textContent=e.bad?'見つかりません: '+e.p:(e.p.indexOf('/')>=0?e.p.slice(0,e.p.lastIndexOf('/')):'(一番上)');n.appendChild(sub);
    var w=document.createElement('span');w.className='plb';
    var up=plBtn('↑',function(){plMove(i,i-1)}),dn=plBtn('↓',function(){plMove(i,i+1)});up.disabled=i==0;dn.disabled=i==a.length-1;up.setAttribute('aria-label','上へ');dn.setAttribute('aria-label','下へ');
    w.appendChild(up);w.appendChild(dn);
    w.appendChild(plBtn('移動',function(){var v=prompt('何番目へ動かしますか？(1〜'+a.length+')',i+1);if(v===null)return;var t=parseInt(v,10);if(!(t>=1&&t<=a.length)){alert('1〜'+a.length+' の数を入れてください');return}plMove(i,t-1)}));
    w.appendChild(plBtn('外す',function(){a.splice(i,1);plDirty();plRender()},'warn'));
    li.appendChild(no);li.appendChild(n);li.appendChild(w);ul.appendChild(li)})(x);
  $('plpager').hidden=pages<2;$('plpg').textContent=(plPage+1)+' / '+pages+' ページ';$('plprev').disabled=plPage==0;$('plnext').disabled=plPage>=pages-1;
  var bad=a.filter(function(e){return e.bad}).length,rb=$('plrmbad');rb.hidden=!bad;rb.textContent='見つからない '+bad+' 曲を外す'}
function plAdd(paths){if(!PL)return;var have={},add=0,dup=0,lng=0;PL.items.forEach(function(e){have[e.p.toLowerCase()]=1});
  paths.forEach(function(p){var k=p.toLowerCase();if(have[k]){dup++;return}var raw=plRel(PL.dir,p);if(plBytes(raw)>PL_LINE_MAX){lng++;return}
    have[k]=1;PL.items.push({p:p,raw:raw,inf:null,bad:false});add++});
  if(add){plPage=Math.floor((PL.items.length-1)/PL_PAGE);plDirty();plRender()}
  var t=add+' 曲 足しました'+(dup?'(もう入っている '+dup+' 曲は足していません)':'')+(lng?'(パスが長すぎる '+lng+' 曲は足せません)':'')+(add?' まだ保存していません':'');plMsg(t,!add);if(add)$('plmsg').className='dirty'}
function plBrowse(d){var ul=$('plblist');ul.textContent='読んでいます…';
  fetch('/api/list?path='+q(d)).then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.json()}).then(function(j){
    plBDir=d;$('plbpath').textContent=d;
    j=j.filter(function(e){return e.n[0]!='.'&&e.n!='System Volume Information'&&(e.d||plIsAudio(e.n))});
    j.sort(function(a,b){if(a.d!=b.d)return b.d-a.d;return a.n.localeCompare(b.n,'ja')});plBList=j;ul.innerHTML='';
    if(!j.length){var e0=document.createElement('li');e0.textContent='曲もフォルダもありません';ul.appendChild(e0)}
    j.forEach(function(e){var li=document.createElement('li'),n=document.createElement('span');n.className='n';
      if(e.d){var a=document.createElement('a');a.href='#';a.textContent='📁 '+e.n;a.onclick=function(v){v.preventDefault();plBrowse(d+e.n+'/')};n.appendChild(a);li.appendChild(n)}
      else{n.textContent=e.n;li.appendChild(n);li.appendChild(plBtn('足す',function(){plAdd([(d+e.n).slice(1)])}))}
      ul.appendChild(li)})}).catch(function(x){ul.textContent='読めませんでした: '+x.message})}
function plNameOk(n){if(!n||n[0]=='.'||/[\/\\:*?"<>|]/.test(n)||n.indexOf('..')>=0){alert('使えない字があります(/ \\ : * ? " < > | と、頭の点)');return false}if(plBytes(n)>100){alert('名前が長すぎます');return false}return true}
function plSaveTo(path,isNew){var f=new File([plText()],'playlist.m3u8',{type:'text/plain'});
  return new Promise(function(ok,ng){send('/api/pl/save?path='+q(path)+'&new='+(isNew?1:0),f,$('plprog'),ok,function(e){ng(new Error(e))})})}
function plRename(p){if(p==(PL&&PL.path)&&PL.dirty){alert('先に保存してください');return}
  var ext=p.slice(p.lastIndexOf('.')),old=plBase(p).slice(0,-ext.length),n=prompt('新しい名前',old);if(n===null||n===old)return;n=n.trim();if(!plNameOk(n))return;
  var to=p.slice(0,p.lastIndexOf('/')+1)+n+ext;
  post('/api/pl/mv?from='+q(p)+'&to='+q(to)).then(function(){if(PL&&PL.path==p){PL.path=to;$('pltitle').textContent=plBase(to)}plList()}).catch(function(x){alert('変えられませんでした: '+x.message)})}
function plDelete(p){if(!confirm('プレイリスト「'+plBase(p)+'」を消しますか？(曲のファイルは消しません)'))return;
  post('/api/rm?path='+q(p)).then(function(){if(PL&&PL.path==p){PL=null;$('pled').hidden=true}plList();if(cur=='/'||cur=='/Playlists/')load(cur)}).catch(function(x){alert('消せませんでした: '+x.message)})}
$('plnew').onclick=function(){if(!plGuard())return;var n=prompt('新しいプレイリストの名前');if(n===null)return;n=n.trim();if(!plNameOk(n))return;
  var path='/Playlists/'+n+'.m3u8',keep=PL;PL=plParse('#EXTM3U\n',path);
  plSaveTo(path,true).then(function(){plList();if(cur=='/Playlists/')load(cur);return plOpen(path)}).then(function(){$('pladd').open=true;plBrowse(plBDir)}).catch(function(x){PL=keep;alert('作れませんでした: '+x.message)})};
$('plreload').onclick=plList;
$('plsave').onclick=function(){if(!PL)return;var b=this,p=PL.path;b.disabled=true;plMsg('保存しています…');
  plSaveTo(p,false).then(function(){PL.dirty=false;return plOpen(p)}).then(function(){plMsg('保存しました('+(PL?PL.items.length:0)+' 曲)。Wi-Fi モードを終わると本体で使えます')}).catch(function(x){plMsg('保存できませんでした: '+x.message,1)}).then(function(){b.disabled=false})};
$('plundo').onclick=function(){if(!PL)return;if(PL.dirty&&!confirm('保存していない変更を捨てますか？'))return;PL.dirty=false;plOpen(PL.path)};
$('plclose').onclick=function(){if(!plGuard())return;PL=null;$('pled').hidden=true};
$('plrmbad').onclick=function(){if(!PL)return;var n=PL.items.filter(function(e){return e.bad}).length;if(!confirm('見つからない '+n+' 曲をこのプレイリストから外しますか？'))return;PL.items=PL.items.filter(function(e){return !e.bad});plDirty();plRender()};
$('plprev').onclick=function(){plPage--;plRender()};
$('plnext').onclick=function(){plPage++;plRender()};
$('pladd').ontoggle=function(){if(this.open)plBrowse(plBDir)};
$('plbup').onclick=function(){if(plBDir=='/')return;var p=plBDir.slice(0,-1);plBrowse(p.slice(0,p.lastIndexOf('/')+1))};
$('plball').onclick=function(){var a=plBList.filter(function(e){return !e.d}).map(function(e){return (plBDir+e.n).slice(1)});if(!a.length){plMsg('このフォルダに曲がありません',1);return}if(!confirm(a.length+' 曲を足しますか？'))return;plAdd(a)};
// ---- step70: 目録から探して足す ----
// 目録(/.catalog/catalog.bin)の形は音楽のプログラムの catalog.h と同じ: 頭 40 バイト、フォルダ ×4、アーティスト ×8、アルバム ×12、曲 ×28、文字
var CAT=null,CATR=[],CAT_SHOW=100,catTimer=0;
function catKey(s){if(s.normalize)s=s.normalize('NFKC');return s.toLowerCase().replace(/[ァ-ヶ]/g,function(c){return String.fromCharCode(c.charCodeAt(0)-0x60)})}
function catParse(buf){var u=new Uint8Array(buf),v=new DataView(buf),M='ESPCAT01',i,r,bad='目録の形が違います。本体で目録を作り直してください';
  if(buf.byteLength<40)throw new Error(bad);
  for(i=0;i<8;i++)if(u[i]!=M.charCodeAt(i))throw new Error(bad);
  function L(o){return v.getUint32(o,true)}function S(o){return v.getUint16(o,true)}
  var nD=L(12),nAr=L(16),nAl=L(20),nT=L(24),sb=L(28),od=40,oar=od+nD*4,oal=oar+nAr*8,ot=oal+nAl*12,os=ot+nT*28;
  if(L(8)!=40||os+sb!=buf.byteLength)throw new Error(bad);
  var dec=new TextDecoder('utf-8'),memo={};
  function str(o){if(o>=sb)return '';if(memo[o]!==undefined)return memo[o];var e=o;while(e<sb&&u[os+e])e++;return memo[o]=dec.decode(u.subarray(os+o,os+e))}
  var dirs=[],ars=[],als=[],t=[];
  for(i=0;i<nD;i++)dirs.push(str(L(od+i*4)).replace(/^\/+|\/+$/g,''));
  for(i=0;i<nAr;i++)ars.push(str(L(oar+i*8)));
  for(i=0;i<nAl;i++){r=oal+i*12;als.push({n:str(L(r)),a:S(r+4)})}
  for(i=0;i<nT;i++){r=ot+i*28;var d=dirs[S(r+20)]||'',al=als[S(r+22)]||{n:'',a:-1},name=str(L(r+8));
    var o={title:str(L(r))||name.replace(/\.[^.]+$/,''),artist:str(L(r+4))||ars[al.a]||'',album:al.n,p:(d?d+'/':'')+name};
    o.k=catKey([o.title,o.artist,ars[al.a]||'',o.album,o.p].join('\n'));t.push(o)}
  return t}
function catLoad(force){if(CAT&&!force){catFind();return}
  var inf=$('catinfo');inf.className='sub';inf.textContent='目録を読んでいます…';$('catlist').innerHTML='';$('catall').hidden=true;
  fetch('/api/dl?path='+q('/.catalog/catalog.bin'),{cache:'no-store'}).then(function(r){
    if(r.status==404)throw new Error('目録がありません。本体の 設定 > 情報 > 目録 で作ってください');
    if(!r.ok)return r.text().then(function(t){throw new Error('目録を読めません: '+t)});return r.arrayBuffer()})
  .then(function(b){CAT=catParse(b);inf.textContent='目録の曲 '+CAT.length+' 曲。このあと足した・動かした曲は、本体が次に起きて目録を直すまで出ません';catFind();$('catq').focus()})
  .catch(function(x){CAT=null;inf.className='err';inf.textContent=x.message})}
function catLi(t){var li=document.createElement('li'),n=document.createElement('span');n.className='n';n.textContent=t;li.appendChild(n);return li}
function catFind(){if(!CAT)return;var ws=catKey($('catq').value).split(/\s+/).filter(Boolean),ul=$('catlist'),all=$('catall');ul.innerHTML='';
  if(!ws.length){CATR=[];all.hidden=true;ul.appendChild(catLi('探す言葉を入れてください'));return}
  CATR=CAT.filter(function(t){return ws.every(function(w){return t.k.indexOf(w)>=0})});
  var have={};if(PL)PL.items.forEach(function(e){have[e.p.toLowerCase()]=1});
  CATR.slice(0,CAT_SHOW).forEach(function(t){var li=catLi(t.title),n=li.firstChild,s=document.createElement('div');s.className='sub';
    s.textContent=[t.artist,t.album].filter(Boolean).join(' / ')||t.p;n.appendChild(s);
    if(have[t.p.toLowerCase()]){var x=document.createElement('span');x.className='s';x.textContent='入っています';li.appendChild(x)}
    else{var b=plBtn('足す',function(){plAdd([t.p]);plCheck();b.disabled=true;b.textContent='足しました'});li.appendChild(b)}
    ul.appendChild(li)});
  if(!CATR.length)ul.appendChild(catLi('見つかりません'));
  else if(CATR.length>CAT_SHOW)ul.appendChild(catLi('ほか '+(CATR.length-CAT_SHOW)+' 曲。言葉を足して絞ってください(下の「全部足す」は全部を足します)'));
  all.hidden=!CATR.length;all.textContent='見つかった '+CATR.length+' 曲を全部足す'}
$('catq').oninput=function(){clearTimeout(catTimer);catTimer=setTimeout(catFind,250)};
$('catq').onkeydown=function(e){if(e.key=='Enter'){clearTimeout(catTimer);catFind()}};
$('catall').onclick=function(){if(!CATR.length||!PL)return;if(!confirm(CATR.length+' 曲を足しますか？(目録の順。もう入っている曲は足しません)'))return;
  plAdd(CATR.map(function(t){return t.p}));plCheck();catFind()};
$('catreload').onclick=function(){catLoad(true)};
$('plcat').ontoggle=function(){if(this.open)catLoad()};
// ---- step124: タブ ----
var TABS=[['files','ファイル'],['pl','プレイリスト'],['tag','タグ'],['ly','歌詞'],['bat','電池'],['btl','BT'],['set','設定'],['dev','本体']],TABON={};
function tab(k){if(!$('t_'+k))k='files';
  TABS.forEach(function(t){$('t_'+t[0]).hidden=t[0]!=k;var b=$('tb_'+t[0]);b.className=t[0]==k?'on':'';b.setAttribute('aria-selected',t[0]==k)});
  try{sessionStorage.setItem('tab',k)}catch(x){}
  if(!TABON[k]){TABON[k]=1;if(k=='tag')tgB.go(cur);if(k=='ly')lyB.go(cur);if(k=='bat')batList();if(k=='btl')logList()}
  else if(k=='bat')batDraw()}
TABS.forEach(function(t){var b=document.createElement('button');b.id='tb_'+t[0];b.textContent=t[1];b.setAttribute('role','tab');b.onclick=function(){tab(t[0]);window.scrollTo(0,0)};$('tabs').appendChild(b)});
// 曲を選ぶ小さな一覧(タグ・歌詞)。pre+'bpath'・pre+'bup'・pre+'blist' を使う。mark(名前, そのフォルダの名前の表) は右に出す字
function Brow(pre,filter,btn,pick,mark){var me={dir:'/'};
  me.go=function(d){var ul=$(pre+'blist');ul.textContent='読んでいます…';
    fetch('/api/list?path='+q(d)).then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.json()}).then(function(j){
      me.dir=d;$(pre+'bpath').textContent=d;var names={};j.forEach(function(e){if(!e.d)names[e.n.toLowerCase()]=e.n});
      j=j.filter(function(e){return e.n[0]!='.'&&e.n!='System Volume Information'&&(e.d||filter(e.n))});
      j.sort(function(a,b){if(a.d!=b.d)return b.d-a.d;return a.n.localeCompare(b.n,'ja')});ul.innerHTML='';
      if(!j.length){var e0=document.createElement('li');e0.textContent='曲もフォルダもありません';ul.appendChild(e0)}
      j.forEach(function(e){var li=document.createElement('li'),n=document.createElement('span');n.className='n';li.appendChild(n);
        if(e.d){var a=document.createElement('a');a.href='#';a.textContent='📁 '+e.n;a.onclick=function(v){v.preventDefault();me.go(d+e.n+'/')};n.appendChild(a)}
        else{n.textContent=e.n;var m=mark?mark(e.n,names):'';if(m){var s=document.createElement('span');s.className='s';s.textContent=m;li.appendChild(s)}
          li.appendChild(plBtn(btn,function(){pick(d+e.n)}))}
        ul.appendChild(li)})}).catch(function(x){ul.textContent='読めませんでした: '+x.message})};
  $(pre+'bup').onclick=function(){if(me.dir=='/')return;var p=me.dir.slice(0,-1);me.go(p.slice(0,p.lastIndexOf('/')+1))};
  return me}
function getPart(p,off,len){return fetch('/api/part?path='+q(p)+'&off='+off+'&len='+len,{cache:'no-store'}).then(function(r){
  if(!r.ok)return r.text().then(function(t){throw new Error(t||r.status)});var s=+r.headers.get('X-Size');
  return r.arrayBuffer().then(function(b){return {b:new Uint8Array(b),size:s}})})}
// ---- step124: タグ(MP3 の ID3v2)。step125: FLAC・M4A・Ogg Vorbis・Opus も(下の tgFlac・tgM4a・tgOgg) ----
var TGF=[['TIT2','曲名'],['TPE1','アーティスト'],['TALB','アルバム'],['TPE2','アルバムアーティスト'],['TRCK','トラック番号'],['TPOS','ディスク番号']];
var TG=null;
var TGEXT=/\.(mp3|flac|m4a|ogg|opus|wav|aif|aiff|aifc)$/i;
var tgB=Brow('tg',function(n){return TGEXT.test(n)},'選ぶ',function(p){if(tgGuard())tgOpen(p)});
function tgMsg(t,c){var m=$('tgmsg');m.textContent=t;m.className=c||''}
function tgGuard(){return !(TG&&TG.dirty)||confirm('タグはまだ保存していません。変更を捨てますか？')}
function ss4(b,o){return (b[o]<<21)|(b[o+1]<<14)|(b[o+2]<<7)|b[o+3]}
function be4(b,o){return b[o]*16777216+(b[o+1]<<16)+(b[o+2]<<8)+b[o+3]}
// 文字の枠の中身(頭の 1 バイトが文字の形)。いくつも入っていたら最初の 1つ。音楽のプログラムの decodeText と同じ順で試す
function tgText(enc,d){var s='';
  try{if(enc==1||enc==2){var le=false,o=0,e;if(enc==1&&d.length>=2){if(d[0]==255&&d[1]==254){le=true;o=2}else if(d[0]==254&&d[1]==255)o=2;else le=true}
      for(e=o;e+1<d.length&&(d[e]||d[e+1]);e+=2);s=new TextDecoder(le?'utf-16le':'utf-16be').decode(d.subarray(o,e))}
    else{var k=0;while(k<d.length&&d[k])k++;var x=d.subarray(0,k);
      if(enc==3)s=new TextDecoder('utf-8').decode(x);
      else{try{s=new TextDecoder('utf-8',{fatal:true}).decode(x)}catch(z){try{s=new TextDecoder('shift_jis',{fatal:true}).decode(x)}catch(z2){s=new TextDecoder('windows-1252').decode(x)}}}}
  }catch(z){s=''}
  return s.replace(/[\x00-\x1f]/g,'').trim()}
function tgParse(t,b,fl){var v4=t.ver==4,pos=10,end=Math.min(b.length,10+ss4(b,6)),ids={};TGF.forEach(function(f){ids[f[0]]=1});
  if(fl&0x40)pos+=v4?ss4(b,10):be4(b,10)+4;   // 拡張ヘッダは捨てる(保存するときは付けない)
  while(pos+10<=end){var id=String.fromCharCode(b[pos],b[pos+1],b[pos+2],b[pos+3]);if(!/^[A-Z0-9]{4}$/.test(id))break;   // 0 なら余白
    var fs=v4&&!((b[pos+4]|b[pos+5]|b[pos+6]|b[pos+7])&0x80)?ss4(b,pos+4):be4(b,pos+4);
    if(pos+10+fs>end)break;
    var hard=v4?(b[pos+9]&0x0F):(b[pos+9]&0xE0),raw=b.slice(pos,pos+10+fs);   // 圧縮・暗号・非同期化などは読めない
    if(id=='APIC'&&!hard&&t.pics&&fs>4){var pc=apicParse(b.subarray(pos+10,pos+10+fs));   // step127: 絵
      if(pc){t.frames.push({id:id,raw:raw,pic:true});t.pics.push(pc)}else t.frames.push({id:id,raw:raw})}
    else if(!ids[id])t.frames.push({id:id,raw:raw});
    else if(hard){t.lock[id]=1;t.frames.push({id:id,raw:raw})}
    else if(!(id in t.vals)&&fs>0)t.vals[id]=tgText(b[pos+10],b.subarray(pos+11,pos+10+fs));   // 2つ目の同じ枠は捨てる
    pos+=10+fs}}
function tgV1(t,b){if(b.length<128||b[0]!=84||b[1]!=65||b[2]!=71)return;   // "TAG"
  function f(o,n){var x=b.subarray(o,o+n),k=x.length;while(k>0&&(x[k-1]==0||x[k-1]==32))k--;return tgText(0,x.subarray(0,k))}
  t.v1={TIT2:f(3,30),TPE1:f(33,30),TALB:f(63,30)};if(b[125]==0&&b[126])t.v1.TRCK=''+b[126]}
function tgOpen(p,after){TG=null;$('tged').hidden=false;$('tgtitle').textContent=plBase(p);$('tgform').innerHTML='';$('tginfo').textContent='';tgMsg('読んでいます…');
  return getPart(p,0,16).then(function(h){var b=h.b,t={path:p,size:h.size,ver:4,total:0,frames:[],vals:{},lock:{},v1:{},why:'',info:'',dirty:false,off:0,old:0,crc:0,pics:[],artShown:-1,art:null,artOk:false,ogd:0,ogs:0};
    var m=String.fromCharCode.apply(null,b.subarray(0,12)),pr;
    if(m.slice(0,4)=='RIFF'&&m.slice(8,12)=='WAVE')pr=tgWav(t,false);
    else if(m.slice(0,4)=='FORM'&&/^AIF[FC]$/.test(m.slice(8,12)))pr=tgWav(t,true);
    else if(m.slice(0,4)=='fLaC')pr=tgFlac(t);
    else if(m.slice(0,4)=='OggS')pr=tgOgg(t);
    else if(m.slice(4,8)=='ftyp')pr=tgM4a(t);
    else if(/\.mp3$/i.test(p))pr=tgMp3(t,b);
    else{t.why='この曲の形は分かりません(中身が拡張子と違う?)';pr=Promise.resolve()}
    return pr.then(function(){TG=t;tgRender();if(after)tgMsg(after)})})
  .catch(function(x){tgMsg('読めませんでした: '+x.message,'err')})}
function tgMp3(t,b){var p=t.path,pr=Promise.resolve();
  if(b.length>=10&&b[0]==73&&b[1]==68&&b[2]==51){   // "ID3"
    if((b[6]|b[7]|b[8]|b[9])&0x80)t.why='タグの大きさが壊れているので直せません';
    else{t.ver=b[3];t.total=10+ss4(b,6)+(b[3]==4&&(b[5]&0x10)?10:0);
      if(t.ver<3||t.ver>4)t.why='古い形のタグ(ID3v2.'+t.ver+')なので直せません';
      else if(b[5]&0x80)t.why='「非同期化」の付いたタグなので直せません';
      else if(t.total>3000000)t.why='タグが大きすぎます(3MB まで)';
      else{var fl=b[5];pr=getPart(p,0,t.total).then(function(x){t.crc=crc32(x.b);tgParse(t,x.b,fl)})}}}
  if(t.size>=t.total+128)pr=pr.then(function(){return getPart(p,t.size-128,128)}).then(function(x){tgV1(t,x.b)});
  return pr.then(function(){if(t.size==t.total)t.why=t.why||'音が入っていないファイルです';t.old=t.total;t.build=function(){return tgBuild(t)};t.artOk=true;
    var v1=TGF.filter(function(x){return t.vals[x[0]]===undefined&&t.v1[x[0]]}).map(function(x){return x[1]});
    t.info=t.total?'MP3・ID3v2.'+t.ver+' のタグ('+size(t.total)+(t.frames.length?'。ほかの情報 '+t.frames.length+' 個(絵など)はそのまま残します':'')+')':'MP3。ID3v2 のタグはありません。保存すると作ります';
    if(v1.length)t.info+='。'+v1.join('・')+' は古い形(ID3v1)から読みました。保存すると ID3v2 に入ります'})}function tgRender(){var t=TG,f=$('tgform'),v1=[];f.innerHTML='';
  TGF.forEach(function(x){var id=x[0],i=document.createElement('input');i.type='text';i.id='tg_'+id;i.setAttribute('aria-label',x[1]);
    var v=t.vals[id];if(v===undefined&&t.v1[id]){v=t.v1[id];v1.push(x[1])}
    i.value=v||'';i.disabled=!!(t.lock[id]||t.why);
    if(id=='TRCK'||id=='TPOS'){i.inputMode='numeric';i.placeholder='例: 3 か 3/12'}
    i.oninput=function(){t.dirty=true;tgMsg('まだ保存していません','dirty')};
    f.appendChild(row(x[1],i))});
  var inf=t.info;
  if(Object.keys(t.lock).length)inf+='。読めない形の枠(灰色)は変えられません';
  $('tginfo').textContent=inf;$('tgsave').disabled=!!t.why;tgArtRender();tgMsg(t.why,t.why?'err':'')}
// 新しいタグを作る。6つの枠は入れた値で作り直し、ほかの枠は中身のまま。元の大きさに入れば余白で埋める(その場で書き換えになる)
function tgBuild(t){var v4=t.ver!=3,parts=[],len=0;
  function hdr(id,n){var h=new Uint8Array(10);for(var i=0;i<4;i++)h[i]=id.charCodeAt(i);
    if(v4){h[4]=(n>>21)&127;h[5]=(n>>14)&127;h[6]=(n>>7)&127;h[7]=n&127}else{h[4]=(n>>>24)&255;h[5]=(n>>16)&255;h[6]=(n>>8)&255;h[7]=n&255}return h}
  function push(a){parts.push(a);len+=a.length}
  TGF.forEach(function(x){var id=x[0];if(t.lock[id])return;var s=$('tg_'+id).value.trim();if(!s)return;var body,i;
    if(v4){var u=new TextEncoder().encode(s);body=new Uint8Array(1+u.length);body[0]=3;body.set(u,1)}
    else{body=new Uint8Array(3+s.length*2);body[0]=1;body[1]=255;body[2]=254;for(i=0;i<s.length;i++){var c=s.charCodeAt(i);body[3+i*2]=c&255;body[4+i*2]=c>>8}}
    push(hdr(id,body.length));push(body)});
  t.frames.forEach(function(f){if(!f.pic)push(f.raw)});
  // step127: 絵の枠(APIC)は最後にまとめる。替えた絵は表紙(3)として作る
  artList(t,t.frames.filter(function(f){return f.pic}).map(function(f){return f.raw}),function(a){
    var body=cat8([new Uint8Array([0]),latin(a.mime),new Uint8Array([0,3,0]),a.data]);return cat8([hdr('APIC',body.length),body])}).forEach(push);
  var sz=len<=t.total-10?t.total-10:len+2048,out=new Uint8Array(10+sz),o=10;
  out.set([73,68,51,v4?4:3,0,0,(sz>>21)&127,(sz>>14)&127,(sz>>7)&127,sz&127]);
  parts.forEach(function(a){out.set(a,o);o+=a.length});return out}
$('tgsave').onclick=function(){var t=TG;if(!t||t.why)return;
  if(['TRCK','TPOS'].some(function(id){var v=$('tg_'+id).value.trim();return v&&!/^\d{1,4}(\/\d{1,4})?$/.test(v)})){tgMsg('トラック番号・ディスク番号は 3 か 3/12 のように数で入れてください','err');return}
  var out=t.build();if(!out)return;
  // step126: { parts: [{off,old,crc,data}…] }(WAV・AIFF)か、1か所の Uint8Array
  var parts=out.parts||[{off:t.off,old:t.old,crc:t.crc,data:out}],len=0,slow=!!t.ogd;   // step127: Ogg のページの番号を直すときは写す
  parts.forEach(function(r,i){len+=r.data.length;if(r.data.length!=r.old&&!(i==parts.length-1&&r.data.length>r.old&&r.off+r.old==t.size))slow=true});
  if(len>3000000){tgMsg('タグが大きすぎます(3MB まで。大きな絵が入っている?)','err');return}
  if(slow&&!confirm('タグが入りきらないので、曲のファイル('+size(t.size)+')を丸ごと書き直します。少し時間がかかります。続けますか？'))return;
  var b=this;b.disabled=true;tgMsg(slow?'書いています…(曲を丸ごと書き直すので時間がかかります。このページを閉じないでください)':'書いています…');
  var url='/api/tag?path='+q(t.path)+'&size='+t.size;
  if(out.parts){url+='&n='+parts.length;parts.forEach(function(r,i){url+='&off'+i+'='+r.off+'&old'+i+'='+r.old+'&crc'+i+'='+r.crc+'&len'+i+'='+r.data.length})}
  else url+='&off='+t.off+'&old='+t.old+'&crc='+t.crc;
  if(t.ogd)url+='&ogd='+t.ogd+'&ogs='+t.ogs;
  send(url,new File([cat8(parts.map(function(r){return r.data}))],'tag.bin',{type:'application/octet-stream'}),$('tgprog'),function(){b.disabled=false;
    t.dirty=false;tgOpen(t.path,'保存しました。本体が次に起きたときに、この曲の目録も直します')},
    function(e){b.disabled=false;tgMsg('保存できませんでした: '+e,'err')})};$('tgundo').onclick=function(){if(!TG)return;if(TG.dirty&&!confirm('保存していない変更を捨てますか？'))return;TG.dirty=false;tgOpen(TG.path)};
// ---- step125: FLAC・M4A・Ogg のタグ ----
// どれも「ファイルの [off, off+old) を作り直した部分と入れ替える」形で /api/tag に送る。crc はその部分の CRC-32(本体が同じか確かめる)
var CRCT=null,OGGT=null;
function crc32(b){if(!CRCT){CRCT=new Uint32Array(256);for(var n=0;n<256;n++){var c=n;for(var k=0;k<8;k++)c=c&1?0xEDB88320^(c>>>1):c>>>1;CRCT[n]=c>>>0}}
  var c=0xFFFFFFFF;for(var i=0;i<b.length;i++)c=CRCT[(c^b[i])&255]^(c>>>8);return (c^0xFFFFFFFF)>>>0}
function oggCrc(b){if(!OGGT){OGGT=new Uint32Array(256);for(var n=0;n<256;n++){var r=n<<24;for(var k=0;k<8;k++)r=r&0x80000000?(r<<1)^0x04C11DB7:r<<1;OGGT[n]=r>>>0}}
  var c=0;for(var i=0;i<b.length;i++)c=((c<<8)^OGGT[((c>>>24)^b[i])&255])>>>0;return c}
function le4(b,o){return b[o]+(b[o+1]<<8)+(b[o+2]<<16)+b[o+3]*16777216}
function setLe4(b,o,v){b[o]=v&255;b[o+1]=(v>>>8)&255;b[o+2]=(v>>>16)&255;b[o+3]=(v>>>24)&255}
function setBe4(b,o,v){b[o]=(v>>>24)&255;b[o+1]=(v>>>16)&255;b[o+2]=(v>>>8)&255;b[o+3]=v&255}
function u8(s){return new TextEncoder().encode(s)}
function latin(s){var b=new Uint8Array(s.length);for(var i=0;i<s.length;i++)b[i]=s.charCodeAt(i)&255;return b}
function cat8(a){var n=0;a.forEach(function(x){n+=x.length});var o=new Uint8Array(n),k=0;a.forEach(function(x){o.set(x,k);k+=x.length});return o}
function str4(b,o){return String.fromCharCode(b[o],b[o+1],b[o+2],b[o+3])}
// 大きな所も 4MB ずつ読む(本体の /api/part は 4MB まで)
function getRange(p,off,len){var parts=[],k=0;
  function next(){if(k>=len)return Promise.resolve(cat8(parts));var n=Math.min(4000000,len-k);
    return getPart(p,off+k,n).then(function(x){if(!x.b.length)throw new Error('ファイルが途中で終わっています');parts.push(x.b);k+=x.b.length;return next()})}
  return next()}
// 入れた値(トラック番号は 3/12 を 番号・全部 に分ける)
function tgNum(id){var v=$('tg_'+id).value.trim(),m=v.match(/^(\d+)(?:\/(\d+))?$/);return m?{n:+m[1],t:m[2]?+m[2]:0}:null}
// ---- Vorbis コメント(FLAC・Ogg Vorbis・Opus で同じ) ----
var VCK={TITLE:'TIT2',ARTIST:'TPE1',ALBUM:'TALB',ALBUMARTIST:'TPE2','ALBUM ARTIST':'TPE2',TRACKNUMBER:'TRCK',DISCNUMBER:'TPOS'};
var VCT={TRACKTOTAL:'TRCK',TOTALTRACKS:'TRCK',DISCTOTAL:'TPOS',TOTALDISCS:'TPOS'};
function vcParse(b,o){var dec=new TextDecoder('utf-8'),vl=le4(b,o),r={vendor:b.slice(o+4,o+4+vl),items:[]};o+=4+vl;
  if(o+4>b.length)throw new Error('コメントが壊れています');var n=le4(b,o);o+=4;
  for(var i=0;i<n;i++){if(o+4>b.length)throw new Error('コメントが壊れています');var l=le4(b,o);if(o+4+l>b.length)throw new Error('コメントが壊れています');
    var raw=b.slice(o+4,o+4+l),s=dec.decode(raw),e=s.indexOf('=');r.items.push({k:e<0?s.toUpperCase():s.slice(0,e).toUpperCase(),v:e<0?'':s.slice(e+1),raw:raw});o+=4+l}
  r.end=o;return r}
function vcVals(t,vc){var tot={},dup=0;
  vc.items.forEach(function(it){var id=VCK[it.k];if(id){if(id in t.vals)dup++;else t.vals[id]=it.v.trim()}else if(VCT[it.k]&&!tot[VCT[it.k]])tot[VCT[it.k]]=it.v.trim()});
  ['TRCK','TPOS'].forEach(function(id){if(t.vals[id]&&tot[id]&&t.vals[id].indexOf('/')<0&&/^\d+$/.test(tot[id]))t.vals[id]+='/'+tot[id]});
  t.others=vc.items.filter(function(it){return !VCK[it.k]&&!VCT[it.k]}).length;
  return dup}
// 6つを入れた値で作り直し、ほかの項目は中身のまま後ろに
// step127: t があれば(Ogg)絵の項目(METADATA_BLOCK_PICTURE・COVERART)を t.art のとおりに作り直して最後に置く
function vcBuild(vc,t){var list=[],add=function(k,v){list.push(u8(k+'='+v))};
  [['TIT2','TITLE'],['TPE1','ARTIST'],['TALB','ALBUM'],['TPE2','ALBUMARTIST']].forEach(function(x){var v=$('tg_'+x[0]).value.trim();if(v)add(x[1],v)});
  [['TRCK','TRACKNUMBER','TRACKTOTAL'],['TPOS','DISCNUMBER','DISCTOTAL']].forEach(function(x){var n=tgNum(x[0]);if(n){add(x[1],''+n.n);if(n.t)add(x[2],''+n.t)}});
  vc.items.forEach(function(it){if(VCK[it.k]||VCT[it.k])return;if(t&&(VCPIC[it.k]||(t.art&&it.k=='COVERARTMIME')))return;list.push(it.raw)});
  if(t)artList(t,vc.items.filter(function(it){return VCPIC[it.k]}).map(function(it){return it.raw}),function(a){return cat8([latin('METADATA_BLOCK_PICTURE='),latin(b64(flacPicMake(a)))])}).forEach(function(r){list.push(r)});
  var parts=[new Uint8Array(4),vc.vendor,new Uint8Array(4)];setLe4(parts[0],0,vc.vendor.length);setLe4(parts[2],0,list.length);
  list.forEach(function(r){var h=new Uint8Array(4);setLe4(h,0,r.length);parts.push(h,r)});return cat8(parts)}
function vcInfo(t,name,dup){return name+(t.others?'。ほかの項目 '+t.others+' 個(絵など)はそのまま残します':'')+(dup?'。同じ項目が 2つ以上あるもの(アーティストなど)は、保存すると最初の 1つだけになります':'')}
// ---- FLAC: 頭のメタデータのかたまり。コメントを作り直し、余白(PADDING)で元の大きさに合わせる ----
function tgFlac(t){var p=t.path;
  function step(b){var o=4,bl=[];
    while(true){if(o+4>b.length)return more(o+4);var last=b[o]&128,type=b[o]&127,len=(b[o+1]<<16)|(b[o+2]<<8)|b[o+3];
      if(o+4+len>b.length)return more(o+4+len+4);bl.push({type:type,data:b.subarray(o+4,o+4+len)});o+=4+len;if(last)break}
    if(!bl.length||bl[0].type!=0){t.why='FLAC の形が違います';return}
    t.old=o;t.crc=crc32(b.subarray(0,o));var vi=-1;bl.forEach(function(x,i){if(x.type==4&&vi<0)vi=i});
    var vc=vi>=0?vcParse(bl[vi].data,0):{vendor:u8('esp32-player'),items:[]},dup=vcVals(t,vc),picBl=bl.filter(function(x){return x.type==6});
    picBl.forEach(function(x){var pc=flacPicParse(x.data);t.pics.push(pc||{type:-1,data:null})});t.artOk=true;   // step127
    t.info=vcInfo(t,'FLAC'+(vi<0?'。タグはありません。保存すると作ります':''),dup);
    t.build=function(){var nv=vcBuild(vc),blocks=[bl[0]],placed=false;
      if(nv.length>=16777216){tgMsg('タグが大きすぎます','err');return null}
      bl.forEach(function(x,i){if(i==0||x.type==1||x.type==6)return;if(x.type==4){if(!placed){blocks.push({type:4,data:nv});placed=true}return}blocks.push(x)});
      if(!placed)blocks.splice(1,0,{type:4,data:nv});
      artList(t,picBl.map(function(x){return x.data}),flacPicMake).forEach(function(d){blocks.push({type:6,data:d})});   // step127: 絵のかたまり
      var len=4;blocks.forEach(function(x){len+=4+x.data.length});
      var pad=len==t.old?-1:(len+4<=t.old&&t.old-len-4<1048576)?t.old-len-4:2048;
      if(pad>=0)blocks.push({type:1,data:new Uint8Array(pad)});
      var parts=[latin('fLaC')];blocks.forEach(function(x,i){var h=new Uint8Array(4);h[0]=x.type|(i==blocks.length-1?128:0);h[1]=(x.data.length>>16)&255;h[2]=(x.data.length>>8)&255;h[3]=x.data.length&255;parts.push(h,x.data)});
      return cat8(parts)}}
  var got=0;
  function more(n){if(n>16000000){t.why='タグが大きすぎます';return}var w=Math.min(t.size,Math.max(n,65536));if(w<=got){t.why='FLAC の形が壊れています';return}got=w;return getRange(p,0,w).then(step)}
  return more(65536)}
// ---- Ogg Vorbis・Opus: 頭のページ(1つ目の音の決まり + コメント(+ Vorbis はもう 1つ))を作り直す。
// ページの数は変えない(後ろのページの番号がずれないように)。元と同じ長さにできれば、コメントの後ろを 0 で埋める ----
function oggPages(b,o,K,serial,pkts){   // pkts を K ページに分ける。できなければ null
  var segs=[];pkts.forEach(function(pk){var n=pk.length;while(n>=255){segs.push(255);n-=255}segs.push(n)});
  var S=segs.length;if(S<K||S>255*K)return null;
  var data=cat8(pkts),out=[],si=0,di=0,cont=false;
  for(var i=0;i<K;i++){var ns=Math.floor(S/K)+(i<S%K?1:0),lac=segs.slice(si,si+ns),dl=0,ends=false;si+=ns;
    lac.forEach(function(v){dl+=v;if(v<255)ends=true});
    var pg=new Uint8Array(27+ns+dl);pg.set(latin('OggS'));pg[5]=cont?1:0;
    for(var k=6;k<14;k++)pg[k]=ends?0:255;setLe4(pg,14,serial);setLe4(pg,18,1+i);pg[26]=ns;pg.set(lac,27);pg.set(data.subarray(di,di+dl),27+ns);di+=dl;
    setLe4(pg,22,oggCrc(pg));out.push(pg);cont=lac[lac.length-1]==255}
  return cat8(out)}
function tgOgg(t){var p=t.path;
  function step(b){var o=0,pages=[],pkts=[],cur=[],need=0,serial=-1,end=-1;
    while(end<0){if(o+27>b.length)return more(o+27+255);if(str4(b,o)!='OggS'){t.why='Ogg の形が違います';return}
      var ns=b[o+26];if(o+27+ns>b.length)return more(o+27+ns);var dl=0;for(var k=0;k<ns;k++)dl+=b[o+27+k];
      if(o+27+ns+dl>b.length)return more(o+27+ns+dl);
      var sr=le4(b,o+14);if(serial<0)serial=sr;else if(sr!=serial){t.why='流れが 2つ以上ある Ogg は直せません';return}
      var d=o+27+ns;
      for(k=0;k<ns;k++){var v=b[o+27+k];cur.push(b.subarray(d,d+v));d+=v;
        if(v<255){pkts.push(cat8(cur));cur=[];
          if(pkts.length==1){var h=String.fromCharCode.apply(null,pkts[0].subarray(0,8));need=h=='OpusHead'?2:h.slice(1,7)=='vorbis'&&pkts[0][0]==1?3:0;
            if(!need){t.why='Vorbis・Opus でない Ogg は直せません';return}
            if(pages.length||k!=ns-1){t.why='Ogg の頭の形が違います';return}}
          if(pkts.length==need){if(k!=ns-1){t.why='Ogg の頭の形が違います(音が同じページにある)';return}end=o+27+ns+dl}}}
      pages.push(o);o+=27+ns+dl}
    var opus=need==2,K=pages.length-1,cp=pkts[1],p0=pages[1],vc,rest=null;
    if(opus){if(String.fromCharCode.apply(null,cp.subarray(0,8))!='OpusTags'){t.why='Opus のコメントが見つかりません';return}vc=vcParse(cp,8);
      var r=cp.subarray(vc.end);if(r.length&&(r[0]&1))rest=r.slice()}
    else{if(cp[0]!=3||String.fromCharCode.apply(null,cp.subarray(1,7))!='vorbis'){t.why='Vorbis のコメントが見つかりません';return}vc=vcParse(cp,7);
      if(vc.end>=cp.length||!(cp[vc.end]&1)){t.why='Vorbis のコメントが壊れています';return}}
    t.old=end;t.crc=crc32(b.subarray(0,end));var dup=vcVals(t,vc);
    vc.items.forEach(function(it){if(!VCPIC[it.k])return;var d=null;try{d=unb64(it.v)}catch(z){}   // step127: 絵
      t.pics.push(!d?{type:-1,data:null}:it.k=='COVERART'?{type:-1,data:d}:(flacPicParse(d)||{type:-1,data:null}))});t.artOk=true;
    t.info=vcInfo(t,opus?'Ogg Opus':'Ogg Vorbis',dup);
    var head=b.slice(0,p0),setup=opus?null:pkts[2];
    t.build=function(){var v=vcBuild(vc,t);t.ogd=0;t.ogs=serial;
      function mk(pad){var c=opus?cat8([latin('OpusTags'),v,rest||new Uint8Array(pad)]):cat8([new Uint8Array([3]),latin('vorbis'),v,new Uint8Array([1]),new Uint8Array(pad)]);
        return opus?[c]:[c,setup]}
      function len(pad){var S=0,D=0;mk(pad).forEach(function(pk){S+=Math.floor(pk.length/255)+1;D+=pk.length});return {S:S,L:p0+27*K+S+D}}
      var pad=0,x=len(0);
      while(x.S<K&&!rest){pad+=255;x=len(pad)}                     // ページの数に足りなければ埋める
      if(!rest&&x.L<t.old&&t.old-x.L<=65536){var p2=pad+t.old-x.L;while(p2>pad&&len(p2).L>t.old)p2--;if(len(p2).L==t.old)pad=p2}   // 同じ長さにできればその場で書ける
      var pg=oggPages(b,0,K,serial,mk(pad));
      if(!pg){   // step127: 元のページの数に入らない(大きな絵など)→ ページを増やす・減らす。後ろのページの番号は本体が直す
        var pk=mk(0),S=0;pk.forEach(function(x){S+=Math.floor(x.length/255)+1});var K2=Math.max(opus?1:2,Math.ceil(S/255));
        pg=oggPages(b,0,K2,serial,pk);if(!pg){tgMsg('Ogg の頭のページを作れません','err');return null}
        t.ogd=K2-K}
      return cat8([head,pg])}}
  var got=0;
  function more(n){if(n>16000000){t.why='タグが大きすぎます';return}var w=Math.min(t.size,Math.max(n*2,65536));if(w<=got){t.why='Ogg の形が壊れています';return}got=w;return getRange(p,0,w).then(step)}
  return more(32768)}
// ---- M4A: moov の中の udta > meta > ilst を作り直す。moov の大きさが変わって、音(mdat)が moov の後ろなら、stco・co64 の場所をずらす ----
var M4K={'\xA9nam':'TIT2','\xA9ART':'TPE1','\xA9alb':'TALB','aART':'TPE2'};
function m4Kids(b,from,to){var o=[],at=from;
  while(at+8<=to){var sz=be4(b,at),hl=8;if(sz==1){sz=be4(b,at+8)*4294967296+be4(b,at+12);hl=16}else if(sz==0)sz=to-at;
    if(sz<hl||at+sz>to)break;o.push({type:str4(b,at+4),off:at,sz:sz,hl:hl});at+=sz}return o}
function m4Find(kids,type){for(var i=0;i<kids.length;i++)if(kids[i].type==type)return kids[i];return null}
function tgM4a(t){var p=t.path,top=[],buf=null,bufOff=0;
  function hdrAt(off){if(buf&&off>=bufOff&&off+16<=bufOff+buf.length)return Promise.resolve(buf.subarray(off-bufOff,off-bufOff+16));
    return getPart(p,off,16).then(function(x){return x.b})}
  function walk(off){if(off+8>t.size)return Promise.resolve();
    return hdrAt(off).then(function(h){if(h.length<8)return;var sz=be4(h,0),hl=8;if(sz==1){sz=be4(h,8)*4294967296+be4(h,12);hl=16}else if(sz==0)sz=t.size-off;
      if(sz<hl||off+sz>t.size){t.why='M4A の形が壊れています';return}top.push({type:str4(h,4),off:off,sz:sz});return walk(off+sz)})}
  return getPart(p,0,65536).then(function(x){buf=x.b;return walk(0)}).then(function(){if(t.why)return;
    var mi=-1;top.forEach(function(a,i){if(a.type=='moov'&&mi<0)mi=i});if(mi<0){t.why='M4A の moov が見つかりません';return}
    var mv=top[mi],end=mv.off+mv.sz;for(var i=mi+1;i<top.length&&(top[i].type=='free'||top[i].type=='skip');i++)end+=top[i].sz;
    var after=top.some(function(a){return a.type=='mdat'&&a.off>mv.off});
    if(end-mv.off>16000000){t.why='moov が大きすぎます';return}
    t.off=mv.off;t.old=end-mv.off;
    return getRange(p,mv.off,t.old).then(function(b){t.crc=crc32(b);m4Read(t,b,mv.sz,after)})})}
function m4Read(t,b,msz,after){var dec=new TextDecoder('utf-8');
  var moov=m4Kids(b,0,msz)[0],kids=m4Kids(b,moov.hl,msz),udta=m4Find(kids,'udta'),meta=null,ilst=null,mfb=0,items=[];
  if(udta){meta=m4Find(m4Kids(b,udta.off+udta.hl,udta.off+udta.sz),'meta')}
  if(meta){mfb=be4(b,meta.off+meta.hl)==0?4:0;ilst=m4Find(m4Kids(b,meta.off+meta.hl+mfb,meta.off+meta.sz),'ilst')}
  if(ilst)items=m4Kids(b,ilst.off+ilst.hl,ilst.off+ilst.sz);
  var others=0,covr=[];
  items.forEach(function(it){var id=M4K[it.type],num=it.type=='trkn'?'TRCK':it.type=='disk'?'TPOS':null;
    if(it.type=='covr'){m4Kids(b,it.off+it.hl,it.off+it.sz).forEach(function(d){if(d.type!='data'||d.sz<16)return;   // step127: 絵(data がいくつも入ることがある)
      covr.push(b.subarray(d.off,d.off+d.sz));var v=b.subarray(d.off+16,d.off+d.sz);t.pics.push({type:0,data:v,mime:artKind(v)?'image/'+artKind(v):''})});return}
    if(!id&&!num){others++;return}
    var d=m4Find(m4Kids(b,it.off+it.hl,it.off+it.sz),'data');if(!d)return;var v=b.subarray(d.off+16,d.off+d.sz),fl=be4(b,d.off+8)&0xFFFFFF;
    if(id){if(!(id in t.vals))t.vals[id]=(fl==2?new TextDecoder('utf-16be').decode(v):dec.decode(v)).replace(/[\x00-\x1f]/g,'').trim()}
    else if(v.length>=4&&!(num in t.vals)){var n=(v[2]<<8)|v[3],tt=v.length>=6?(v[4]<<8)|v[5]:0;if(n)t.vals[num]=n+(tt?'/'+tt:'')}});
  t.others=others;t.artOk=true;
  t.info='M4A'+(ilst?'':'。タグはありません。保存すると作ります')+(others?'。ほかの項目 '+others+' 個はそのまま残します':'');
  t.build=function(){
    function atom(type,body){var h=new Uint8Array(8);setBe4(h,0,8+body.length);h.set(latin(type),4);return cat8([h,body])}
    function dataAtom(fl,v){var h=new Uint8Array(8);setBe4(h,0,fl);return atom('data',cat8([h,v]))}
    var list=[];
    [['TIT2','\xA9nam'],['TPE1','\xA9ART'],['TALB','\xA9alb'],['TPE2','aART']].forEach(function(x){var v=$('tg_'+x[0]).value.trim();if(v)list.push(atom(x[1],dataAtom(1,u8(v))))});
    [['TRCK','trkn',8],['TPOS','disk',6]].forEach(function(x){var n=tgNum(x[0]);if(!n)return;var v=new Uint8Array(x[2]);v[2]=(n.n>>8)&255;v[3]=n.n&255;v[4]=(n.t>>8)&255;v[5]=n.t&255;list.push(atom(x[1],dataAtom(0,v)))});
    items.forEach(function(it){if(!M4K[it.type]&&it.type!='trkn'&&it.type!='disk'&&it.type!='covr')list.push(b.subarray(it.off,it.off+it.sz))});
    var cv=artList(t,covr,function(a){return dataAtom(a.mime=='image/png'?14:13,a.data)});   // step127: covr は 1つにまとめる
    if(cv.length)list.push(atom('covr',cat8(cv)));
    var nIlst=atom('ilst',cat8(list)),ins,pos,cut,anc;
    if(ilst){ins=nIlst;pos=ilst.off;cut=ilst.sz;anc=[meta,udta,moov]}
    else{var hdlr=atom('hdlr',cat8([new Uint8Array(8),latin('mdirappl'),new Uint8Array(9)]));
      var nMeta=atom('meta',cat8([new Uint8Array(4),hdlr,nIlst]));
      if(meta){ins=nIlst;pos=meta.off+meta.sz;cut=0;anc=[meta,udta,moov]}
      else if(udta){ins=nMeta;pos=udta.off+udta.sz;cut=0;anc=[udta,moov]}
      else{ins=atom('udta',nMeta);pos=msz;cut=0;anc=[moov]}}
    var d=ins.length-cut,nb=cat8([b.subarray(0,pos),ins,b.subarray(pos+cut,msz)]);
    for(var i=0;i<anc.length;i++){var a=anc[i];
      if(a.hl==16){var s=a.sz+d;setBe4(nb,a.off+8,Math.floor(s/4294967296));setBe4(nb,a.off+12,s>>>0)}
      else{if(a.sz+d>=4294967296){tgMsg('moov が大きすぎます','err');return null}setBe4(nb,a.off,a.sz+d)}}
    var M=nb.length,fill;
    if(M==t.old)fill=new Uint8Array(0);
    else if(M+8<=t.old)fill=atom('free',new Uint8Array(t.old-M-8));
    else fill=atom('free',new Uint8Array(2040));
    var delta=after?M+fill.length-t.old:0;
    if(delta){var bad=false;
      (function fix(from,to){m4Kids(nb,from,to).forEach(function(a){
        if(a.type=='trak'||a.type=='mdia'||a.type=='minf'||a.type=='stbl'||a.type=='moov')fix(a.off+a.hl,a.off+a.sz);
        else if(a.type=='stco'){var n=be4(nb,a.off+a.hl+4);for(var j=0;j<n;j++){var q2=a.off+a.hl+8+4*j,v=be4(nb,q2)+delta;if(v>=4294967296)bad=true;setBe4(nb,q2,v>>>0)}}
        else if(a.type=='co64'){var n2=be4(nb,a.off+a.hl+4);for(var j2=0;j2<n2;j2++){var q3=a.off+a.hl+8+8*j2,v2=be4(nb,q3)*4294967296+be4(nb,q3+4)+delta;setBe4(nb,q3,Math.floor(v2/4294967296));setBe4(nb,q3+4,v2>>>0)}}})})(0,M);
      if(bad){tgMsg('曲が大きすぎて場所を直せません','err');return null}}
    return cat8([nb,fill])}}
// ---- step126: WAV・AIFF のタグ ----
// 本体は頭から順にチャンクを見て、最初に見つけた値を使う(LIST INFO・id3 チャンク・AIFF の NAME・AUTH)。
// 書くときは、音(data・SSND)より後ろに id3 チャンク(+ WAV は LIST INFO、AIFF は NAME・AUTH)をまとめて置き、
// 音より前のタグのチャンクは同じ大きさのまま JUNK に名前を変える(曲を写さずに、その場で書ける)。頭の大きさ(RIFF・FORM)も直す
function tgWav(t,be){var p=t.path,size=t.size,ch=[],pos=12,dataEnd=-1,guard=0;
  function rd4(b,o){return be?be4(b,o):le4(b,o)}
  function walk(){if(pos+8>size||guard++>200)return Promise.resolve();
    return getPart(p,pos,8).then(function(x){var b=x.b;if(b.length<8)return;
      var id=str4(b,0),cs=rd4(b,4),body=pos+8;
      if(!/^[\x20-\x7e]{4}$/.test(id))return;   // 壊れている: ここで終わり
      ch.push({id:id,pos:pos,cs:cs,body:body});
      if(id==(be?'SSND':'data')){if(cs==0||cs>size-body){t.why='音の大きさが決まっていないファイルなので、後ろにタグを足せません';return}dataEnd=body+cs+(cs&1)}
      var nx=body+cs+(cs&1);if(nx<=pos||cs>size-body)return;pos=nx;return walk()})}
  function isTag(c){return c.id=='id3 '||c.id=='ID3 '||(c.id=='LIST'&&c.info)||(be&&(c.id=='NAME'||c.id=='AUTH'))}
  return walk().then(function(){if(t.why)return;
    if(dataEnd<0){t.why=(be?'AIFF':'WAV')+' の音(チャンク)が見つかりません';return}
    // LIST が INFO か、タグの中身を読む(大きすぎるものは断る)
    var pr=Promise.resolve();
    ch.forEach(function(c){if(c.id=='LIST'||c.id=='id3 '||c.id=='ID3 '||(be&&(c.id=='NAME'||c.id=='AUTH'))){
      pr=pr.then(function(){if(c.cs>3000000){t.why='タグが大きすぎます(3MB まで)';return}
        return getPart(p,c.body,c.cs).then(function(x){c.b=x.b;if(c.id=='LIST')c.info=x.b.length>=4&&str4(x.b,0)=='INFO'})})}});
    return pr})
  .then(function(){if(t.why)return;
    var dec=new TextDecoder('utf-8'),got3=false,info=[],others=0;t.ver=4;t.total=0;
    ch.forEach(function(c){if(!isTag(c))return;var b=c.b;
      if(c.id=='id3 '||c.id=='ID3 '){
        if(b.length<10||b[0]!=73||b[1]!=68||b[2]!=51)return;
        if(b[3]<3||b[3]>4){t.why='古い形のタグ(ID3v2.'+b[3]+')なので直せません';return}
        if(b[5]&0x80){t.why='「非同期化」の付いたタグなので直せません';return}
        if(!got3){got3=true;t.ver=b[3];tgParse(t,b,b[5])}
        else{var t2={ver:b[3],frames:[],vals:{},lock:{}};tgParse(t2,b,b[5]);for(var k in t2.vals)if(!(k in t.vals))t.vals[k]=t2.vals[k]}}
      else if(c.id=='LIST'){var o=4;
        while(o+8<=b.length){var sid=str4(b,o),ss=le4(b,o+4);if(o+8+ss>b.length)ss=b.length-o-8;var raw=b.subarray(o+8,o+8+ss);
          var f=sid=='INAM'?'TIT2':sid=='IART'?'TPE1':sid=='IPRD'?'TALB':(sid=='ITRK'||sid=='IPRT'||sid=='TRCK')?'TRCK':null;
          if(f){if(!(f in t.vals)&&ss>0){var v=tgText(0,raw);if(v)t.vals[f]=f=='TRCK'?(''+(parseInt(v,10)||'')):v;if(!t.vals[f])delete t.vals[f]}}
          else{info.push(b.slice(o,o+8+ss+(ss&1)));others++}
          o+=8+ss+(ss&1)}}
      else{var f2=c.id=='NAME'?'TIT2':'TPE1';if(!(f2 in t.vals)){var v2=tgText(0,b);if(v2)t.vals[f2]=v2}}});
    if(t.why)return;
    // 音より後ろ: 最初のタグのチャンクから終わりまでを作り直す(間のほかのチャンクは中身のまま)
    var tail=ch.filter(function(c){return c.pos>=dataEnd}),ti=-1;
    tail.forEach(function(c,i){if(ti<0&&isTag(c))ti=i});
    var tailStart=ti>=0?tail[ti].pos:Math.max(pos,dataEnd>size?size:dataEnd);
    if(ti<0&&tail.length){var last=tail[tail.length-1];tailStart=Math.max(tailStart,last.body+last.cs+(last.cs&1))}
    if(tailStart>size)tailStart=size;
    var keep=ti>=0?tail.slice(ti).filter(function(c){return !isTag(c)&&!/^(JUNK|junk|PAD |FLLR|free)$/.test(c.id)}):[];
    var heads=ch.filter(function(c){return c.pos<dataEnd&&isTag(c)});
    t.wav={be:be,tailStart:tailStart,keep:keep,info:info,heads:heads,padByte:dataEnd>size&&tailStart==size};
    var nfr=t.frames.length;
    t.info=(be?'AIFF':'WAV')+(got3||info.length||Object.keys(t.vals).length?'':'。タグはありません。保存すると作ります')+
      (nfr+others?'。ほかの情報 '+(nfr+others)+' 個(絵など)はそのまま残します':'')+'。タグは曲の後ろにまとめて置きます';
    var keepRaw=[];   // 後ろのほかのチャンクは中身を読んでおく
    var pr2=Promise.resolve();
    keep.forEach(function(c){pr2=pr2.then(function(){var n=8+c.cs+(c.cs&1);if(n>3000000){t.why='曲の後ろのチャンクが大きすぎます';return}
      return getPart(p,c.pos,Math.min(n,size-c.pos)).then(function(x){var r=x.b;if(r.length<n){var z=new Uint8Array(n);z.set(r);r=z}keepRaw.push(r)})})});
    return pr2.then(function(){
      // 確かめる所の CRC(後ろ全部と、頭のタグの名前 4 バイト・大きさの頭 4 バイト)
      return getRange(p,tailStart,size-tailStart).then(function(tb){t.wav.tailCrc=crc32(tb);t.wav.keepRaw=keepRaw;
        return getPart(p,0,12).then(function(x){t.wav.hdr=x.b})})})
    .then(function(){t.build=function(){return tgWavBuild(t)};t.artOk=true})})}
function tgWavBuild(t){var w=t.wav,be=w.be,parts=[];
  function ck(id,body){var h=new Uint8Array(8);h.set(latin(id));if(be)setBe4(h,4,body.length);else setLe4(h,4,body.length);
    return body.length&1?cat8([h,body,new Uint8Array(1)]):cat8([h,body])}
  var t0=t.total;t.total=0;var id3=tgBuild(t);t.total=t0;   // 余白 2048 付きの ID3v2(同じ版。無ければ 2.4)
  var tl=[];if(w.padByte)tl.push(new Uint8Array(1));
  tl.push(ck(be?'ID3 ':'id3 ',id3));
  if(!be){var subs=[],tx=function(id,s){var u=u8(s),h=new Uint8Array(8);h.set(latin(id));setLe4(h,4,u.length+1);subs.push(cat8([h,u,new Uint8Array(1+((u.length+1)&1))]))};
    var v;if((v=$('tg_TIT2').value.trim()))tx('INAM',v);if((v=$('tg_TPE1').value.trim()))tx('IART',v);if((v=$('tg_TALB').value.trim()))tx('IPRD',v);
    var n=tgNum('TRCK');if(n)tx('ITRK',''+n.n);
    w.info.forEach(function(r){subs.push(r)});
    if(subs.length)tl.push(ck('LIST',cat8([latin('INFO')].concat(subs))))}
  else{var v3;if((v3=$('tg_TIT2').value.trim()))tl.push(ck('NAME',u8(v3)));if((v3=$('tg_TPE1').value.trim()))tl.push(ck('AUTH',u8(v3)))}
  w.keepRaw.forEach(function(r){tl.push(r)});
  var tail=cat8(tl),old=t.size-w.tailStart;
  if(tail.length<old){var d=old-tail.length;if(d<8)d+=8;tl.push(ck('JUNK',new Uint8Array(d-8)));tail=cat8(tl)}   // その場で書けるように埋める
  var newSize=w.tailStart+tail.length;
  // 頭の大きさ
  var hs=new Uint8Array(4);if(be)setBe4(hs,0,newSize-8);else setLe4(hs,0,newSize-8);
  parts.push({off:4,old:4,crc:crc32(w.hdr.subarray(4,8)),data:hs});
  // 音より前のタグは JUNK に
  w.heads.forEach(function(c){parts.push({off:c.pos,old:4,crc:crc32(latin(c.id)),data:latin('JUNK')})});
  parts.push({off:w.tailStart,old:old,crc:w.tailCrc,data:tail});
  return {parts:parts}}
// ---- step127: タグの絵 ----
// t.pics: 曲の中の絵 {type(絵の種類。3 = 表紙、-1 = 分からない), data, mime}。t.art: null(変えない)/{op:'set',data,mime,w,h}/{op:'del'}
var VCPIC={METADATA_BLOCK_PICTURE:1,COVERART:1};
var ART_MAX=480,artUrl=null;   // 縮めるときの長い辺(本体の全画面は 240 点)
function artKind(d){return d&&d.length>3&&d[0]==255&&d[1]==216&&d[2]==255?'jpeg':d&&d.length>3&&d[0]==137&&d[1]==80&&d[2]==78&&d[3]==71?'png':''}
// 本体が出す絵(表紙の JPEG・PNG、無ければ最初の JPEG・PNG)の番号。無ければ -1
function artPick(pics){var k=-1,best=0;pics.forEach(function(p,i){if(!artKind(p.data))return;var r=p.type==3?3:p.type<0?1:2;if(r>best){best=r;k=i}});return k}   // 古い COVERART(-1)は一番後
// 絵の生の形の並び raws(t.pics と同じ順)を t.art のとおりに。mk(a) が新しい絵の生の形を作る
function artList(t,raws,mk){var a=t.art;if(!a)return raws.slice();if(a.op=='del')return [];
  var o=raws.slice(),k=artPick(t.pics),n=mk(a);if(k>=0)o[k]=n;else o.unshift(n);return o}
function apicParse(d){var e=d[0],i=1;while(i<d.length&&d[i])i++;if(i+2>d.length)return null;var mime=String.fromCharCode.apply(null,d.subarray(1,i));i++;var type=d[i++];
  if(e==1||e==2){while(i+1<d.length&&(d[i]||d[i+1]))i+=2;i+=2}else{while(i<d.length&&d[i])i++;i++}
  if(i>d.length)return null;return {type:type,data:d.subarray(i),mime:mime}}
function flacPicParse(d){try{var o=0,type=be4(d,o),ml=be4(d,4);o=8;var mime=String.fromCharCode.apply(null,d.subarray(o,o+ml));o+=ml;var dl=be4(d,o);o+=4+dl;
  var w=be4(d,o),h=be4(d,o+4),len=be4(d,o+16);o+=20;if(o+len>d.length)return null;return {type:type,mime:mime,data:d.subarray(o,o+len),w:w,h:h}}catch(z){return null}}
function flacPicMake(a){var m=latin(a.mime),h=new Uint8Array(32+m.length),o=0;setBe4(h,0,3);setBe4(h,4,m.length);h.set(m,8);o=8+m.length;
  setBe4(h,o,0);setBe4(h,o+4,a.w||0);setBe4(h,o+8,a.h||0);setBe4(h,o+12,24);setBe4(h,o+16,0);setBe4(h,o+20,a.data.length);return cat8([h,a.data])}
function b64(d){var s='';for(var i=0;i<d.length;i+=24576)s+=btoa(String.fromCharCode.apply(null,d.subarray(i,i+24576)));return s}
function unb64(s){var x=atob(s.replace(/\s/g,'').replace(/-/g,'+').replace(/_/g,'/').replace(/=+$/,'')),d=new Uint8Array(x.length);for(var i=0;i<x.length;i++)d[i]=x.charCodeAt(i);return d}
// プログレッシブ JPEG か(本体の TJpgDec は読めない)
function artProg(d){var i=2;while(i+4<d.length){if(d[i]!=255)return false;var m=d[i+1];
    if(m==255){i++;continue}if(m==0xD8||m==1||(m>=0xD0&&m<=0xD7)){i+=2;continue}
    if(m==0xC2||m==0xC6||m==0xCA||m==0xCE)return true;if(m==0xDA||m==0xD9)return false;i+=2+((d[i+2]<<8)|d[i+3])}return false}
function artWarn(d){var w=[];if(d.length>1048576)w.push('1MB より大きいので本体では出ません');if(artKind(d)=='jpeg'&&artProg(d))w.push('プログレッシブ JPEG なので本体では出ません');return w.join('。')}
// 選んだ絵を入れる形に。ふつうは長い辺 ART_MAX までに縮めた JPEG(透明な所は黒)。小さなふつうの JPEG はそのまま
function artPrep(file,raw){return new Promise(function(ok,ng){var url=URL.createObjectURL(file),im=new Image();
  im.onerror=function(){URL.revokeObjectURL(url);ng(new Error('絵として読めません(JPEG か PNG を選んでください)'))};
  im.onload=function(){var w=im.naturalWidth,h=im.naturalHeight;
    file.arrayBuffer().then(function(buf){var d=new Uint8Array(buf),k=artKind(d);
      if(raw||(k=='jpeg'&&Math.max(w,h)<=ART_MAX&&d.length<=262144&&!artProg(d))){URL.revokeObjectURL(url);
        if(!k){ng(new Error('そのまま入れられるのは JPEG と PNG だけです'));return}ok({data:d,mime:'image/'+k,w:w,h:h});return}
      var s=Math.min(1,ART_MAX/Math.max(w,h)),cw=Math.max(1,Math.round(w*s)),ch=Math.max(1,Math.round(h*s)),c=document.createElement('canvas'),g;
      c.width=cw;c.height=ch;g=c.getContext('2d');g.fillStyle='#000';g.fillRect(0,0,cw,ch);g.imageSmoothingQuality='high';g.drawImage(im,0,0,cw,ch);URL.revokeObjectURL(url);
      c.toBlob(function(bl){if(!bl){ng(new Error('絵を作れませんでした'));return}bl.arrayBuffer().then(function(b2){ok({data:new Uint8Array(b2),mime:'image/jpeg',w:cw,h:ch})})},'image/jpeg',0.9)})};
  im.src=url})}
function tgArtRender(){var t=TG,box=$('tgart');box.hidden=!t||!t.artOk||!!t.why;if(box.hidden)return;
  var k=artPick(t.pics),n=t.pics.length,img=$('tgimg'),inf=$('tgartinfo'),a=t.art,show=null,txt,warn='';
  if(artUrl){URL.revokeObjectURL(artUrl);artUrl=null}
  function nm(d){return artKind(d)=='png'?'PNG':'JPEG'}
  if(a&&a.op=='set'){show=a;txt='新しい絵: '+nm(a.data)+' '+a.w+'×'+a.h+'、'+size(a.data.length)+(k>=0?'。保存すると今 本体に出る絵と入れ替えます':'。保存すると表紙として入れます')+(n>(k>=0?1:0)?'(ほかの絵 '+(n-(k>=0?1:0))+' 枚は残します)':'')}
  else if(a&&a.op=='del')txt='保存すると、曲の中の絵 '+n+' 枚を全部消します。本体は同じフォルダの cover.jpg などがあればそれを出します';
  else if(k>=0){show=t.pics[k];txt='本体に出る絵: '+nm(show.data)+'、'+size(show.data.length)+(show.type==3?'(表紙)':'')+(n>1?'。ほかに絵が '+(n-1)+' 枚あります':'')}
  else txt=n?'曲の中に絵が '+n+' 枚ありますが、本体で出せる形(JPEG・PNG)ではありません':'曲の中に絵はありません(本体は同じフォルダの cover.jpg なども探します)';
  if(show){warn=artWarn(show.data);artUrl=URL.createObjectURL(new Blob([show.data],{type:'image/'+artKind(show.data)}));img.hidden=false;
    img.onload=function(){if(!(a&&a.op=='set'))inf.textContent=txt.replace('、',' '+img.naturalWidth+'×'+img.naturalHeight+'、')+(warn?'。'+warn:'')};img.src=artUrl}
  else{img.onload=null;img.removeAttribute('src');img.hidden=true}
  inf.textContent=txt+(warn?'。'+warn:'');
  var del=$('tgartdel');del.disabled=!n&&!(a&&a.op=='set')||!!(a&&a.op=='del');del.textContent=a&&a.op=='set'&&!n?'選んだ絵をやめる':'絵を消す'}
$('tgartpick').onclick=function(){if(!TG)return;$('tgartfile').value='';$('tgartfile').click()};
$('tgartfile').onchange=function(){var f=this.files[0],t=TG;if(!f||!t)return;tgMsg('絵を読んでいます…');
  artPrep(f,$('tgartraw').checked).then(function(a){if(TG!==t)return;a.op='set';t.art=a;t.dirty=true;tgArtRender();tgMsg('まだ保存していません','dirty')})
  .catch(function(x){tgMsg(x.message,'err')})};
$('tgartdel').onclick=function(){var t=TG;if(!t)return;if(t.art&&t.art.op=='set'&&!t.pics.length)t.art=null;else t.art={op:'del'};t.dirty=true;tgArtRender();tgMsg('まだ保存していません','dirty')};
// ---- step124: 歌詞(.lrc) ----
var LY=null,lyLine=0,lyUrl=null;
var LYTT=/^\s*(\[\d+:\d+(?:[.:]\d+)?\])+/;   // 行の頭の時間
var lyB=Brow('ly',plIsAudio,'選ぶ',function(p){if(lyGuard())lyOpen(p)},function(n,names){return names[n.replace(/\.[^.]+$/,'').toLowerCase()+'.lrc']?'歌詞あり':''});
function lyMsg(t,c){var m=$('lymsg');m.textContent=t;m.className=c||''}
function lyGuard(){return !(LY&&LY.dirty)||confirm('歌詞はまだ保存していません。変更を捨てますか？')}
window.addEventListener('beforeunload',function(e){if((LY&&LY.dirty)||(TG&&TG.dirty)){e.preventDefault();e.returnValue=''}});
function lyAudioOff(){var a=$('lyaudio');a.pause();a.removeAttribute('src');a.load();a.hidden=true;$('lystampbar').hidden=true;if(lyUrl){URL.revokeObjectURL(lyUrl);lyUrl=null}}
function lyOpen(p){var dir=p.slice(0,p.lastIndexOf('/')+1),base=plBase(p).replace(/\.[^.]+$/,''),want=(base+'.lrc').toLowerCase();
  LY=null;lyAudioOff();$('lyed').hidden=false;$('lytitle').textContent=plBase(p);$('lytext').value='';$('lyinfo').textContent='';lyMsg('読んでいます…');
  return fetch('/api/list?path='+q(dir)).then(function(r){if(!r.ok)return r.text().then(function(t){throw new Error(t)});return r.json()}).then(function(j){
    var ln=null,srt=false;j.forEach(function(e){if(e.d)return;var l=e.n.toLowerCase();if(l==want)ln=e.n;if(l==base.toLowerCase()+'.srt')srt=true});
    var pr=ln?fetch('/api/dl?path='+q(dir+ln),{cache:'no-store'}).then(function(r){if(!r.ok)throw new Error('歌詞のファイルを読めません');return r.arrayBuffer()}):Promise.resolve(null);
    return pr.then(function(buf){var text='',note='';
      if(buf){try{text=new TextDecoder('utf-8',{fatal:true}).decode(buf)}catch(x){text=new TextDecoder('shift_jis').decode(buf);note='Shift_JIS で読みました。保存すると UTF-8 になります'}
        text=text.replace(/^﻿/,'').replace(/\r\n?/g,'\n')}
      LY={song:p,dir:dir,name:ln||base+'.lrc',has:!!ln,text0:text,dirty:false};$('lytext').value=text;
      $('lyinfo').textContent=(ln?'歌詞のファイル: '+ln:'歌詞のファイルはまだありません。保存すると '+LY.name+' を作ります')+(srt&&!ln?'。同じ名前の .srt(字幕)があります。.lrc を作ると、本体は .lrc の方を出します':'')+(note?'。'+note:'');
      $('lyrm').hidden=!ln;lyLine=0;lyShowCur();lyMsg('')})})
  .catch(function(x){lyMsg('読めませんでした: '+x.message,'err')})}
$('lytext').oninput=function(){if(!LY)return;LY.dirty=true;lyMsg('まだ保存していません','dirty');lyShowCur()};
$('lysave').onclick=function(){if(!LY)return;var t=$('lytext').value.replace(/\s+$/,'');
  if(!t){alert('空です。歌詞のファイルを消すときは「.lrc を消す」を押してください');return}
  if(!/^\s*\[\d+:\d+/m.test(t)&&!confirm('時間([分:秒.百分の一])の入った行がありません。このままでは本体に出ません。保存しますか？'))return;
  var b=this,me=LY;b.disabled=true;lyMsg('保存しています…');
  send('/api/up?dir='+q(me.dir),new File([t+'\n'],me.name,{type:'text/plain'}),$('lyprog'),function(){b.disabled=false;
    me.dirty=false;me.has=true;me.text0=$('lytext').value;$('lyrm').hidden=false;$('lyinfo').textContent='歌詞のファイル: '+me.name;
    lyMsg('保存しました。Wi-Fi モードを終わると、本体で出ます');if(lyB.dir==me.dir)lyB.go(me.dir);if(cur==me.dir)load(cur,true)},
    function(e){b.disabled=false;lyMsg('保存できませんでした: '+e,'err')})};
$('lyundo').onclick=function(){if(!LY)return;if(LY.dirty&&!confirm('保存していない変更を捨てますか？'))return;$('lytext').value=LY.text0;LY.dirty=false;lyLine=0;lyShowCur();lyMsg('')};
$('lyrm').onclick=function(){if(!LY||!LY.has)return;if(!confirm('歌詞のファイル「'+LY.name+'」を消しますか？'))return;var me=LY;
  post('/api/rm?path='+q(me.dir+me.name)).then(function(){me.has=false;$('lyrm').hidden=true;$('lyinfo').textContent='歌詞のファイルを消しました(画面の字は残っています。保存するとまた作ります)';me.dirty=true;lyB.go(lyB.dir);if(cur==me.dir)load(cur,true)})
  .catch(function(x){lyMsg('消せませんでした: '+x.message,'err')})};
// 時間を入れる行: 空の行と [ar:…] などの情報の行は飛ばす(時間だけの行は、歌詞を消す行として入れる)
function lyIsLine(l){return !/^\s*\[[a-zA-Z]+:/.test(l)&&(!!l.replace(LYTT,'').trim()||/^\s*\[\d/.test(l))}
function lyFind(ls,i,dir){for(;i>=0&&i<ls.length;i+=dir)if(lyIsLine(ls[i]))return i;return -1}
function lyTime(t){var cs=Math.max(0,Math.round(t*100)),m=Math.floor(cs/6000),s=cs%6000;return '['+(m<10?'0':'')+m+':'+(s<1000?'0':'')+(s/100).toFixed(2)+']'}
function lyShowCur(){var ls=$('lytext').value.split('\n'),i=lyFind(ls,lyLine,1);
  $('lycur').textContent=i<0?'最後の行まで入れました':'次の行('+(i+1)+'行目): '+(ls[i].replace(LYTT,'').trim()||'(空の行。歌詞を消す)');$('lystamp').disabled=i<0}
$('lyload').onclick=function(){if(!LY)return;var p=LY.song,b=this,x=new XMLHttpRequest();b.disabled=true;lyAudioOff();
  var ext=(p.match(/\.([^.]+)$/)||['',''])[1].toLowerCase(),MT={mp3:'audio/mpeg',m4a:'audio/mp4',ogg:'audio/ogg',opus:'audio/ogg',flac:'audio/flac',wav:'audio/wav',aif:'audio/aiff',aiff:'audio/aiff',aifc:'audio/aiff'};
  x.open('GET','/api/dl?path='+q(p));x.responseType='blob';
  x.onprogress=function(e){if(e.lengthComputable){$('lyprog').hidden=false;$('lyprog').value=e.loaded*100/e.total;lyMsg('曲を読み込んでいます… '+size(e.loaded)+' / '+size(e.total))}};
  x.onload=function(){$('lyprog').hidden=true;b.disabled=false;if(x.status!=200){lyMsg('曲を読めませんでした','err');return}
    lyUrl=URL.createObjectURL(new Blob([x.response],{type:MT[ext]||'audio/mpeg'}));var a=$('lyaudio');a.src=lyUrl;a.hidden=false;$('lystampbar').hidden=false;lyShowCur();
    lyMsg('鳴らして、次の行の歌い出しで「時間を入れる」を押してください')};
  x.onerror=function(){$('lyprog').hidden=true;b.disabled=false;lyMsg('曲を読めませんでした(通信が切れました)','err')};
  x.send();lyMsg('曲を読み込んでいます…')};
$('lyaudio').onerror=function(){if(lyUrl)lyMsg('この端末のブラウザでは、この形の曲を鳴らせません','err')};
$('lystamp').onclick=function(){if(!LY)return;var ta=$('lytext'),ls=ta.value.split('\n'),i=lyFind(ls,lyLine,1);if(i<0)return;
  var t=$('lyaudio').currentTime-(+$('lyofs').value||0);
  ls[i]=lyTime(t)+ls[i].replace(LYTT,'').replace(/^\s+/,'');ta.value=ls.join('\n');lyLine=i+1;LY.dirty=true;lyMsg('まだ保存していません','dirty');lyShowCur()};
$('lyback').onclick=function(){var ls=$('lytext').value.split('\n'),i=lyFind(ls,lyLine-1,-1);if(i<0)return;lyLine=i;
  var m=ls[i].match(/^\s*\[(\d+):(\d+(?:[.:]\d+)?)\]/),a=$('lyaudio');if(m&&lyUrl)a.currentTime=Math.max(0,(+m[1])*60+parseFloat(m[2].replace(':','.'))-3);lyShowCur()};
$('lytop').onclick=function(){lyLine=0;var a=$('lyaudio');if(lyUrl){a.currentTime=0}lyShowCur()};
// ---- step124: 電池の記録 ----
var BAT=null;
function batList(){var s=$('bfile');s.innerHTML='';$('binfo').textContent='読んでいます…';$('bnotes').innerHTML='';BAT=null;batDraw();
  fetch('/api/list?path='+q('/.batlog/')).then(function(r){return r.ok?r.json():[]}).catch(function(){return []}).then(function(j){
    j=j.filter(function(e){return !e.d&&/^bat_\d+\.csv$/i.test(e.n)}).sort(function(a,b){return b.n.localeCompare(a.n)});
    if(!j.length){$('binfo').textContent='記録はまだありません。本体の 設定 > 電池の記録 をオンにして電池で使うと、1分ごとに記録します';return}
    j.forEach(function(e,i){var o=document.createElement('option');o.value=e.n;o.textContent=e.n.replace(/\.csv$/i,'')+(i==0?'(いちばん新しい)':'')+'  '+size(e.s);s.appendChild(o)});
    batLoad(j[0].n)})}
function csvCells(l){var o=[],c='',qq=false;for(var i=0;i<l.length;i++){var ch=l[i];
  if(qq){if(ch=='"'){if(l[i+1]=='"'){c+='"';i++}else qq=false}else c+=ch}
  else if(ch=='"')qq=true;else if(ch==','){o.push(c);c=''}else c+=ch}
  o.push(c);return o}
// 列は音楽のプログラムの blogWrite と同じ: 経過(秒),経過(時:分),電圧(ならし mV),電圧(今 mV),残量(%),再生中,出力,BT接続,音量,画面の明るさ,メモ
function batParse(t){var ls=t.replace(/^﻿/,'').split(/\r?\n/),pts=[],notes=[];
  ls.slice(1).forEach(function(l){if(!l.trim())return;var c=csvCells(l),s=+c[0];if(!(s>=0)||c.length<6)return;
    var p={s:s,mv:+c[2],pct:+c[4],play:c[5]=='1',out:c[6]||'',bt:c[7]=='1',memo:(c[10]||'').trim()};pts.push(p);if(p.memo)notes.push(p)});
  return {pts:pts,notes:notes}}
function batLoad(n){$('binfo').textContent='読んでいます…';
  fetch('/api/dl?path='+q('/.batlog/'+n),{cache:'no-store'}).then(function(r){if(!r.ok)throw new Error(r.status);return r.text()}).then(function(t){BAT=batParse(t);batDraw();batInfo()})
  .catch(function(x){$('binfo').textContent='読めませんでした: '+x.message})}
function hm(s){s=Math.round(s);var h=Math.floor(s/3600),m=Math.floor(s%3600/60);return h+':'+(m<10?'0':'')+m}
var BCOL={v:'#1a73e8',p:'#e8710a',r:'rgba(52,168,83,.55)'};
function batDraw(){var cv=$('bcv');if($('t_bat').hidden)return;var w=cv.clientWidth||600,h=Math.max(220,Math.min(380,Math.round(w*0.55))),r=window.devicePixelRatio||1;
  cv.width=Math.round(w*r);cv.height=Math.round(h*r);cv.style.height=h+'px';
  var g=cv.getContext('2d'),cs=getComputedStyle(document.documentElement),fg=cs.getPropertyValue('--fg').trim(),sub=cs.getPropertyValue('--sub').trim(),ln=cs.getPropertyValue('--line').trim();
  g.setTransform(r,0,0,r,0,0);g.clearRect(0,0,w,h);g.font='12px system-ui,sans-serif';g.textBaseline='middle';
  var P=BAT?BAT.pts:[];if(P.length<2){g.fillStyle=sub;g.fillText(BAT?'点が足りません(2つ以上要ります)':'',8,20);return}
  var L=46,R=w-38,T=10,B=h-44,t0=P[0].s,t1=Math.max(P[P.length-1].s,t0+60);
  var vs=P.map(function(p){return p.mv/1000}).filter(function(v){return v>2}),vmin=Math.floor((Math.min.apply(null,vs)-0.05)*10)/10,vmax=Math.ceil((Math.max.apply(null,vs)+0.05)*10)/10;
  if(!vs.length){vmin=3;vmax=4.3}if(vmax-vmin<0.4){var mid=(vmax+vmin)/2;vmin=Math.floor((mid-0.2)*10)/10;vmax=vmin+0.4}
  function X(s){return L+(s-t0)/(t1-t0)*(R-L)}function YV(v){return B-(v-vmin)/(vmax-vmin)*(B-T)}function YP(p){return B-p/100*(B-T)}
  g.strokeStyle=ln;g.lineWidth=1;g.fillStyle=sub;
  var vst=(vmax-vmin)>0.8?0.2:0.1;for(var v=vmin;v<=vmax+1e-6;v+=vst){var y=Math.round(YV(v))+0.5;g.beginPath();g.moveTo(L,y);g.lineTo(R,y);g.stroke();g.textAlign='right';g.fillText(v.toFixed(1)+'V',L-4,y)}
  g.textAlign='left';[0,25,50,75,100].forEach(function(p){g.fillText(p+'%',R+4,YP(p))});
  var span=(t1-t0)/60,st=[5,10,15,30,60,120,180,240,360,480,720].filter(function(m){return span/m<=7})[0]||1440;
  g.textAlign='center';for(var m=0;m<=span+1e-6;m+=st){var x=Math.round(X(t0+m*60))+0.5;g.beginPath();g.moveTo(x,T);g.lineTo(x,B);g.stroke();g.fillText(hm(m*60),x,B+30)}
  g.fillStyle=BCOL.r;for(var i=0;i+1<P.length;i++)if(P[i].play&&P[i+1].s-P[i].s<=180)g.fillRect(X(P[i].s),B+8,Math.max(1,X(P[i+1].s)-X(P[i].s)),8);
  g.strokeStyle=sub;g.setLineDash([3,3]);BAT.notes.forEach(function(n){var x=Math.round(X(n.s))+0.5;g.beginPath();g.moveTo(x,T);g.lineTo(x,B);g.stroke()});g.setLineDash([]);
  function plot(on,col,get){if(!on)return;g.strokeStyle=col;g.lineWidth=2;g.beginPath();var pen=false;
    P.forEach(function(p,i){var y=get(p);if(y===null||(i&&p.s-P[i-1].s>180)){pen=false;if(y===null)return}
      if(pen)g.lineTo(X(p.s),y);else{g.moveTo(X(p.s),y);pen=true}});g.stroke()}
  plot($('bshowp').checked,BCOL.p,function(p){return p.pct>=0&&p.pct<=100?YP(p.pct):null});
  plot($('bshowv').checked,BCOL.v,function(p){return p.mv>2000?YV(p.mv/1000):null})}
function batInfo(){var P=BAT.pts,ul=$('bnotes');ul.innerHTML='';
  if(!P.length){$('binfo').textContent='このファイルには記録がありません';return}
  var a=P[0],z=P[P.length-1],d=z.s-a.s,play=0;for(var i=0;i+1<P.length;i++)if(P[i].play&&P[i+1].s-P[i].s<=180)play+=P[i+1].s-P[i].s;
  var t='記録 '+hm(d)+'(うち再生 '+hm(play)+')。電圧 '+(a.mv/1000).toFixed(2)+'V → '+(z.mv/1000).toFixed(2)+'V、残量 '+a.pct+'% → '+z.pct+'%';
  var used=a.pct-z.pct;if(d>=1800&&used>=3){var rate=used/(d/3600);t+='。1時間に 約'+rate.toFixed(1)+'% 減りました(この使い方なら 満充電から 約'+(100/rate).toFixed(1)+'時間)'}
  $('binfo').textContent=t;
  if(!BAT.notes.length){var e=document.createElement('li');e.textContent='メモはありません';ul.appendChild(e)}
  BAT.notes.forEach(function(n){var li=document.createElement('li'),s=document.createElement('span');s.className='s';s.textContent=hm(n.s-a.s);
    var x=document.createElement('span');x.className='n';x.textContent=n.memo;li.appendChild(s);li.appendChild(x);ul.appendChild(li)})}
$('bfile').onchange=function(){batLoad(this.value)};
$('breload').onclick=batList;
$('bshowv').onchange=$('bshowp').onchange=batDraw;
$('bcolv').style.background=BCOL.v;$('bcolp').style.background=BCOL.p;$('bcolr').style.background=BCOL.r;
window.addEventListener('resize',function(){if(BAT)batDraw()});
// ---- step168: BT の記録 ----
var LOGT='';
function lmsg(t,c){var m=$('lmsg');m.className=c||'';m.textContent=t}
function logList(){var s=$('lfile');s.innerHTML='';LOGT='';logShow();lmsg('読んでいます…');
  fetch('/api/list?path='+q('/.btlog/')).then(function(r){return r.ok?r.json():[]}).catch(function(){return []}).then(function(j){
    j=j.filter(function(e){return !e.d&&/^bt_\d+\.txt$/i.test(e.n)}).sort(function(a,b){return b.n.localeCompare(a.n)});
    if(!j.length){lmsg('記録はまだありません。本体の 設定 > Bluetooth > BT の記録 をオンにして使うと、記録します');return}
    j.forEach(function(e,i){var o=document.createElement('option');o.value=e.n;o.textContent=e.n.replace(/\.txt$/i,'')+(i==0?'(いちばん新しい)':'')+'  '+size(e.s);s.appendChild(o)});
    logLoad(j[0].n)})}
function logLoad(n){lmsg('読んでいます…');
  fetch('/api/dl?path='+q('/.btlog/'+n),{cache:'no-store'}).then(function(r){if(!r.ok)throw new Error(r.status);return r.text()}).then(function(t){LOGT=t.replace(/^\uFEFF/,'');lmsg('');logShow()})
  .catch(function(x){lmsg('読めませんでした: '+x.message)})}
// 同じ機器は同じ番号になる(記録では、機器の名前だけを「」で囲んでいる)
function logMask(t){var A={},N={},a=0,n=0;
  return t.replace(/([0-9A-F]{2}:){5}[0-9A-F]{2}/gi,function(m){m=m.toUpperCase();if(!A[m])A[m]='機器'+(++a);return A[m]})
    .replace(/「(.+)」/g,function(_,m){if(!N['_'+m])N['_'+m]='名前'+(++n);return '「'+N['_'+m]+'」'})}
function logShow(){$('ltext').value=$('lmask').checked?logMask(LOGT):LOGT;$('ltext').scrollTop=$('ltext').scrollHeight}
$('lfile').onchange=function(){logLoad(this.value)};
$('lreload').onclick=logList;
$('lmask').onchange=logShow;
// http のページでは navigator.clipboard が使えないので、選んでコピーする
$('lcopy').onclick=function(){var x=$('ltext');if(!x.value)return;x.focus();x.select();x.setSelectionRange(0,x.value.length);var ok=false;try{ok=document.execCommand('copy')}catch(e){}
  lmsg(ok?'コピーしました':'コピーできませんでした。字を長押しして「全て選択」→「コピー」を使ってください',ok?'':'err')};
$('lrm').onclick=function(){var n=$('lfile').value;if(!n||!confirm(n+' を消しますか？'))return;post('/api/rm?path='+q('/.btlog/'+n)).then(logList).catch(function(x){lmsg('消せませんでした: '+x.message)})};
info();clockSync();load('/');home();net();sload();plList();
var tab0='files';try{tab0=sessionStorage.getItem('tab')||'files'}catch(x){}
tab(tab0);
</script></body></html>
)HTML";
