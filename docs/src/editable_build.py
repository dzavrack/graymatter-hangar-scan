# Builds the editable typewriter version of the BOM and write-up from writeup.html
import re
src=open('/home/claude/scope/writeup.html').read()
body=re.search(r'<body[^>]*>(.*)</body>',src,re.S).group(1)
memo='''<header class="memo">
<h1 class="title">Hangar Scan Challenge: bill of materials</h1>
<dl><dt>FROM:</dt><dd>David Zavracky</dd>
<dt>FOR:</dt><dd>GrayMatter Robotics, Forward Deployed Engineer take-home</dd>
<dt>DATE:</dt><dd>Saturday, December 5, 2026</dd>
<dt>RE:</dt><dd>Hangar Scan Challenge: bill of materials and system write-up</dd></dl>
</header>'''
body=re.sub(r'<header id="title-block-header">.*?</header>',memo,body,flags=re.S)
body=re.sub(r'(<table)',r'<div class="scroll">\1',body)
body=body.replace('</table>','</table></div>')
# the BOM table gets its own class (8 columns)
body=body.replace('<div class="scroll"><table','<div class="scroll"><table class="t"',)
first=body.index('<table class="t"'); body=body[:first]+'<table class="t bom"'+body[first+len('<table class="t"'):]

page='''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Hangar Scan BOM and Write-up</title>
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Courier+Prime:ital,wght@0,400;0,700;1,400;1,700&family=Special+Elite&display=swap" rel="stylesheet">
<style>
/* VOICE: a typed engineering memo, black ink on white paper, no colour.
   IDEA: a sheet straight out of a typewriter; dashed typed rules, underlined subheads.
   PICTURE: the BOM table and the architecture diagram, in black and white.
   COLOUR and TYPE: white paper, near-black ink; Special Elite for headings, Courier Prime for text.
   LAYOUT: one US Letter landscape sheet per printed page; on screen a centred paper sheet. */
:root{color-scheme:light;--paper:#fff;--ink:#141414;--soft:#555;--desk:#e9e9e6}
:root[data-theme=dark]{--desk:#1b1b1b}
*{box-sizing:border-box;min-width:0}
html{scroll-padding-top:72px}
body{margin:0;background:var(--desk);color:var(--ink);font:15px/1.5 "Courier Prime","Courier New",Courier,monospace;overflow-x:clip}
@media (prefers-reduced-motion:reduce){*,*::before,*::after{animation:none!important;transition:none!important}}

/* toolbar (not printed) */
.bar{position:sticky;top:0;z-index:5;display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:center;padding:10px 12px;background:var(--desk);border-bottom:1px dashed #888}
.bar button{font:inherit;font-size:14px;min-height:44px;padding:0 14px;background:#fff;color:#141414;border:1.5px solid #141414;border-radius:0;cursor:pointer}
.bar button:hover{background:#141414;color:#fff}
.bar button:focus-visible{outline:3px solid #141414;outline-offset:2px}
.bar .st{font-size:13px;color:#666;min-width:12em;text-align:center}
:root[data-theme=dark] .bar .st{color:#aaa}
.note{display:none;max-width:11in;margin:10px auto 0;padding:10px 14px;background:#fff;border:1.5px dashed #141414;font-size:14px}
.note.on{display:block}

/* the sheet */
.sheet{max-width:11in;margin:18px auto 40px;background:var(--paper);color:var(--ink);padding:.55in .6in;box-shadow:0 1px 2px rgba(0,0,0,.15),0 8px 30px rgba(0,0,0,.12)}
.sheet:focus{outline:none}
.sheet [contenteditable]:focus,.sheet:focus-within{caret-color:#000}
h1,h2{font-family:"Special Elite","Courier New",monospace;font-weight:400;color:#000;line-height:1.15}
h1{font-size:24px;text-transform:uppercase;letter-spacing:.04em;margin:26px 0 10px;padding-bottom:6px;border-bottom:2px dashed #000}
h1.title{font-size:34px;border:0;margin:0 0 12px;padding:0;text-wrap:balance}
h2{font-size:19px;margin:20px 0 6px;text-decoration:underline;text-underline-offset:4px;text-decoration-thickness:1.5px}
p{margin:0 0 9px}
strong{font-weight:700}
.memo dl{display:grid;grid-template-columns:6.5em 1fr;margin:0 0 16px;padding-bottom:12px;border-bottom:4px double #000}
.memo dt{font-weight:700}.memo dd{margin:0}

/* key numbers */
.kpis{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:10px;margin:12px 0 16px}
.kpis div{border:1.5px dashed #000;padding:8px 10px}
.kpis span{display:block;font-size:12px;text-transform:uppercase;color:var(--soft)}
.kpis b{display:block;font-size:19px;line-height:1.2;margin-top:3px}
@media (max-width:760px){.kpis{grid-template-columns:repeat(2,minmax(0,1fr))}.sheet{padding:22px 16px;margin:10px 6px 30px}.bar{position:static}.bar button{flex:1 1 40%}h1.title{font-size:26px}}

/* tables: solid frame, dotted typed lines inside */
.scroll{overflow-x:auto;margin:6px 0 14px}
table{border-collapse:collapse;width:100%;font-size:12.5px;line-height:1.35;border:1.5px solid #000}
.bom{min-width:900px}
.bom col:nth-child(1){width:9%!important}.bom col:nth-child(2){width:15%!important}.bom col:nth-child(3){width:4%!important}.bom col:nth-child(4){width:11%!important}.bom col:nth-child(5){width:8%!important}.bom col:nth-child(6){width:8%!important}.bom col:nth-child(7){width:10%!important}.bom col:nth-child(8){width:35%!important}
th,td{border:1px dotted #000;padding:4px 6px;vertical-align:top;text-align:left}
thead th{font-weight:700;text-transform:uppercase;border-bottom:4px double #000;background:none}
td small{color:var(--soft);font-size:11px;white-space:nowrap}
td:nth-child(n)[style*="right"],th[style*="right"]{text-align:right}
.bom td:nth-child(3),.bom td:nth-child(5){text-align:right;white-space:nowrap}
.bom tr.grp td{border-top:1.5px solid #000;background:#e4e4e4;-webkit-print-color-adjust:exact;print-color-adjust:exact}
.bom tr.tot td{border-top:4px double #000}
.bom tr.sub td{background:#f3f3f3;-webkit-print-color-adjust:exact;print-color-adjust:exact}
img{display:block;max-width:100%;margin:10px auto 14px;filter:none}
ul{margin:4px 0 10px;padding-left:1.6em;list-style:none}
ul li{position:relative;margin-bottom:4px}
ul li::before{content:"-";position:absolute;left:-1.2em}
code{font-family:inherit;overflow-wrap:anywhere}
.foot{display:none}

/* print: US Letter landscape, same breaks as the PDF */
@page{size:letter landscape;margin:.45in .5in .55in}
@media print{
  body{background:#fff;font-size:9.6pt}
  .bar,.note{display:none!important}
  .sheet{box-shadow:none;margin:0;padding:0;max-width:none}
  h1.title{font-size:22pt} h1{font-size:15pt} h2{font-size:12pt}
  table{font-size:8pt} td small{font-size:7pt} .kpis b{font-size:13pt} .kpis span{font-size:7.5pt}
  .scroll{overflow:visible} .bom{min-width:0}
  thead{display:table-header-group} tr{break-inside:avoid}
  h1,h2{break-after:avoid}
  #assumptions-and-exclusions,#system-write-up{break-before:page}
  img{max-height:4.4in;width:auto}
}
</style></head><body>
<div class="bar" role="toolbar" aria-label="Document tools">
<button id="pdf" type="button">Print or save as PDF</button>
<button id="dl" type="button">Download edited copy</button>
<button id="rs" type="button">Undo all my edits</button>
<span class="st" id="st" aria-live="polite">Click any text to edit it</span>
</div>
<div class="note" id="note">This online copy can be edited, but this viewer blocks printing and downloads. To make a PDF, open <b>BOM and System Write-up (editable).html</b> in your project's docs folder, make the same edits there, and press Cmd+P.</div>
<article class="sheet" id="doc" contenteditable="true" spellcheck="true">
'''+body+'''
</article>
<script>
{
const doc=document.getElementById('doc'),st=document.getElementById('st'),note=document.getElementById('note');
const KEY='hangar-writeup-v4:'+location.pathname;
const framed=(()=>{try{return window.self!==window.top}catch(e){return true}})();
// mark section rows and the total row in the BOM so they get their typed rules
const mark=()=>{for(const tr of doc.querySelectorAll('.bom tbody tr')){const t=(tr.cells[0]?.textContent||'').trim();
  tr.classList.toggle('grp',t.length>2&&t===t.toUpperCase()&&/[A-Z]/.test(t));tr.classList.toggle('tot',t==='Total');tr.classList.toggle('sub',t.startsWith('Subtotal'));}};
const original=doc.innerHTML;
try{const s=localStorage.getItem(KEY);if(s){doc.innerHTML=s;st.textContent='Your earlier edits are back'}}catch(e){}
mark();
let tm;
doc.addEventListener('input',()=>{clearTimeout(tm);st.textContent='Editing…';tm=setTimeout(()=>{
  try{localStorage.setItem(KEY,doc.innerHTML);st.textContent='Edits saved in this browser'}catch(e){st.textContent='Edits not saved (browser storage off)'}},500)});
document.getElementById('rs').addEventListener('click',()=>{
  if(st.dataset.arm!=='1'){st.dataset.arm='1';st.textContent='Click again to undo all edits';setTimeout(()=>{if(st.dataset.arm==='1'){st.dataset.arm='';st.textContent='Click any text to edit it'}},4000);return}
  st.dataset.arm='';doc.innerHTML=original;mark();try{localStorage.removeItem(KEY)}catch(e){};st.textContent='Back to the original'});
document.getElementById('pdf').addEventListener('click',()=>{if(framed){note.classList.add('on');return}window.print()});
document.getElementById('dl').addEventListener('click',()=>{
  if(framed){note.classList.add('on');return}
  const clone=document.documentElement.cloneNode(true);
  clone.querySelector('#doc').innerHTML=doc.innerHTML;
  const html='<!DOCTYPE html>\\n'+clone.outerHTML;
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([html],{type:'text/html'}));
  a.download='BOM and System Write-up (edited).html';document.body.appendChild(a);a.click();a.remove();
  st.textContent='Edited copy downloaded'});
}
</script>
</body></html>'''
open('/tmp/ed/index.html','w').write(page)
print(len(page))
