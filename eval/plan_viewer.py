"""DEV/TEST ONLY: write a self-contained interactive 3D page (three.js) showing a plan next to the TRUTH.
Open the .html in a browser (needs internet once to load three.js). Drag = orbit, scroll = zoom,
right-drag = pan. Checkboxes switch layers on/off. The true object is drawn ONLY here (eval/)."""
import json
import numpy as np

COLORS = {"floor": "#3b7dd8", "crane": "#f28e2b", "none": "#d62728", "": "#9e9e9e"}


def write(path, title, truth_mesh, plan, report_lines):
    m = truth_mesh.simplify_quadric_decimation(min(len(truth_mesh.triangles), 30000))   # keep the page light
    V = np.asarray(m.vertices).round(3); F = np.asarray(m.triangles)
    data = {
        "title": title,
        "truth": {"v": V.ravel().tolist(), "f": F.ravel().tolist()},
        "lidar": np.asarray(plan["lidar_pts"])[::max(1, len(plan["lidar_pts"]) // 60000)].round(2).ravel().tolist(),
        "patches": {k: plan["P"][plan["patch_robot"] == k].round(2).ravel().tolist() for k in COLORS},
        "cams": {k: plan["cams"][plan["robot"] == k].round(2).ravel().tolist() for k in ("floor", "crane", "none")},
        "bases": plan["robot_pose"][plan["robot"] == "floor"][:, :2].round(2).ravel().tolist(),
        "frames": plan["robot_pose"][plan["robot"] == "crane"].round(2).ravel().tolist(),
        "report": report_lines,
    }
    html = PAGE.replace("__DATA__", json.dumps(data)).replace("__TITLE__", title)
    open(path, "w").write(html)


PAGE = r"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>body{margin:0;font-family:Helvetica,Arial,sans-serif;overflow:hidden}#ui{position:absolute;top:10px;left:10px;background:#fffffff0;
padding:10px 14px;border-radius:8px;font-size:13px;max-width:430px;box-shadow:0 2px 8px #0003}#ui h3{margin:0 0 6px}
#ui label{display:block;margin:2px 0}.sw{display:inline-block;width:12px;height:12px;margin-right:6px;vertical-align:-1px;border-radius:2px}
pre{font-size:11px;white-space:pre-wrap;margin:8px 0 0;max-height:260px;overflow:auto}</style>
<script type="importmap">{"imports":{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
"three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script></head><body><div id="ui"></div>
<script type="module">
import * as THREE from 'three'; import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const D=__DATA__;
const r=new THREE.WebGLRenderer({antialias:true}); r.setSize(innerWidth,innerHeight); r.setClearColor(0xf4f4f4); document.body.appendChild(r.domElement);
const sc=new THREE.Scene(); const cam=new THREE.PerspectiveCamera(45,innerWidth/innerHeight,0.1,1000); cam.up.set(0,0,1); cam.position.set(-70,-80,60);
const ctl=new OrbitControls(cam,r.domElement); ctl.target.set(0,0,5); ctl.update();
sc.add(new THREE.AmbientLight(0xffffff,0.6)); const dl=new THREE.DirectionalLight(0xffffff,0.9); dl.position.set(30,-40,80); sc.add(dl);
const layers={};
function add(name,obj,on=true){layers[name]=obj; obj.visible=on; sc.add(obj);}
function pts(a,color,size){const g=new THREE.BufferGeometry(); g.setAttribute('position',new THREE.Float32BufferAttribute(a,3));
  return new THREE.Points(g,new THREE.PointsMaterial({color,size,sizeAttenuation:true}));}
function box(x0,y0,z0,x1,y1,z1,color,op){const g=new THREE.BoxGeometry(x1-x0,y1-y0,z1-z0); const m=new THREE.Mesh(g,new THREE.MeshBasicMaterial({color,transparent:true,opacity:op,depthWrite:false}));
  m.position.set((x0+x1)/2,(y0+y1)/2,(z0+z1)/2); return m;}
// hangar (simplified): floor, walls outline, 6 m and 12 m galleries, stair tower, crane bridge at home
const H=new THREE.Group(); H.add(box(-40,-36,-0.05,40,36,0,0xdddddd,1));
const e=new THREE.EdgesGeometry(new THREE.BoxGeometry(80,72,31)); const w=new THREE.LineSegments(e,new THREE.LineBasicMaterial({color:0x888888})); w.position.set(0,0,15.5); H.add(w);
for(const z of [6,12]){H.add(box(-40,30,z-0.3,40,36,z,0x999999,.25));H.add(box(-40,-36,z-0.3,40,-30,z,0x999999,.25));H.add(box(-40,-30,z-0.3,-35.5,30,z,0x999999,.25));H.add(box(35.5,-30,z-0.3,40,30,z,0x999999,.25));}
H.add(box(35.6,25,0,40,35,13,0x8b5a2b,.4)); H.add(box(-13.4,-35.4,19.5,-10.6,35.4,23.4,0x7a4b00,.35));
add('Hangar (simplified)',H);
// truth
const tg=new THREE.BufferGeometry(); tg.setAttribute('position',new THREE.Float32BufferAttribute(D.truth.v,3)); tg.setIndex(D.truth.f); tg.computeVertexNormals();
add('TRUE object (test only)',new THREE.Mesh(tg,new THREE.MeshLambertMaterial({color:0xbbbbbb,transparent:true,opacity:0.35,side:THREE.DoubleSide,depthWrite:false})));
add('Lidar points (what autonomy saw)',pts(D.lidar,0x333333,0.08),false);
const PC={floor:0x3b7dd8,crane:0xf28e2b,none:0xd62728,'':0x9e9e9e};
const PN={floor:'Surface: floor robot scans it',crane:'Surface: crane head scans it',none:'Surface: planned view UNREACHABLE','':'Surface: no view assigned (or not in sample)'};
for(const k in PN) add(PN[k],pts(D.patches[k],PC[k],0.22));
add('Camera positions: floor robot',pts(D.cams.floor,0x0b2e66,0.25),false);
add('Camera positions: crane head',pts(D.cams.crane,0x8a3c00,0.25),false);
add('Camera positions: unreachable',pts(D.cams.none,0xd62728,0.35),false);
const bz=[]; for(let i=0;i<D.bases.length;i+=2) bz.push(D.bases[i],D.bases[i+1],0.05); add('Floor robot base spots',pts(bz,0x0b2e66,0.5),false);
add('Crane head frame spots',pts(D.frames,0x8a3c00,0.45),false);
const ui=document.getElementById('ui'); ui.innerHTML='<h3>'+D.title+'</h3>';
for(const k in layers){const c=layers[k].material?('#'+layers[k].material.color.getHexString()):'#888';
  const l=document.createElement('label'); l.innerHTML=`<input type=checkbox ${layers[k].visible?'checked':''}> <span class=sw style="background:${c}"></span>${k}`;
  l.querySelector('input').onchange=ev=>{layers[k].visible=ev.target.checked}; ui.appendChild(l);}
const pre=document.createElement('pre'); pre.textContent=D.report.join('\n'); ui.appendChild(pre);
addEventListener('resize',()=>{cam.aspect=innerWidth/innerHeight; cam.updateProjectionMatrix(); r.setSize(innerWidth,innerHeight);});
(function loop(){requestAnimationFrame(loop); r.render(sc,cam);})();
</script></body></html>"""
