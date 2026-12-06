#!/usr/bin/env python
"""Write a self-contained 3D replay page for a scenario-runner folder.

    python -m evader_py.host.scenario.scenario_replay_page ../sim/results/analysis/analysis_slalom_<stamp>

The page has no external scripts, so it opens offline. It shows the truth
car and the filter's estimate with its 2-sigma position ellipse, the quad
plant and the commanded velocity, the viewing setpoint, the reported camera
and its footprint, the camera image with measured and predicted LEDs, and
the NEES and NIS traces against the 95% band. The plant comes from the
harness label file and the command from ``user/commands.jsonl``. The NEES
and NIS traces are the filter summary. The page is an offline view.
``run.json`` may carry ``replay_labels`` and ``camera_px``; without them the
page keeps the scenario-runner wording and the bore camera.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import sys
from pathlib import Path

from evader_py.estimation.example_coefficients import bore_camera

log = logging.getLogger(__name__)


def _r(x: float | int | list | None, digits: int = 4) -> float | int | list | None:
    if x is None:
        return None
    if isinstance(x, list):
        return [_r(v, digits) for v in x]
    if isinstance(x, float):
        return None if not math.isfinite(x) else round(x, digits)
    return x


def _load(folder: str) -> dict:
    seeds = []
    root = Path(folder)
    for seed_dir in sorted(root.glob("seed_*")):
        with (seed_dir / "filter" / "estimates.jsonl").open() as f:
            est = [json.loads(line) for line in f]
        with (seed_dir / "harness" / "truth.jsonl").open() as f:
            tru = [json.loads(line) for line in f]
        with (seed_dir / "joined.jsonl").open() as f:
            joined = [json.loads(line) for line in f]
        user_path = seed_dir / "user" / "commands.jsonl"
        if not user_path.exists() or "quad_rotation" not in tru[0]:
            raise ValueError(f"{seed_dir} has no quad plant record; re-run the scenario")
        with user_path.open() as f:
            user = [json.loads(line) for line in f]
        if not (len(est) == len(tru) == len(joined) == len(user)):
            raise ValueError(f"{seed_dir} filter, label, and user records differ in length")
        names = est[0]["names"]
        tnames = tru[0]["names"]
        ti = [tnames.index(n) for n in names]
        steps = []
        for e, t, j, u in zip(est, tru, joined, user, strict=False):
            ix, iy = names.index("X"), names.index("Y")
            cov = e["covariance"]
            steps.append(
                {
                    "t": _r(e["t"], 3),
                    "truth": _r([t["state"][i] for i in ti]),
                    "mean": _r(e["mean"]),
                    "pxy": _r([cov[ix][ix], cov[ix][iy], cov[iy][iy]], 8),
                    "cam": _r(e["camera_position"], 3),
                    "rot": _r(e["camera_rotation"], 5),
                    "meas": _r(e["measured_px"], 1),
                    "pred": _r(e.get("predicted_px"), 1),
                    "pairs": e["pairs"],
                    "src": t["centroid_led"],
                    "pled": e.get("predicted_led"),
                    "nees": _r(j["nees"], 3),
                    "nis": _r(j["nis"], 3),
                    "nisdof": j["nis_dof"],
                    "wrong": j["wrong_pairs"],
                    "cmd": _r(e["command"], 3),
                    "plant": _r(t["quad_position"], 3),
                    "prot": _r(t["quad_rotation"], 5),
                    "tilt": _r(t["quad_tilt_rad"], 4),
                    "qcmd": _r(u["quad_command"], 3),
                    "setpoint": _r(u["setpoint"], 3),
                    "reported": _r(u["reported_position"], 3),
                    "started": bool(e.get("started", False)),
                }
            )
        seeds.append({"name": seed_dir.name, "names": names, "steps": steps})
    with (root / "consistency.json").open() as f:
        summary = json.load(f)
    with (root / "run.json").open() as f:
        manifest = json.load(f)
    g = bore_camera()
    quad_user = next(c["detail"] for c in manifest["control_intervals"] if c["vehicle"] == "quad")
    recorded = manifest.get("camera_px")
    camera = recorded or {"w": g.width, "h": g.height, "f": g.f_px, "cx": g.cx, "cy": g.cy}
    labels = manifest.get("replay_labels") or {
        "model": "ideal model (example parameters)",
        "quad": "Quad plant, command, setpoint",
        "pair": "wrong",
        "pairs": "wrong pairs",
    }
    return {
        "run": {k: manifest[k] for k in ("run_id", "source", "profile", "verdict_policy")},
        "quad_user": quad_user,
        "labels": labels,
        "config": manifest["config"],
        "camera": camera,
        "summary": {
            "nees": {
                k: _r(summary["nees"][k])
                for k in ("per_dof", "band_low_per_dof", "band_high_per_dof")
            },
            "nis": {
                k: _r(summary["nis"][k])
                for k in ("per_dof", "band_low_per_dof", "band_high_per_dof")
            },
            "runs": summary["runs"],
        },
        "seeds": seeds,
    }


def write_replay(folder: str, out: str | None = None) -> str:
    """Load one scenario folder and write its replay page."""
    data = _load(folder)
    out = out or str(Path(folder) / "replay.html")
    Path(out).write_text(_PAGE.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
    return out


def main() -> None:
    """Write replay.html for a scenario-runner folder."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    parser = argparse.ArgumentParser(description="Write replay.html for a scenario-runner folder")
    parser.add_argument("folder")
    parser.add_argument("--out")
    a = parser.parse_args()
    log.info("wrote %s", write_replay(a.folder, a.out))


_PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Car filter replay</title>
<style>
:root{--bg:#f7f7f5;--panel:#ffffff;--ink:#1d1d1b;--muted:#6b6b66;--rule:#d9d8d3;--grid:#e4e3de;
--truth:#2f7d4f;--est:#c4621a;--quad:#3b5bab;--band:rgba(59,91,171,.14);--bad:#b3261e}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#161615;--panel:#1f1f1d;--ink:#ecebe6;--muted:#9a9993;
--rule:#3a3936;--grid:#2c2b29;--truth:#5cc488;--est:#f0954d;--quad:#8aa6f0;--band:rgba(138,166,240,.18);--bad:#f2867e}}
:root[data-theme="dark"]{--bg:#161615;--panel:#1f1f1d;--ink:#ecebe6;--muted:#9a9993;--rule:#3a3936;--grid:#2c2b29;
--truth:#5cc488;--est:#f0954d;--quad:#8aa6f0;--band:rgba(138,166,240,.18);--bad:#f2867e}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,-apple-system,sans-serif}
header{padding:12px 16px;border-bottom:1px solid var(--rule)}h1{font-size:17px;margin:0 0 2px}
.sub{color:var(--muted);font-size:12px}
main{display:grid;grid-template-columns:minmax(0,1.5fr) minmax(0,1fr);gap:12px;padding:12px 16px}
@media (max-width:860px){main{grid-template-columns:1fr}}
.card{background:var(--panel);border:1px solid var(--rule);border-radius:8px;padding:10px}
.card h2{font-size:13px;margin:0 0 6px;color:var(--muted);font-weight:600}
canvas{width:100%;display:block;touch-action:none}
#view{aspect-ratio:4/3}#img{aspect-ratio:16/10}.plot{aspect-ratio:3/1}#path{aspect-ratio:16/7}
.wide{grid-column:1/-1}
.controls{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:0 16px 12px}
.controls input[type=range]{flex:1;min-width:160px}
button,select{font:inherit;color:var(--ink);background:var(--panel);border:1px solid var(--rule);border-radius:6px;padding:4px 10px}
.legend{display:flex;flex-wrap:wrap;gap:12px;font-size:12px;color:var(--muted);margin-top:6px}
.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:4px;vertical-align:-1px}
#readout{font-variant-numeric:tabular-nums;font-size:12px;color:var(--muted)}
.side{display:flex;flex-direction:column;gap:12px}
</style></head><body>
<header><h1>Car filter replay</h1><div class="sub" id="meta"></div></header>
<div class="controls">
<button id="back" aria-label="Step back">◀</button><button id="play">Play</button><button id="fwd" aria-label="Step forward">▶</button>
<select id="seed" aria-label="Seed"></select>
<select id="speed" aria-label="Speed"><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select>
<label><input type="checkbox" id="follow" checked> Follow car</label>
<input type="range" id="slider" min="0" value="0" aria-label="Time">
<span id="readout"></span>
</div>
<main>
<div class="card"><h2>3D view (drag to orbit, scroll to zoom)</h2><canvas id="view"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--truth)"></i>Truth car</span>
<span><i class="sw" style="background:var(--est)"></i>Estimate and 2σ ellipse</span>
<span><i class="sw" style="background:var(--quad)"></i><span id="quadlegend">Quad plant, command, setpoint</span></span>
<span><i class="sw" style="background:var(--quad)"></i>Reported camera and footprint</span>
<span><i class="sw" style="background:var(--muted)"></i>Plant to reported pose</span>
<span><i class="sw" style="background:var(--bad)"></i>Lock lost</span></div></div>
<div class="side">
<div class="card"><h2>Bore IR camera, full frame</h2><canvas id="img"></canvas>
<div class="legend"><span>Drawn from the detector centroids at native resolution; the host runner has no renderer.</span>
<label><input type="checkbox" id="overlay"> Overlay predicted LEDs (orange) and <span id="pairword">wrong pairs</span> (red)</label></div></div>
<div class="card"><h2>NEES per degree of freedom</h2><canvas class="plot" id="nees"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--bad)"></i>Lock lost</span></div></div>
<div class="card"><h2>NIS per degree of freedom</h2><canvas class="plot" id="nis"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--quad)"></i>Average over seeds, 95% band shaded</span>
<span><i class="sw" style="background:var(--est)"></i>This seed</span>
<span><i class="sw" style="background:var(--bad)"></i>Lock lost</span></div></div>
<div class="card"><h2>Horizontal gap to the viewing setpoint</h2><canvas class="plot" id="track"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--est)"></i>Gap (m)</span>
<span><i class="sw" style="background:var(--bad)"></i>Lock lost</span></div></div>
</div>
<div class="card wide"><h2>Tracking path</h2><canvas id="path"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--truth)"></i>Truth car</span>
<span><i class="sw" style="background:var(--est)"></i>Estimate</span>
<span><i class="sw" style="background:var(--quad)"></i>Quad and viewing setpoint</span>
<span><i class="sw" style="background:var(--bad)"></i>Lock lost</span></div></div>
</main>
<script>
const D=/*DATA*/null;
const L=D.labels;
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const $=id=>document.getElementById(id);
let seed=0,k=0,playing=false,az=-2.2,el=0.6,dist=Math.max(18,(D.config.quad_height_m||15)*2.2),center=[0,0,0];
const S=()=>D.seeds[seed].steps, N=()=>D.seeds[seed].names;
$("meta").textContent=`${D.run.run_id} · profile ${D.run.profile} · ${D.quad_user} · ${D.summary.runs} seeds · ${D.run.verdict_policy}, no verdict · ${L.model}`;
$("quadlegend").textContent=L.quad;$("pairword").textContent=L.pairs||L.pair+" pairs";
D.seeds.forEach((s,i)=>{const o=document.createElement("option");o.value=i;o.textContent=s.name;$("seed").append(o)});
function fit(c){const r=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=r.width*d;c.height=r.height*d;const g=c.getContext("2d");g.setTransform(d,0,0,d,0,0);return [g,r.width,r.height]}
function pose(v){const n=N();return [v[n.indexOf("X")],v[n.indexOf("Y")],v[n.indexOf("phi")]]}
function proj(p,w,h){const ca=Math.cos(az),sa=Math.sin(az),ce=Math.cos(el),se=Math.sin(el);
 const x=p[0]-center[0],y=p[1]-center[1],z=p[2]-center[2];
 const xr=ca*x+sa*y, yr=-sa*x+ca*y;            // right, forward (horizontal)
 const Z=dist+ce*yr-se*z, up=se*yr+ce*z;        // depth along the view, up on screen
 if(Z<0.1) return null; const f=Math.min(w,h)*1.1; return [w/2+f*xr/Z, h/2-f*up/Z];}
function line(g,a,b,w,h){const p=proj(a,w,h),q=proj(b,w,h);if(!p||!q)return;g.moveTo(p[0],p[1]);g.lineTo(q[0],q[1])}
function box(g,x,y,phi,w,h,color){const L=0.22,W=0.13,H=0.15,c=Math.cos(phi),s=Math.sin(phi);
 const pts=[[L,W],[L,-W],[-L,-W],[-L,W]].map(([a,b])=>[x+c*a-s*b,y+s*a+c*b]);
 g.strokeStyle=color;g.lineWidth=2;g.beginPath();
 for(let i=0;i<4;i++){const a=pts[i],b=pts[(i+1)%4];line(g,[a[0],a[1],0],[b[0],b[1],0],w,h);line(g,[a[0],a[1],H],[b[0],b[1],H],w,h);line(g,[a[0],a[1],0],[a[0],a[1],H],w,h)}
 line(g,[x,y,H],[x+c*0.35,y+s*0.35,H],w,h);g.stroke()}
function draw3d(){const [g,w,h]=fit($("view"));const st=S()[k];const [tx,ty,tp]=pose(st.truth),[ex,ey,ep]=pose(st.mean);
 if($("follow").checked)center=[tx,ty,0];
 g.clearRect(0,0,w,h);g.strokeStyle=css("--grid");g.lineWidth=1;g.beginPath();
 const gx=Math.round(center[0]),gy=Math.round(center[1]);for(let i=-10;i<=10;i++){line(g,[gx+i,gy-10,0],[gx+i,gy+10,0],w,h);line(g,[gx-10,gy+i,0],[gx+10,gy+i,0],w,h)}g.stroke();
 const trail=(key,color)=>{g.strokeStyle=color;g.lineWidth=1.5;g.beginPath();let first=true;
  for(let i=0;i<=k;i++){const [x,y]=pose(S()[i][key]);const p=proj([x,y,0.01],w,h);if(!p)continue;first?g.moveTo(p[0],p[1]):g.lineTo(p[0],p[1]);first=false}g.stroke()};
 trail("truth",css("--truth"));trail("mean",css("--est"));
 g.strokeStyle=css("--quad");g.lineWidth=1.2;g.beginPath();let qfirst=true;
 for(let i=0;i<=k;i++){const p=proj(S()[i].plant,w,h);if(!p)continue;qfirst?g.moveTo(p[0],p[1]):g.lineTo(p[0],p[1]);qfirst=false}g.stroke();
 // reported camera footprint
 const C=D.camera,R=st.rot,cam=st.cam;g.strokeStyle=css("--quad");g.lineWidth=1.2;g.beginPath();
 const corners=[[0,0],[C.w,0],[C.w,C.h],[0,C.h]].map(([u,v])=>{const o=[(u-C.cx)/C.f,(v-C.cy)/C.f,1];
  const d=[0,1,2].map(r=>R[r][0]*o[0]+R[r][1]*o[1]+R[r][2]*o[2]);const t=-cam[2]/d[2];return [cam[0]+t*d[0],cam[1]+t*d[1],0]});
 corners.forEach((c,i)=>{line(g,cam,c,w,h);line(g,c,corners[(i+1)%4],w,h)});g.stroke();
 const nav=Math.hypot(st.reported[0]-st.plant[0],st.reported[1]-st.plant[1],st.reported[2]-st.plant[2]);
 if(nav>0.001){g.strokeStyle=css("--muted");g.lineWidth=1;g.beginPath();line(g,st.plant,st.reported,w,h);g.stroke()}
 if(st.setpoint){const sp=proj([st.setpoint[0],st.setpoint[1],0],w,h);
  if(sp){g.strokeStyle=css("--quad");g.lineWidth=1.5;g.beginPath();g.arc(sp[0],sp[1],6,0,7);g.stroke()}}
 const qv=st.qcmd,qlen=Math.hypot(qv[0],qv[1],qv[2]);
 if(qlen>0.001){const tip=[st.plant[0]+qv[0],st.plant[1]+qv[1],st.plant[2]+qv[2]];
  const a=proj(st.plant,w,h),b=proj(tip,w,h);
  if(a&&b){g.strokeStyle=css("--quad");g.lineWidth=1.5;g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();
   const ang=Math.atan2(b[1]-a[1],b[0]-a[0]);g.beginPath();
   g.moveTo(b[0],b[1]);g.lineTo(b[0]-8*Math.cos(ang-0.4),b[1]-8*Math.sin(ang-0.4));
   g.moveTo(b[0],b[1]);g.lineTo(b[0]-8*Math.cos(ang+0.4),b[1]-8*Math.sin(ang+0.4));g.stroke()}}
 const B=st.prot,origin=st.plant;
 const arm=(col,len)=>{g.beginPath();line(g,origin,[origin[0]+B[0][col]*len,origin[1]+B[1][col]*len,origin[2]+B[2][col]*len],w,h);g.stroke()};
 g.strokeStyle=css("--quad");g.lineWidth=2;arm(0,1.2);arm(2,0.8);
 const qb=proj(origin,w,h);if(qb){g.fillStyle=css("--quad");g.beginPath();g.arc(qb[0],qb[1],4,0,7);g.fill()}
 const qp=proj(cam,w,h);if(qp){g.strokeStyle=css("--quad");g.lineWidth=1.5;g.beginPath();g.arc(qp[0],qp[1],5,0,7);g.stroke()}
 // 2 sigma ellipse
 const [a,b,c]=st.pxy,tr=(a+c)/2,dt=Math.sqrt(Math.max(0,((a-c)/2)**2+b*b)),l1=tr+dt,l2=Math.max(tr-dt,0),ang=0.5*Math.atan2(2*b,a-c);
 const r1=2*Math.sqrt(l1),r2=2*Math.sqrt(l2),m=Math.max(r1,0.02),n2=Math.max(r2,0.02);
 g.strokeStyle=css("--est");g.lineWidth=1.5;g.beginPath();let pp=null;
 for(let i=0;i<=48;i++){const th=i/48*2*Math.PI,u=m*Math.cos(th),v=n2*Math.sin(th);
  const p=proj([ex+u*Math.cos(ang)-v*Math.sin(ang),ey+u*Math.sin(ang)+v*Math.cos(ang),0.02],w,h);if(!p)continue;pp?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1]);pp=p}g.stroke();
 box(g,tx,ty,tp,w,h,css("--truth"));
 if(k>0&&st.started)lostCar(g,ex,ey,w,h);else box(g,ex,ey,ep,w,h,css("--est"));
 S().forEach((s,i)=>{if(i<=0||!s.started)return;const [x,y]=pose(s.mean);const p=proj([x,y,0.04],w,h);
  if(!p)return;g.strokeStyle=css("--bad");g.lineWidth=1.5;g.beginPath();
  g.moveTo(p[0]-4,p[1]-4);g.lineTo(p[0]+4,p[1]+4);g.moveTo(p[0]+4,p[1]-4);g.lineTo(p[0]-4,p[1]+4);g.stroke()});}
function lostCar(g,x,y,w,h){const p=proj([x,y,0.2],w,h);if(!p)return;
 g.strokeStyle=css("--bad");g.lineWidth=2;g.beginPath();g.arc(p[0],p[1],11,0,7);g.stroke();
 g.beginPath();g.moveTo(p[0]-5,p[1]-5);g.lineTo(p[0]+5,p[1]+5);g.moveTo(p[0]+5,p[1]-5);g.lineTo(p[0]-5,p[1]+5);g.stroke()}
function drawImg(){const [g,w,h]=fit($("img"));const st=S()[k],C=D.camera,s=Math.min(w/C.w,h/C.h);
 const ox=(w-C.w*s)/2,oy=(h-C.h*s)/2,map=p=>[ox+p[0]*s,oy+p[1]*s];
 g.clearRect(0,0,w,h);g.fillStyle="#000";g.fillRect(ox,oy,C.w*s,C.h*s);
 const meas=st.meas||[],pred=st.pred||[];
 // LED blobs as a mono IR sensor would show them: bright core, soft falloff
 const r=Math.max(2.5,4*s);
 meas.forEach(p=>{const [x,y]=map(p);const gr=g.createRadialGradient(x,y,0,x,y,r);
  gr.addColorStop(0,"rgba(255,255,255,1)");gr.addColorStop(0.45,"rgba(235,235,235,.85)");gr.addColorStop(1,"rgba(255,255,255,0)");
  g.fillStyle=gr;g.beginPath();g.arc(x,y,r,0,7);g.fill()});
 if(!st.meas){g.fillStyle="#888";g.font="12px system-ui";g.fillText("No frame at this step",ox+8,oy+18)}
 if($("overlay").checked){
  st.pairs.forEach(([led,blob])=>{const ok=st.src[blob]===(st.pled||[])[led];g.strokeStyle=ok?"#9a9993":css("--bad");g.lineWidth=ok?1:2;
   const a=map(pred[led]),b=map(meas[blob]);g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke()});
  g.strokeStyle="#f0954d";g.lineWidth=1.5;pred.forEach(p=>{const [x,y]=map(p);g.beginPath();g.moveTo(x-4,y-4);g.lineTo(x+4,y+4);g.moveTo(x+4,y-4);g.lineTo(x-4,y+4);g.stroke()});}
}
function plot(id,key,mine){const [g,w,h]=fit($(id));const sum=D.summary[key],n=sum.per_dof.length;
 const vals=sum.per_dof.concat(sum.band_high_per_dof).filter(v=>v!=null);let top=Math.max(2.5,...sum.band_high_per_dof.filter(v=>v!=null));
 const seedVals=S().map(mine);top=Math.min(Math.max(top,...seedVals.filter(v=>v!=null&&isFinite(v))),50);
 const pad=28,gutter=14,X=i=>pad+(w-pad-6)*i/(n-1),Y=v=>h-16-(h-16-gutter)*Math.log1p(Math.min(v,top))/Math.log1p(top);
 g.clearRect(0,0,w,h);g.fillStyle=css("--band");g.beginPath();
 sum.band_high_per_dof.forEach((v,i)=>{if(v!=null)g.lineTo(X(i),Y(v))});for(let i=n-1;i>=0;i--){const v=sum.band_low_per_dof[i];if(v!=null)g.lineTo(X(i),Y(v))}g.fill();
 g.fillStyle=css("--muted");g.font="10px system-ui";[0,1,top].forEach(v=>{g.fillText(v.toFixed(v<10?1:0),2,Y(v)+3)});
 g.strokeStyle=css("--rule");g.beginPath();g.moveTo(pad,Y(1));g.lineTo(w-6,Y(1));g.stroke();
 const trace=(arr,color,lw)=>{g.strokeStyle=color;g.lineWidth=lw;g.beginPath();let on=false;arr.forEach((v,i)=>{if(v==null||!isFinite(v)){on=false;return}on?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v));on=true});g.stroke()};
 trace(sum.per_dof,css("--quad"),2);trace(seedVals,css("--est"),1);
 losses(g,X,n);
 g.strokeStyle=css("--ink");g.beginPath();g.moveTo(X(k),gutter);g.lineTo(X(k),h-12);g.stroke();
 g.fillStyle=css("--muted");g.fillText(`log scale, capped at ${top.toFixed(0)}`,w-128,h-4);}
function losses(g,X,n){S().forEach((s,i)=>{if(i<=0||!s.started||i>=n)return;const x=X(i);
 g.fillStyle=css("--bad");g.beginPath();g.moveTo(x,2);g.lineTo(x-3.5,10);g.lineTo(x+3.5,10);g.fill()})}
function meters(id,vals){const [g,w,h]=fit($(id));const finite=vals.filter(v=>v!=null&&isFinite(v));
 g.clearRect(0,0,w,h);if(finite.length<1){g.fillStyle=css("--muted");g.font="12px system-ui";g.fillText("none",8,18);return}
 const n=vals.length,top=Math.max(1,...finite),pad=28,gutter=14,X=i=>pad+(w-pad-6)*i/(n-1),Y=v=>h-16-(h-16-gutter)*v/top;
 g.fillStyle=css("--muted");g.font="10px system-ui";[0,top].forEach(v=>g.fillText(v.toFixed(v<10?1:0),2,Y(v)+3));
 g.strokeStyle=css("--est");g.lineWidth=1.5;g.beginPath();let on=false;
 vals.forEach((v,i)=>{if(v==null||!isFinite(v)){on=false;return}on?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v));on=true});g.stroke();
 losses(g,X,n);g.strokeStyle=css("--ink");g.beginPath();g.moveTo(X(k),gutter);g.lineTo(X(k),h-12);g.stroke()}
function drawPath(){const [g,w,h]=fit($("path"));const steps=S(),pts=[];
 const add=(x,y)=>{if(x==null||!isFinite(x)||!isFinite(y))return;pts.push([x,y])};
 steps.forEach(s=>{const [tx,ty]=pose(s.truth),[ex,ey]=pose(s.mean);
  add(tx,ty);add(ex,ey);add(s.plant[0],s.plant[1]);if(s.setpoint)add(s.setpoint[0],s.setpoint[1])});
 g.clearRect(0,0,w,h);if(pts.length<2){g.fillStyle=css("--muted");g.font="12px system-ui";g.fillText("no path",8,18);return}
 let x0=Infinity,x1=-Infinity,y0=Infinity,y1=-Infinity;
 pts.forEach(([x,y])=>{x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y)});
 const pad=18,dx=Math.max(x1-x0,1),dy=Math.max(y1-y0,1),sc=Math.min((w-2*pad)/dx,(h-2*pad)/dy);
 const ox=(w-sc*dx)/2,oy=(h-sc*dy)/2,P=(x,y)=>[ox+(x-x0)*sc,h-(oy+(y-y0)*sc)];
 const poly=(pick,color,lw,dash)=>{g.strokeStyle=color;g.lineWidth=lw;g.setLineDash(dash);g.beginPath();let on=false;
  steps.forEach(st=>{const p=pick(st);if(!p){on=false;return}const q=P(p[0],p[1]);on?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]);on=true});g.stroke()};
 poly(st=>{const [x,y]=pose(st.truth);return [x,y]},css("--truth"),1.6,[]);
 poly(st=>{const [x,y]=pose(st.mean);return [x,y]},css("--est"),1.6,[]);
 poly(st=>[st.plant[0],st.plant[1]],css("--quad"),1.3,[]);
 poly(st=>st.setpoint?[st.setpoint[0],st.setpoint[1]]:null,css("--quad"),1,[4,3]);g.setLineDash([]);
 steps.forEach((st,i)=>{if(i<=0||!st.started)return;const [x,y]=pose(st.mean),q=P(x,y);
  g.strokeStyle=css("--bad");g.lineWidth=1.5;g.beginPath();
  g.moveTo(q[0]-5,q[1]-5);g.lineTo(q[0]+5,q[1]+5);g.moveTo(q[0]+5,q[1]-5);g.lineTo(q[0]-5,q[1]+5);g.stroke()});
 const st=steps[k],[tx,ty]=pose(st.truth),[ex,ey]=pose(st.mean);
 const dot=(x,y,color)=>{const q=P(x,y);g.fillStyle=color;g.beginPath();g.arc(q[0],q[1],4,0,7);g.fill()};
 dot(tx,ty,css("--truth"));dot(st.plant[0],st.plant[1],css("--quad"));
 if(k>0&&st.started){const q=P(ex,ey);g.strokeStyle=css("--bad");g.lineWidth=2;g.beginPath();g.arc(q[0],q[1],7,0,7);g.stroke()}
 else dot(ex,ey,css("--est"));
 if(st.setpoint){const q=P(st.setpoint[0],st.setpoint[1]);g.strokeStyle=css("--quad");g.beginPath();g.arc(q[0],q[1],6,0,7);g.stroke()}}
function render(){const st=S()[k];$("slider").max=S().length-1;$("slider").value=k;
 const n=N(),e=st.mean.map((v,i)=>v-st.truth[i]);
 const qv=st.qcmd,tilt=(st.tilt*180/Math.PI).toFixed(1);
 const gap=st.setpoint?` · to setpoint ${Math.hypot(st.plant[0]-st.setpoint[0],st.plant[1]-st.setpoint[1]).toFixed(2)} m`:"";
 const lost=k>0&&st.started?` · lock lost, gap ${(st.t-S()[k-1].t).toFixed(2)} s`:"";
 $("readout").textContent=`t ${st.t.toFixed(2)} s · cmd ${st.cmd.map(v=>v.toFixed(2)).join(", ")} · error X ${e[0].toFixed(3)} m, Y ${e[1].toFixed(3)} m · NEES ${st.nees==null?"–":st.nees.toFixed(1)} · pairs ${st.pairs.length}${st.wrong?` (${st.wrong} ${L.pair})`:""} · ${D.quad_user} · quad ${qv[0].toFixed(2)}, ${qv[1].toFixed(2)}, ${qv[2].toFixed(2)} m/s, yaw ${qv[3].toFixed(2)} · tilt ${tilt}°${gap}${lost}`;
 draw3d();drawImg();drawPath();plot("nees","nees",s=>s.nees==null?null:s.nees/n.length);plot("nis","nis",s=>s.nis==null?null:s.nis/s.nisdof);
 meters("track",S().map(s=>s.setpoint?Math.hypot(s.plant[0]-s.setpoint[0],s.plant[1]-s.setpoint[1]):null));}
// Playback on a timer, not requestAnimationFrame, so it also runs in embedded or background views.
let timer=null;
function stop(){if(timer){clearInterval(timer);timer=null}playing=false;$("play").textContent="Play"}
function start(){stop();if(k>=S().length-1)k=0;playing=true;$("play").textContent="Pause";
 const ms=Math.max(10,1000*D.config.dt/Number($("speed").value));
 timer=setInterval(()=>{if(k>=S().length-1){stop();return}k++;render()},ms)}
$("play").addEventListener("click",()=>playing?stop():start());
$("speed").addEventListener("change",()=>{if(playing)start()});
$("back").addEventListener("click",()=>{stop();k=Math.max(0,k-1);render()});
$("fwd").addEventListener("click",()=>{stop();k=Math.min(S().length-1,k+1);render()});
addEventListener("keydown",e=>{if(e.target.tagName==="SELECT")return;if(e.key===" "){e.preventDefault();playing?stop():start()}
 else if(e.key==="ArrowRight")$("fwd").click();else if(e.key==="ArrowLeft")$("back").click()});
$("slider").oninput=e=>{k=+e.target.value;render()};$("seed").onchange=e=>{seed=+e.target.value;k=Math.min(k,S().length-1);render()};
$("follow").onchange=render;$("overlay").onchange=render;
const v=$("view");let drag=null;v.onpointerdown=e=>{drag=[e.clientX,e.clientY];v.setPointerCapture(e.pointerId)};
v.onpointermove=e=>{if(!drag)return;az-=(e.clientX-drag[0])*0.01;el=Math.max(0.05,Math.min(1.5,el+(e.clientY-drag[1])*0.01));drag=[e.clientX,e.clientY];render()};
v.onpointerup=()=>drag=null;v.onwheel=e=>{e.preventDefault();dist=Math.max(2,Math.min(80,dist*Math.exp(e.deltaY*0.001)));render()};
addEventListener("resize",render);matchMedia("(prefers-color-scheme: dark)").addEventListener("change",render);
render();
</script></body></html>"""

if __name__ == "__main__":
    main()
