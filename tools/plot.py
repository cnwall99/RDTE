#!/usr/bin/env python3
"""Turn a CSV log into one self-contained HTML page. Standard library only.

    python3 tools/plot.py                      the newest log in build/logs/
    python3 tools/plot.py build/logs/a.csv     that log
"""
import csv
import html
import json
import pathlib
import sys

# title, [(csv column, legend)]
PANELS = [
    ("Tilt from vertical (deg)", [("tilt_deg", "true tilt")]),
    ("Rotation rate (deg/s)", [("pitch_rate_dps", "pitch"), ("yaw_rate_dps", "yaw"),
                               ("roll_rate_dps", "roll")]),
    ("Gimbal pitch (deg)", [("cmd_pitch_deg", "commanded"), ("gimbal_pitch_deg", "actual")]),
    ("Gimbal yaw (deg)", [("cmd_yaw_deg", "commanded"), ("gimbal_yaw_deg", "actual")]),
    ("Altitude (m)", [("altitude_m", "altitude")]),
    ("Thrust (N)", [("thrust_n", "thrust")]),
    ("Wind at the rocket (m/s)", [("wind_x_mps", "x"), ("wind_y_mps", "y")]),
] + [(f"Controller debug[{i}]", [(f"debug{i}", f"debug[{i}]")]) for i in range(4)]

PAGE = """<!DOCTYPE html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>@TITLE@</title>
<style>
:root{--bg:#fff;--ink:#191919;--dim:#666;--grid:#e7e7e7;--axis:#c2c2c2;--s0:#257de0;--s1:#f47230;--s2:#00b894}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--dim:#9c9c9c;--grid:#303030;--axis:#474747;--s0:#338ced;--s1:#e76624;--s2:#00a888}}
body{background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif;margin:24px auto;max-width:900px;padding:0 16px}
h1{font-size:20px}h2{font-size:14px;margin:20px 0 2px}p,.key{color:var(--dim);margin:0}
.key span{margin-right:16px}.key i{display:inline-block;width:14px;height:2px;vertical-align:middle;margin-right:5px}
.key b{color:var(--ink);font-variant-numeric:tabular-nums}svg{display:block;width:100%}
text{fill:var(--dim);font-size:11px}table{border-collapse:collapse;font-variant-numeric:tabular-nums}
td,th{padding:2px 8px;text-align:right;border-bottom:1px solid var(--grid)}.wide{overflow-x:auto}details{margin:24px 0}
</style>
<h1>@TITLE@</h1>
<p>Move the pointer over a chart to read values. Dashed lines: leaving the rail, and motor burnout.</p>
<div id="charts"></div>
<details><summary>Values every 0.1 s</summary><div class="wide"><table id="table"></table></div></details>
<script>
const D=@DATA@, T=D.time, W=868, H=150, L=44, R=8, TOP=14, B=20;
const NS="http://www.w3.org/2000/svg", end=T[T.length-1]||1, updates=[];
const el=(p,n,a={},t)=>{const e=document.createElementNS(NS,n);for(const k in a)e.setAttribute(k,a[k]);if(t!==undefined)e.textContent=t;p.append(e);return e};
const add=(p,n,t)=>{const e=document.createElement(n);if(t!==undefined)e.textContent=t;p.append(e);return e};
const step=r=>{const p=10**Math.floor(Math.log10(r)),m=r/p;return p*(m<1.5?1:m<3.5?2:m<7.5?5:10)};
const X=t=>L+t/end*(W-L-R);
for(const p of D.panels){
  let lo=0,hi=0;for(const s of p.series)for(const v of s.y){lo=Math.min(lo,v);hi=Math.max(hi,v)}
  if(hi-lo<1e-9)hi=lo+1;
  const st=step((hi-lo)/4);lo=Math.floor(lo/st+1e-9)*st;hi=Math.ceil(hi/st-1e-9)*st;
  const Y=v=>H-B-(v-lo)/(hi-lo)*(H-B-TOP);
  add(charts,"h2",p.title);const key=add(charts,"div");key.className="key";
  const vals=p.series.map((s,i)=>{const k=add(key,"span");add(k,"i").style.background=`var(--s${i})`;k.append(s.name+" ");return add(k,"b")});
  const svg=el(charts,"svg",{viewBox:`0 0 ${W} ${H}`,role:"img","aria-label":p.title});
  for(let v=lo;v<=hi+st/2;v+=st){el(svg,"line",{x1:L,x2:W-R,y1:Y(v),y2:Y(v),stroke:Math.abs(v)<st/2?"var(--axis)":"var(--grid)"});
    el(svg,"text",{x:L-6,y:Y(v)+4,"text-anchor":"end"},+v.toPrecision(3))}
  const ts=step(end/8);for(let t=0;t<=end;t+=ts)el(svg,"text",{x:X(t),y:H-4,"text-anchor":"middle"},+t.toFixed(2)+(t?"":" s"));
  for(const m of D.marks){el(svg,"line",{x1:X(m.t),x2:X(m.t),y1:TOP,y2:H-B,stroke:"var(--dim)","stroke-dasharray":"3 3"});
    el(svg,"text",{x:X(m.t)+4,y:TOP-3},m.name)}
  p.series.forEach((s,i)=>el(svg,"polyline",{fill:"none",stroke:`var(--s${i})`,"stroke-width":2,"stroke-linejoin":"round",
    points:s.y.map((v,j)=>X(T[j]).toFixed(1)+","+Y(v).toFixed(1)).join(" ")}));
  const hair=el(svg,"line",{y1:TOP,y2:H-B,stroke:"var(--ink)",visibility:"hidden"});
  updates.push(j=>{hair.setAttribute("visibility",j<0?"hidden":"visible");if(j>=0){hair.setAttribute("x1",X(T[j]));hair.setAttribute("x2",X(T[j]))}
    p.series.forEach((s,i)=>vals[i].textContent=j<0?"":s.y[j]+(i==p.series.length-1?`  at ${T[j].toFixed(2)} s`:""))});
  svg.onpointermove=e=>{const b=svg.getBoundingClientRect(),t=((e.clientX-b.left)/b.width*W-L)/(W-L-R)*end;
    let j=0;while(j<T.length-1&&T[j+1]<=t)j++;updates.forEach(u=>u(j))};
  svg.onpointerleave=()=>updates.forEach(u=>u(-1));
}
const cols=D.panels.flatMap(p=>p.series.map(s=>[p.title+": "+s.name,s.y])),head=add(table,"tr");
add(head,"th","time (s)");cols.forEach(c=>add(head,"th",c[0]));
let next=0;T.forEach((t,j)=>{if(t<next-1e-6)return;next=t+.1;const r=add(table,"tr");add(r,"td",t.toFixed(2));cols.forEach(c=>add(r,"td",c[1][j]))});
</script></html>
"""


def main():
    if len(sys.argv) > 1:
        path = pathlib.Path(sys.argv[1])
    else:
        logs = pathlib.Path("build/logs").glob("*.csv")
        path = max(logs, key=lambda p: p.stat().st_mtime, default=None)
        if path is None:
            sys.exit("no logs in build/logs/ yet; make one with: make plot T=test-name")

    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"{path} has no data")
    column = {name: [float(r[name]) for r in rows] for name in rows[0]}
    time = column["time_s"]

    marks = []
    for name, active in (("leaves rail", column["on_rail"]), ("burnout", column["thrust_n"])):
        after = [i for i in range(1, len(rows)) if active[i - 1] > 0 and active[i] == 0]
        if after:
            marks.append({"name": name, "t": time[after[-1]]})

    panels = [{"title": title, "series": [{"name": n, "y": column[c]} for c, n in series]}
              for title, series in PANELS
              if not series[0][0].startswith("debug") or any(column[series[0][0]])]
    data = json.dumps({"time": time, "marks": marks, "panels": panels}).replace("<", "\\u003c")

    out = path.with_suffix(".html")
    out.write_text(PAGE.replace("@TITLE@", html.escape(path.stem)).replace("@DATA@", data))
    print(f"plot: {out}  (open it in a browser)")


if __name__ == "__main__":
    main()
