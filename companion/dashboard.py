"""Read-only web dashboard: live telemetry, failsafe status, events and track."""

from __future__ import annotations

import threading
import time
from collections import deque

from flask import Flask, jsonify

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>UAV Companion</title>
<style>
 :root{--bg:#0f1418;--card:#182028;--fg:#e6edf3;--mut:#8b98a5;--ok:#3fb950;--warn:#d29922;--bad:#f85149}
 body{margin:0;font:14px system-ui,sans-serif;background:var(--bg);color:var(--fg)}
 header{padding:12px 16px;display:flex;gap:12px;align-items:center;border-bottom:1px solid #263039}
 h1{font-size:16px;margin:0;flex:1}
 .pill{padding:3px 10px;border-radius:99px;background:var(--card);font-weight:600}
 main{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;padding:16px}
 .card{background:var(--card);border-radius:8px;padding:10px 12px}
 .card b{display:block;font-size:22px;margin-top:4px;font-variant-numeric:tabular-nums}
 .card span{color:var(--mut);font-size:12px}
 section{padding:0 16px 16px;display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:10px}
 @media(max-width:700px){section{grid-template-columns:1fr}}
 canvas{width:100%;height:280px;background:var(--card);border-radius:8px}
 #events{background:var(--card);border-radius:8px;padding:8px 12px;height:264px;overflow:auto;font:12px ui-monospace,monospace}
 .critical{color:var(--bad)}.warning{color:var(--warn)}
</style></head><body>
<header><h1>UAV Companion</h1><span id="link" class="pill">…</span>
<span id="armed" class="pill">…</span><span id="mode" class="pill">…</span></header>
<main id="cards"></main>
<section><canvas id="track"></canvas><div id="events"></div></section>
<script>
const CARDS=[["alt_rel","Altitude","m",1],["groundspeed","Speed","m/s",1],["heading","Heading","°",0],
 ["battery_remaining","Battery","%",0],["battery_voltage","Voltage","V",2],["battery_current","Current","A",1],
 ["gps_sats","GPS sats","",0],["gps_fix","GPS fix","",0],["dist_home","From home","m",0]];
const cards=document.getElementById("cards");
cards.innerHTML=CARDS.map(([k,l])=>`<div class="card"><span>${l}</span><b id="c_${k}">–</b></div>`).join("");
const fmt=(v,u,d)=>v==null?"–":(+v).toFixed(d)+(u?" "+u:"");
const esc=s=>s.replace(/[&<>]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;"}[c]));
function draw(track,home){
 const c=document.getElementById("track"),r=c.getBoundingClientRect(),x=c.getContext("2d");
 c.width=r.width*devicePixelRatio;c.height=r.height*devicePixelRatio;x.scale(devicePixelRatio,devicePixelRatio);
 x.clearRect(0,0,r.width,r.height);
 const pts=track.concat(home?[home]:[]);if(!pts.length)return;
 let [a,b,cc,d]=[1e9,-1e9,1e9,-1e9];
 for(const [la,lo] of pts){a=Math.min(a,la);b=Math.max(b,la);cc=Math.min(cc,lo);d=Math.max(d,lo);}
 const k=Math.cos(a*Math.PI/180),span=Math.max(b-a,(d-cc)*k,1e-5),s=(Math.min(r.width,r.height)-30)/span;
 const P=([la,lo])=>[r.width/2+((lo-(cc+d)/2)*k)*s,r.height/2-(la-(a+b)/2)*s];
 x.strokeStyle="#58a6ff";x.lineWidth=2;x.beginPath();
 track.forEach((p,i)=>{const [px,py]=P(p);i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke();
 if(home){const [hx,hy]=P(home);x.fillStyle="#3fb950";x.fillRect(hx-4,hy-4,8,8);}
 if(track.length){const [px,py]=P(track[track.length-1]);x.fillStyle="#f0f6fc";x.beginPath();x.arc(px,py,5,0,7);x.fill();}
}
async function tick(){
 try{
  const d=await (await fetch("api/state")).json(),t=d.telemetry;
  for(const [k,,u,n] of CARDS) document.getElementById("c_"+k).textContent=fmt(k=="dist_home"?d.dist_home:t[k],u,n);
  const L=document.getElementById("link");L.textContent=d.link_ok?"LINK OK":"NO LINK";L.style.color=d.link_ok?"var(--ok)":"var(--bad)";
  const A=document.getElementById("armed");A.textContent=t.armed?"ARMED":"DISARMED";A.style.color=t.armed?"var(--warn)":"var(--mut)";
  document.getElementById("mode").textContent=t.mode||"?";
  document.getElementById("events").innerHTML=d.events.slice().reverse().map(e=>
   `<div class="${e.level}">${new Date(e.timestamp*1000).toLocaleTimeString()} ${esc(e.text)}</div>`).join("");
  draw(d.track,t.home_lat!=null?[t.home_lat,t.home_lon]:null);
 }catch(e){document.getElementById("link").textContent="DASHBOARD OFFLINE";}
}
tick();setInterval(tick,1000);
</script></body></html>"""


def create_app(store, heartbeat_timeout: float = 5.0, track_len: int = 2000) -> Flask:
    app = Flask(__name__)
    track: deque[tuple[float, float]] = deque(maxlen=track_len)

    def record() -> None:
        t = store.snapshot()
        if t.lat is not None and (not track or track[-1] != (t.lat, t.lon)):
            track.append((t.lat, t.lon))

    def sampler() -> None:
        # Record the track even while nobody has the page open
        while True:
            record()
            time.sleep(1.0)

    threading.Thread(target=sampler, name="dashboard-track", daemon=True).start()

    @app.get("/")
    def index():
        return PAGE

    @app.get("/api/state")
    def state():
        from .geo import distance_m

        record()
        t = store.snapshot()
        dist = None
        if t.home_lat is not None and t.lat is not None:
            dist = distance_m(t.home_lat, t.home_lon, t.lat, t.lon)
        return jsonify(
            telemetry=t.to_dict(),
            link_ok=t.last_heartbeat > 0 and time.time() - t.last_heartbeat < heartbeat_timeout,
            dist_home=dist,
            events=[e.__dict__ for e in store.events()[-50:]],
            track=list(track),
        )

    return app
