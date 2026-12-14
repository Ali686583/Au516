#!/usr/bin/env python3
"""slam_web.py : carte SLAM en direct dans un navigateur (remplace RViz quand il ne marche pas).

Affiche, vu du dessus et dans le repère `map` :
  - la carte de SLAM Toolbox (/map) : gris = inconnu, blanc = libre, noir = obstacle ;
  - la voiture (TF map -> base_link) et sa trace ;
  - le scan LiDAR courant (TF map -> laser) ;
  - l'état du navigateur (/nav/state) et θ_cible (/nav/theta_target, en degrés) ;
  - la trajectoire du tour rapide (/nav/race_plan, JSON) colorée selon la vitesse visée,
    marche arrière en pointillés, ligne de départ ;
  - l'état de la course (/nav/race_status, JSON) : phase, tours, temps, point visé.
Les deux topics de course sont facultatifs : sans eux, la page marche comme avant.

Lancement sur le Pi, pendant que bringup tourne :
    python3 ~/ros2_ws/src/AU516/au516_nav/tools/slam_web.py            # port 8001
    python3 .../slam_web.py 8080                                         # autre port
Puis, depuis le PC connecté au WiFi de la voiture : http://192.168.5.1:8001

Mode démo, sans ROS ni voiture (piste, trajectoire et course factices) :
    python slam_web.py --demo            # puis http://localhost:8001
"""

import base64
import bisect
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, String
    from tf2_ros import Buffer, TransformListener
except ImportError:  # PC sans ROS : seul le mode --demo est possible
    rclpy = None
    Node = object

PAGE = r"""<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8"><title>AU516 - SLAM en direct</title>
<style>
 body{margin:0;font-family:system-ui,sans-serif;background:#1e1e1e;color:#ddd}
 #bar{display:flex;gap:18px;align-items:center;padding:8px 12px;font-size:14px;flex-wrap:wrap}
 #bar b{color:#fff} canvas{display:block;background:#555;cursor:grab}
 .st{padding:2px 8px;border-radius:6px;background:#333}
 button,label{font-size:13px}
</style></head><body>
<div id="bar">
 <span>État : <b id="state" class="st">?</b></span>
 <span>θ_cible : <b id="theta">-</b></span>
 <span>Position : <b id="pose">-</b></span>
 <span>Carte : <b id="mapinfo">-</b></span>
 <span>Phase : <b id="phase" class="st">-</b></span>
 <span>Tours : <b id="laps">-</b></span>
 <span>Temps : <b id="laptimes">-</b></span>
 <span>Prévu : <b id="prevu">-</b></span>
 <label><input type="checkbox" id="showplan" checked> trajectoire</label>
 <label><input type="checkbox" id="follow" checked> suivre la voiture</label>
 <button id="clear">effacer la trace</button>
 <span id="age" style="color:#999"></span>
</div>
<canvas id="c"></canvas>
<script>
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
let S=60,cx=0,cy=0,map=null,mapImg=null,mapVer=-1,st=null,drag=null,plan=null,planVer=-1;
function resize(){cv.width=innerWidth;cv.height=innerHeight-document.getElementById('bar').offsetHeight;draw();}
addEventListener('resize',resize);
const W2S=(x,y)=>[cv.width/2+(x-cx)*S,cv.height/2-(y-cy)*S];
cv.onwheel=e=>{e.preventDefault();S*=e.deltaY<0?1.15:1/1.15;S=Math.max(5,Math.min(600,S));draw();};
cv.onmousedown=e=>{drag=[e.clientX,e.clientY,cx,cy];document.getElementById('follow').checked=false;};
onmouseup=()=>drag=null;
onmousemove=e=>{if(!drag)return;cx=drag[2]-(e.clientX-drag[0])/S;cy=drag[3]+(e.clientY-drag[1])/S;draw();};
document.getElementById('clear').onclick=()=>fetch('/clear');
function buildMap(m){
 const raw=atob(m.data),w=m.w,h=m.h,c=document.createElement('canvas');c.width=w;c.height=h;
 const g=c.getContext('2d'),im=g.createImageData(w,h);
 for(let j=0;j<h;j++)for(let i=0;i<w;i++){
  let v=raw.charCodeAt(j*w+i);if(v>127)v-=256;
  const k=((h-1-j)*w+i)*4;let col=v<0?110:(v>=65?20:(v<=25?235:150));
  im.data[k]=im.data[k+1]=im.data[k+2]=col;im.data[k+3]=255;}
 g.putImageData(im,0,0);mapImg=c;map=m;}
// ---- Trajectoire du tour rapide (/plan.json) ----
const num=v=>typeof v==='number'&&isFinite(v);
const NB=14; // nombre de paliers de couleur pour la vitesse
const VC=[[13,8,135],[126,3,168],[204,71,120],[248,149,64],[240,249,33]]; // lent → rapide
function vcol(t){t=Math.max(0,Math.min(1,t))*(VC.length-1);const i=Math.min(VC.length-2,Math.floor(t)),f=t-i,a=VC[i],b=VC[i+1];
 return 'rgb('+a.map((c,k)=>Math.round(c+(b[k]-c)*f)).join(',')+')';}
const PHC={DISCOVER:'#444c56',PLANNING:'#1f6feb',RACE:'#238636',FALLBACK:'#bd561d',FINISHED:'#8957e5'};
// Prépare le plan une fois : points valides, tronçons de même couleur, flèches de sens.
function prepPlan(p){
 const segs=[];let vmax=0.78;
 for(const sg of(Array.isArray(p.segments)?p.segments:[])){
  if(!sg||typeof sg!=='object')continue;
  const X=Array.isArray(sg.x)?sg.x:[],Y=Array.isArray(sg.y)?sg.y:[],V=Array.isArray(sg.v)?sg.v:[],pts=[];
  for(let i=0;i<Math.min(X.length,Y.length);i++)if(num(X[i])&&num(Y[i]))pts.push([X[i],Y[i],num(V[i])?V[i]:null]);
  pts.forEach(q=>{if(q[2]!==null)vmax=Math.max(vmax,q[2]);});
  if(pts.length>=2)segs.push({gear:sg.gear<0?-1:1,pts});}
 for(const sg of segs){
  const P=sg.pts,runs=[],arrows=[];let d=0,nextA=0.3,cur=null;
  for(let i=1;i<P.length;i++){
   const v=P[i-1][2]!==null&&P[i][2]!==null?(P[i-1][2]+P[i][2])/2:null;
   const k=v===null?-1:Math.min(NB-1,Math.max(0,Math.floor(v/vmax*NB)));
   if(!cur||cur.k!==k){cur={k,i0:i-1,i1:i,d0:d};runs.push(cur);}else cur.i1=i;
   const L=Math.hypot(P[i][0]-P[i-1][0],P[i][1]-P[i-1][1]);
   if(d+L>=nextA&&L>0){arrows.push([P[i][0],P[i][1],Math.atan2(P[i][1]-P[i-1][1],P[i][0]-P[i-1][0])]);nextA+=0.6;}
   d+=L;}
  sg.runs=runs;sg.arrows=arrows;}
 const s=p.start,l=p.line;
 return{segs,vmax,stats:p.stats&&typeof p.stats==='object'?p.stats:{},
  start:s&&num(s.x)&&num(s.y)?[s.x,s.y,num(s.yaw)?s.yaw:null]:null,
  line:Array.isArray(l)&&l.length===2&&l.every(q=>Array.isArray(q)&&num(q[0])&&num(q[1]))?l:null};}
function poly(P,i0,i1){ctx.beginPath();for(let i=i0;i<=i1;i++){const[a,b]=W2S(P[i][0],P[i][1]);i===i0?ctx.moveTo(a,b):ctx.lineTo(a,b);}}
function chevron(a,b,h,col,w){ // petite flèche à l'écran (y vers le bas), cap h en radians (repère map)
 const u0=Math.cos(h),u1=-Math.sin(h),n0=-u1,n1=u0;
 ctx.strokeStyle=col;ctx.lineWidth=w;ctx.beginPath();ctx.moveTo(a-4*u0+5*n0,b-4*u1+5*n1);
 ctx.lineTo(a+5*u0,b+5*u1);ctx.lineTo(a-4*u0-5*n0,b-4*u1-5*n1);ctx.stroke();}
const showPlan=()=>plan&&document.getElementById('showplan').checked;
function drawPlan(){
 if(!showPlan())return;
 ctx.save();ctx.lineJoin='round';ctx.lineCap='butt';
 if(plan.line){const[[x1,y1],[x2,y2]]=plan.line,[a1,b1]=W2S(x1,y1),[a2,b2]=W2S(x2,y2); // ligne de départ en damier
  ctx.lineWidth=6;ctx.strokeStyle='#fff';ctx.beginPath();ctx.moveTo(a1,b1);ctx.lineTo(a2,b2);ctx.stroke();
  ctx.setLineDash([6,6]);ctx.strokeStyle='#111';ctx.stroke();ctx.setLineDash([]);
  ctx.fillStyle='#fff';ctx.font='12px system-ui';ctx.fillText('départ',Math.max(a1,a2)+8,Math.min(b1,b2)+4);}
 for(const sg of plan.segs){
  const P=sg.pts;ctx.setLineDash(sg.gear<0?[9,6]:[]); // marche arrière en pointillés
  ctx.lineDashOffset=0;ctx.strokeStyle='rgba(0,0,0,.6)';ctx.lineWidth=7;poly(P,0,P.length-1);ctx.stroke();
  ctx.lineWidth=4;
  for(const r of sg.runs){ctx.strokeStyle=r.k<0?'#9a9a9a':vcol((r.k+.5)/NB);ctx.lineDashOffset=r.d0*S;poly(P,r.i0,r.i1);ctx.stroke();}
  ctx.setLineDash([]);
  for(const[x,y,h]of sg.arrows){const[a,b]=W2S(x,y);chevron(a,b,h,'rgba(0,0,0,.7)',4);chevron(a,b,h,'#fff',1.5);}}
 if(plan.start){const[x,y,t]=plan.start,[a,b]=W2S(x,y); // pose de départ prévue
  ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.beginPath();ctx.arc(a,b,6,0,2*Math.PI);ctx.stroke();
  if(t!==null){const[c,d]=W2S(x+0.25*Math.cos(t),y+0.25*Math.sin(t));ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(c,d);ctx.stroke();}}
 ctx.restore();}
function drawTarget(){
 const rc=st&&st.race;if(!rc||!Array.isArray(rc.target)||!num(rc.target[0])||!num(rc.target[1])||st.race_age>2)return;
 const[a,b]=W2S(rc.target[0],rc.target[1]);
 if(st.pose){const[c,d]=W2S(st.pose[0],st.pose[1]);ctx.strokeStyle='rgba(0,229,255,.6)';ctx.lineWidth=1.5;
  ctx.setLineDash([4,4]);ctx.beginPath();ctx.moveTo(c,d);ctx.lineTo(a,b);ctx.stroke();ctx.setLineDash([]);}
 ctx.strokeStyle='#00e5ff';ctx.lineWidth=2.5;ctx.beginPath();ctx.arc(a,b,7,0,2*Math.PI);ctx.stroke();
 ctx.beginPath();ctx.moveTo(a-11,b);ctx.lineTo(a+11,b);ctx.moveTo(a,b-11);ctx.lineTo(a,b+11);ctx.stroke();}
function drawLegend(){
 if(!showPlan())return;
 const w=200,x=12,y=cv.height-66;ctx.save();
 ctx.fillStyle='rgba(20,20,20,.85)';ctx.fillRect(x,y,w+24,56);
 for(let i=0;i<w;i++){ctx.fillStyle=vcol(i/(w-1));ctx.fillRect(x+12+i,y+8,1,10);}
 ctx.fillStyle='#ddd';ctx.font='11px system-ui';ctx.textAlign='left';ctx.fillText('0',x+12,y+31);
 ctx.textAlign='right';ctx.fillText(plan.vmax.toFixed(2)+' m/s',x+12+w,y+31);
 ctx.textAlign='center';ctx.fillText('vitesse visée',x+12+w/2,y+31);
 ctx.textAlign='left';ctx.setLineDash([9,6]);ctx.strokeStyle='#ccc';ctx.lineWidth=3;
 ctx.beginPath();ctx.moveTo(x+12,y+44);ctx.lineTo(x+54,y+44);ctx.stroke();ctx.setLineDash([]);
 ctx.fillText('marche arrière',x+62,y+48);ctx.restore();}
function draw(){
 ctx.fillStyle='#555';ctx.fillRect(0,0,cv.width,cv.height);
 if(mapImg){const[x0,y1]=W2S(map.ox,map.oy+map.h*map.res);ctx.imageSmoothingEnabled=false;
  ctx.drawImage(mapImg,x0,y1,map.w*map.res*S,map.h*map.res*S);}
 ctx.strokeStyle='rgba(255,255,255,.12)';ctx.lineWidth=1;
 const g0=Math.floor(cx-cv.width/2/S),g1=Math.ceil(cx+cv.width/2/S),h0=Math.floor(cy-cv.height/2/S),h1=Math.ceil(cy+cv.height/2/S);
 for(let i=g0;i<=g1;i++){const[a]=W2S(i,0);ctx.beginPath();ctx.moveTo(a,0);ctx.lineTo(a,cv.height);ctx.stroke();}
 for(let j=h0;j<=h1;j++){const[,b]=W2S(0,j);ctx.beginPath();ctx.moveTo(0,b);ctx.lineTo(cv.width,b);ctx.stroke();}
 drawPlan();drawLegend();
 if(!st)return;
 if(st.trail.length>1){ctx.strokeStyle='#3fb950';ctx.lineWidth=2;ctx.beginPath();
  st.trail.forEach((p,i)=>{const[a,b]=W2S(p[0],p[1]);i?ctx.lineTo(a,b):ctx.moveTo(a,b);});ctx.stroke();}
 ctx.fillStyle='#ff4d4d';st.scan.forEach(p=>{const[a,b]=W2S(p[0],p[1]);ctx.fillRect(a-1.5,b-1.5,3,3);});
 if(st.pose){const[x,y,t]=st.pose,c=Math.cos(t),s=Math.sin(t);
  const body=[[-0.06,0.1],[0.30,0.1],[0.30,-0.1],[-0.06,-0.1]].map(([u,v])=>W2S(x+u*c-v*s,y+u*s+v*c));
  ctx.fillStyle='rgba(56,139,253,.55)';ctx.strokeStyle='#58a6ff';ctx.lineWidth=2;ctx.beginPath();
  body.forEach(([a,b],i)=>i?ctx.lineTo(a,b):ctx.moveTo(a,b));ctx.closePath();ctx.fill();ctx.stroke();
  const[ax,ay]=W2S(x+0.08*c,y+0.08*s);
  if(st.theta!==null){const tt=t+st.theta*Math.PI/180,[bx,by]=W2S(x+0.08*c+0.6*Math.cos(tt),y+0.08*s+0.6*Math.sin(tt));
   ctx.strokeStyle='#f2cc60';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(ax,ay);ctx.lineTo(bx,by);ctx.stroke();}}
 drawTarget();
}
function showRace(){ // en-tête : phase, tours, temps de chaque tour, temps prévu
 const rc=st.race&&typeof st.race==='object'?st.race:null,ph=document.getElementById('phase');
 const old=rc&&st.race_age>2;
 ph.textContent=rc?(rc.phase||'?')+(old?' (ancien)':''):'-';
 ph.style.background=rc&&!old?(PHC[rc.phase]||'#333'):'#333';
 document.getElementById('laps').textContent=rc&&num(rc.laps)?rc.laps:'-';
 const lt=rc&&Array.isArray(rc.lap_times)?rc.lap_times:[];
 document.getElementById('laptimes').textContent=lt.length?lt.map((t,i)=>`T${i+1} ${num(t)?t.toFixed(2)+' s':'?'}`).join(' · '):'-';
 const s=plan?plan.stats:{},pv=document.getElementById('prevu');
 pv.textContent=num(s.temps_prevu_s)?s.temps_prevu_s.toFixed(2)+' s'+(num(s.longueur_m)?` (${s.longueur_m.toFixed(1)} m`+
  (num(s.changements_de_sens)?`, ${s.changements_de_sens} chgt de sens)`:')'):''):(plan?'?':'pas de plan');
 pv.title=num(s.calcul_s)?`plan calculé en ${s.calcul_s.toFixed(2)} s`:'';}
async function tick(){
 try{const r=await fetch('/state.json');st=await r.json();
  if(st.map_version!==mapVer&&st.map_version>=0){const m=await (await fetch('/map.json')).json();buildMap(m);mapVer=m.version;}
  const pver=num(st.plan_version)?st.plan_version:-1; // plan rechargé seulement quand sa version change
  if(pver<0){plan=null;planVer=-1;}
  else if(pver!==planVer){try{const p=await (await fetch('/plan.json')).json();
   if(num(p.plan_version)&&p.plan_version>=0){plan=prepPlan(p);planVer=p.plan_version;}}catch(e){console.warn('plan illisible',e);}}
  showRace();
  if(cv.height!==innerHeight-document.getElementById('bar').offsetHeight)resize(); // l'en-tête a changé de hauteur
  if(st.pose&&document.getElementById('follow').checked){cx=st.pose[0];cy=st.pose[1];}
  document.getElementById('state').textContent=st.state||'?';
  document.getElementById('theta').textContent=st.theta===null?'-':st.theta.toFixed(1)+'°';
  document.getElementById('pose').textContent=st.pose?`x=${st.pose[0].toFixed(2)} y=${st.pose[1].toFixed(2)} cap=${(st.pose[2]*180/Math.PI).toFixed(0)}° (${st.frame})`:'pas de TF';
  document.getElementById('mapinfo').textContent=map?`${(map.w*map.res).toFixed(1)}×${(map.h*map.res).toFixed(1)} m`:'en attente de /map';
  document.getElementById('age').textContent='';
 }catch(e){document.getElementById('age').textContent='connexion perdue…';}
 draw();setTimeout(tick,250);}
resize();tick();
</script></body></html>"""


class SlamWeb(Node):
    def __init__(self):
        super().__init__('slam_web')
        self.lock = threading.Lock()
        self.map_msg, self.map_version, self.map_cache = None, -1, None
        self.scan, self.state, self.theta = None, None, None
        self.trail = []
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/nav/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(
            Float32, '/nav/theta_target', lambda m: setattr(self, 'theta', float(m.data)), 10
        )
        # Course (facultatif) : plan du tour rapide (publié une fois, latché) et état à 10 Hz.
        # numéros de plan propres à ce démarrage (une page restée ouverte d'un démarrage précédent
        # recharge quand même le premier plan)
        self.plan_seq, self.plan_cache = int(time.time()) % 1000000 * 100, None
        self.race, self.race_t = None, 0.0
        self.create_subscription(String, '/nav/race_plan', self.plan_cb, map_qos)
        self.create_subscription(String, '/nav/race_status', self.race_cb, 10)

    def plan_cb(self, m):
        try:
            plan = json.loads(m.data)
            if not isinstance(plan, dict):
                raise ValueError('pas un objet JSON')
        except ValueError as e:
            self.get_logger().warn(f'/nav/race_plan illisible : {e}')
            return
        with self.lock:
            # Numéro local : la page ne recharge le plan que quand il change
            # (même si local_navigator redémarre et repart de version 0).
            self.plan_seq += 1
            plan['plan_version'] = self.plan_seq
            self.plan_cache = json.dumps(plan)

    def race_cb(self, m):
        try:
            race = json.loads(m.data)
            if not isinstance(race, dict):
                raise ValueError('pas un objet JSON')
        except ValueError:
            return
        self.race, self.race_t = race, time.monotonic()

    def plan_json(self):
        with self.lock:
            return self.plan_cache or '{"plan_version": -1}'

    def map_cb(self, m):
        with self.lock:
            self.map_msg = m
            self.map_version += 1
            self.map_cache = None

    def scan_cb(self, m):
        self.scan = m

    def lookup(self, child):
        for frame in ('map', 'odom'):
            try:
                t = self.tf.lookup_transform(frame, child, Time()).transform
            except Exception:
                continue
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return frame, (t.translation.x, t.translation.y, yaw)
        return None, None

    def state_json(self):
        frame, pose = self.lookup('base_link')
        self.trail = add_trail(self.trail, pose)
        pts = []
        s = self.scan
        if s is not None:
            _, lp = self.lookup(s.header.frame_id or 'laser')
            if lp is not None:
                lx, ly, lt = lp
                for i in range(0, len(s.ranges), 2):
                    r = s.ranges[i]
                    if not (math.isfinite(r) and s.range_min <= r <= s.range_max):
                        continue
                    a = lt + s.angle_min + i * s.angle_increment
                    pts.append([round(lx + r * math.cos(a), 3), round(ly + r * math.sin(a), 3)])
        return {
            'frame': frame,
            'pose': None if pose is None else [round(v, 4) for v in pose],
            'trail': self.trail,
            'scan': pts,
            'state': self.state,
            'theta': self.theta,
            'map_version': self.map_version,
            'plan_version': self.plan_seq if self.plan_cache else -1,
            'race': self.race,
            'race_age': None if self.race is None else round(time.monotonic() - self.race_t, 1),
        }

    def map_json(self):
        with self.lock:
            m = self.map_msg
            if m is None:
                return {'version': -1}
            if self.map_cache is None:
                raw = bytes((v + 256) % 256 for v in m.data)
                self.map_cache = {
                    'version': self.map_version,
                    'w': m.info.width,
                    'h': m.info.height,
                    'res': m.info.resolution,
                    'ox': m.info.origin.position.x,
                    'oy': m.info.origin.position.y,
                    'data': base64.b64encode(raw).decode(),
                }
            return self.map_cache


def add_trail(trail, pose):
    """Ajoute la pose à la trace si la voiture a bougé de plus de 2 cm (5000 points max)."""
    if pose is not None and (
        not trail or math.hypot(pose[0] - trail[-1][0], pose[1] - trail[-1][1]) > 0.02
    ):
        trail.append([round(pose[0], 3), round(pose[1], 3)])
        trail = trail[-5000:]
    return trail


# --------------------------------------------------------------------------------------
# Mode démo (--demo) : piste ovale, plan et course factices, sans ROS.
# Sert à vérifier la page sur un PC. Déroulé : 0-4 s rien (ni plan ni statut),
# 4-7 s PLANNING sans plan, puis RACE le long du plan (3 tours), puis FINISHED.
# Un bloc d'obstacle en (0 ; 1,2) sur la ligne droite du haut sert de repère :
# la trajectoire doit le contourner par l'extérieur (côté y > 1,5).
# --------------------------------------------------------------------------------------
R_DEMO = 1.5  # rayon des virages de la ligne médiane (m)


def demo_centre(s):
    """Point de la ligne médiane de l'ovale à l'abscisse curviligne s (sens trigo)."""
    per = 8 + 2 * math.pi * R_DEMO
    s %= per
    arc = math.pi * R_DEMO
    if s < 4:
        return -2 + s, -R_DEMO
    s -= 4
    if s < arc:
        a = -math.pi / 2 + s / R_DEMO
        return 2 + R_DEMO * math.cos(a), R_DEMO * math.sin(a)
    s -= arc
    if s < 4:
        x = 2 - s
        # écart autour de l'obstacle, maximal en x = 0
        dy = 0.3 * 0.5 * (1 + math.cos(math.pi * x)) if abs(x) < 1 else 0.0
        return x, R_DEMO + dy
    s -= 4
    a = math.pi / 2 + s / R_DEMO
    return -2 + R_DEMO * math.cos(a), R_DEMO * math.sin(a)


def demo_speeds(pts, vmax, a_lat=0.35, a_long=0.6):
    """Vitesse visée : limite en virage (a_lat) puis rampes d'accélération, arrêt aux bouts."""
    n = len(pts)
    v = [vmax] * n
    for i in range(1, n - 1):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[i + 1]
        a = math.hypot(x1 - x0, y1 - y0)
        b = math.hypot(x2 - x1, y2 - y1)
        c = math.hypot(x2 - x0, y2 - y0)
        cross = abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0))
        k = 2 * cross / max(a * b * c, 1e-9)
        if k > 1e-6:
            v[i] = min(vmax, math.sqrt(a_lat / k))
    v[0] = v[-1] = 0.0
    for rng in (range(1, n), range(n - 2, -1, -1)):
        for i in rng:
            j = i - 1 if rng.step == 1 else i + 1
            d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
            v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * a_long * d))
    return v


def demo_plan():
    step = 0.03
    per = 8 + 2 * math.pi * R_DEMO
    # 1) marche avant : un tour complet depuis x = -1 jusqu'à x = 0 en bas
    s0, s1 = 1.0, 1.0 + per + 1.0
    fwd = [demo_centre(s0 + i * step) for i in range(int((s1 - s0) / step) + 1)]
    # 2) marche arrière : recule vers (-0,5 ; -1,25)
    rev = [(-0.5 * u, -R_DEMO + 0.25 * u * u) for u in (i / 20 for i in range(21))]
    # 3) marche avant : repart vers la ligne droite
    fw2 = [
        (-0.5 + 1.3 * u, -1.25 - 0.25 * (3 * u * u - 2 * u ** 3))
        for u in (i / 45 for i in range(46))
    ]
    segs, longueur, temps = [], 0.0, 0.0
    for gear, pts, vm in ((1, fwd, 0.78), (-1, rev, 0.3), (1, fw2, 0.5)):
        v = demo_speeds(pts, vm)
        for i in range(1, len(pts)):
            d = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            longueur += d
            temps += d / max(0.5 * (v[i] + v[i - 1]), 0.02)
        segs.append({
            'gear': gear,
            'x': [round(p[0], 3) for p in pts],
            'y': [round(p[1], 3) for p in pts],
            'v': [round(x, 3) for x in v],
        })
    return {
        'version': 1,
        'frame': 'map',
        'segments': segs,
        'start': {'x': -1.0, 'y': -R_DEMO, 'yaw': 0.0},
        'line': [[-1.0, -R_DEMO - 0.55], [-1.0, -R_DEMO + 0.55]],
        'stats': {
            'longueur_m': round(longueur, 2),
            'temps_prevu_s': round(temps, 2),
            'changements_de_sens': 2,
            'calcul_s': 1.84,
        },
    }


def demo_map():
    res, ox, oy, w, h = 0.05, -4.5, -3.0, 180, 120
    raw = bytearray()
    for j in range(h):
        y = oy + (j + 0.5) * res
        for i in range(w):
            x = ox + (i + 0.5) * res
            if abs(x) <= 2:
                d = abs(abs(y) - R_DEMO)
            else:
                d = abs(math.hypot(x - math.copysign(2, x), y) - R_DEMO)
            if -0.25 <= x <= 0.25 and 1.0 <= y <= 1.35:  # obstacle repère
                v = 100
            elif d < 0.55:
                v = 0
            elif d < 0.65:
                v = 100
            else:
                v = -1
            raw.append(v % 256)
    return {
        'version': 0, 'w': w, 'h': h, 'res': res, 'ox': ox, 'oy': oy,
        'data': base64.b64encode(bytes(raw)).decode(),
    }


class DemoWeb:
    """Remplace le nœud ROS pour le mode --demo (mêmes méthodes, même JSON)."""

    T_PLAN, T_RACE, PAUSE, N_TOURS = 4.0, 7.0, 1.5, 3

    def __init__(self):
        self.t0 = time.monotonic()
        self.trail = []
        self.map = demo_map()
        plan = demo_plan()
        plan['plan_version'] = 0
        self.plan = plan
        self.plan_str = json.dumps(plan)
        # chemin chronométré : (t, x, y, cap de la voiture)
        self.ts, self.poses = [], []
        t = 0.0
        for sg in plan['segments']:
            xs, ys, vs = sg['x'], sg['y'], sg['v']
            for i in range(len(xs)):
                if i:
                    d = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
                    t += d / max(0.5 * (vs[i] + vs[i - 1]), 0.02)
                k = min(i + 1, len(xs) - 1)
                k0 = k - 1
                yaw = math.atan2(ys[k] - ys[k0], xs[k] - xs[k0])
                if sg['gear'] < 0:
                    yaw += math.pi  # en marche arrière, l'avant regarde à l'opposé du mouvement
                self.ts.append(t)
                self.poses.append((xs[i], ys[i], math.atan2(math.sin(yaw), math.cos(yaw))))
        self.T = t

    def plan_json(self):
        t = time.monotonic() - self.t0
        return self.plan_str if t >= self.T_RACE else '{"plan_version": -1}'

    def map_json(self):
        return self.map

    def state_json(self):
        t = time.monotonic() - self.t0
        start = (-1.0, -R_DEMO, 0.0)
        race, pose = None, start
        if t >= self.T_PLAN:
            race = {'phase': 'PLANNING', 'laps': 1, 'lap_times': [21.37], 'target': None}
        if t >= self.T_RACE:
            tr = t - self.T_RACE
            lap = int(tr // (self.T + self.PAUSE))
            times = [21.37] + [round(self.T + 0.13 * (k + 1), 2) for k in range(min(lap, self.N_TOURS))]
            if lap >= self.N_TOURS:
                race = {'phase': 'FINISHED', 'laps': 1 + self.N_TOURS, 'lap_times': times, 'target': None}
                pose = self.poses[-1]
            else:
                tl = min(tr - lap * (self.T + self.PAUSE), self.T)
                i = min(bisect.bisect_left(self.ts, tl), len(self.poses) - 1)
                pose = self.poses[i]
                j = min(i + 15, len(self.poses) - 1)  # point visé ≈ 45 cm devant
                race = {'phase': 'RACE', 'laps': 1 + lap, 'lap_times': times,
                        'target': [self.poses[j][0], self.poses[j][1]]}
        self.trail = add_trail(self.trail, pose)
        return {
            'frame': 'map',
            'pose': [round(v, 4) for v in pose],
            'trail': self.trail,
            'scan': [],
            'state': 'DEMO',
            'theta': None,
            'map_version': 0,
            'plan_version': 0 if t >= self.T_RACE else -1,
            'race': race,
            'race_age': None if race is None else 0.1,
        }


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, ctype):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path.startswith('/state.json'):
                self.send(json.dumps(node.state_json()), 'application/json')
            elif self.path.startswith('/map.json'):
                self.send(json.dumps(node.map_json()), 'application/json')
            elif self.path.startswith('/plan.json'):
                self.send(node.plan_json(), 'application/json')
            elif self.path.startswith('/clear'):
                node.trail = []
                self.send('ok', 'text/plain')
            else:
                self.send(PAGE, 'text/html; charset=utf-8')

    return Handler


def main():
    args = sys.argv[1:]
    demo = '--demo' in args
    ports = [a for a in args if a.isdigit()]
    port = int(ports[0]) if ports else 8001
    if demo:
        server = ThreadingHTTPServer(('0.0.0.0', port), make_handler(DemoWeb()))
        print(f'Démo SLAM : http://localhost:{port}  (Ctrl+C pour arrêter)')
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        return
    if rclpy is None:
        sys.exit('ROS 2 introuvable : lancer sur le Pi, ou utiliser --demo sur le PC.')
    rclpy.init()
    node = SlamWeb()
    server = ThreadingHTTPServer(('0.0.0.0', port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'SLAM en direct : http://<ip du Pi>:{port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
