#!/usr/bin/env python3
"""slam_web.py : carte SLAM en direct dans un navigateur (remplace RViz quand il ne marche pas).

Affiche, vu du dessus et dans le repère `map` :
  - la carte de SLAM Toolbox (/map) : gris = inconnu, blanc = libre, noir = obstacle ;
  - la voiture (TF map -> base_link) et sa trace ;
  - le scan LiDAR courant (TF map -> laser) ;
  - l'état du navigateur (/nav/state) et θ_cible (/nav/theta_target, en degrés).

Lancement sur le Pi, pendant que bringup tourne :
    python3 ~/ros2_ws/src/AU516/au516_nav/tools/slam_web.py            # port 8001
    python3 .../slam_web.py 8080                                         # autre port
Puis, depuis le PC connecté au WiFi de la voiture : http://192.168.5.1:8001
"""

import base64
import json
import math
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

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
 <label><input type="checkbox" id="follow" checked> suivre la voiture</label>
 <button id="clear">effacer la trace</button>
 <span id="age" style="color:#999"></span>
</div>
<canvas id="c"></canvas>
<script>
const cv=document.getElementById('c'),ctx=cv.getContext('2d');
let S=60,cx=0,cy=0,map=null,mapImg=null,mapVer=-1,st=null,drag=null;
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
function draw(){
 ctx.fillStyle='#555';ctx.fillRect(0,0,cv.width,cv.height);
 if(mapImg){const[x0,y1]=W2S(map.ox,map.oy+map.h*map.res);ctx.imageSmoothingEnabled=false;
  ctx.drawImage(mapImg,x0,y1,map.w*map.res*S,map.h*map.res*S);}
 ctx.strokeStyle='rgba(255,255,255,.12)';ctx.lineWidth=1;
 const g0=Math.floor(cx-cv.width/2/S),g1=Math.ceil(cx+cv.width/2/S),h0=Math.floor(cy-cv.height/2/S),h1=Math.ceil(cy+cv.height/2/S);
 for(let i=g0;i<=g1;i++){const[a]=W2S(i,0);ctx.beginPath();ctx.moveTo(a,0);ctx.lineTo(a,cv.height);ctx.stroke();}
 for(let j=h0;j<=h1;j++){const[,b]=W2S(0,j);ctx.beginPath();ctx.moveTo(0,b);ctx.lineTo(cv.width,b);ctx.stroke();}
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
}
async function tick(){
 try{const r=await fetch('/state.json');st=await r.json();
  if(st.map_version!==mapVer&&st.map_version>=0){const m=await (await fetch('/map.json')).json();buildMap(m);mapVer=m.version;}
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
        if pose is not None:
            if not self.trail or math.hypot(
                pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]
            ) > 0.02:
                self.trail.append([round(pose[0], 3), round(pose[1], 3)])
                self.trail = self.trail[-5000:]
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
            elif self.path.startswith('/clear'):
                node.trail = []
                self.send('ok', 'text/plain')
            else:
                self.send(PAGE, 'text/html; charset=utf-8')

    return Handler


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8001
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
