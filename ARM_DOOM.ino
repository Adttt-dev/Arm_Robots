#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

Adafruit_PWMServoDriver pca(0x40);
WebServer server(80);
Preferences pref;

#define JML 4

// ================= SERVO 180 (ch1..ch3) =================
#define US_MIN 600
#define US_MAX 2400
const float VMAX = 90.0;          // kecepatan manual (derajat/detik)
const float AMAX = 180.0;
const float VMAX_TUGAS = 75.0;    // kecepatan lengan saat ambil & taruh (derajat/detik)
const float AMAX_TUGAS = 250.0;   // percepatan lengan saat ambil & taruh

// ============ GEOMETRI LENGAN (SAMA DENGAN SIMULASI) ============
// Ukur lengan aslimu (satuan bebas, mm lebih bagus) lalu ganti angka ini.
const float G_H  = 70;     // tinggi sumbu bahu (ch1) dari lantai
const float G_L1 = 80;     // panjang lengan atas (bahu -> siku)
const float G_L2 = 107;    // panjang lengan bawah + capit (siku -> ujung capit)
const float G_D0 = 52;     // jarak titik radar terdekat (tengah) dari sumbu base
const float G_D1 = 150;    // jarak titik radar terjauh (tepi) dari sumbu base
const float G_ZB = 6;      // tinggi ujung capit saat mengambil (di lantai/blok)
const float G_ZL = 24;     // tinggi ujung capit saat diangkat (di atas blok)
const int   CH1_FAR = 42;  // nilai ch1 saat titik terjauh (batas depan)

// Capit (ch3): 0 = BUKA, 57.7 = TUTUP. Cek dengan tombol TES CAPIT di web; kalau terbalik, tukar dua angka ini.
const int CAPIT_BUKA  = 0;
const float CAPIT_TUTUP = 57.7;
const uint32_t JEDA_CAPIT = 350;   // tunggu capit menjepit barang sebelum diangkat
const uint32_t JEDA_LEPAS = 250;   // tunggu capit terbuka penuh sebelum lengan diangkat

// Sambungan antar-tahap: tahap berikutnya dimulai sebelum gerakan sebelumnya benar-benar berhenti,
// jadi gerakan menyambung mulus (tanpa berhenti-jalan). Satuan derajat.
const float TOL_SAMBUNG   = 4.0;   // lengan hampir sampai -> lanjut (angkat / turun)
const float TOL_PUTAR     = 10.0;  // lengan hampir di netral -> base mulai berputar
const float TOL_BASE      = 6.0;   // base hampir sampai -> lengan mulai memanjang
const float TOL_CAPIT     = 5.0;   // capit hampir terbuka sebelum lengan turun
const float SKALA_TURUN   = 0.6;   // pelankan saat menurunkan ke barang / lantai (1.0 = tidak dipelankan)
float skala = 1.0f;

// Batas gerak servo (derajat)      ch1   ch2   ch3
const int BATAS_MIN[3] = {  42,    0,    0 };
const float BATAS_MAX[3] = { 135,   80,   57.7 };
const int BELAKANG[3]  = { 125,    0, CAPIT_TUTUP };   // pose istirahat

// ================= BASE 180 (ch0, servo posisi) =================
const float BASE_V_TUGAS = 110.0;  // kecepatan base saat ambil & taruh (derajat/detik)
const float BASE_A_TUGAS = 260.0;
const float BASE_MIN_DEG = 5.0;    // jangan sampai mentok ujung servo (mentok = berdengung)
const float BASE_MAX_DEG = 175.0;
// Sudut servo base saat menghadap depan disimpan di memori (tombol SET TITIK DEPAN), awalnya 90.

// WiFi Access Point
const char* AP_SSID = "ARM_DOOOM";
const char* AP_PASS = "12345678";

// ================= STATE =================
float posNow[JML]    = {0, 125, 0, 0};
float posTarget[JML] = {0, 125, 0, 0};
float vel[JML]       = {0, 0, 0, 0};
float outPos[JML]    = {0, 125, 0, 0};   // posisi keluaran ke PWM (sudah dihaluskan)
float outVel[JML]    = {0, 0, 0, 0};
bool  aktif[JML]     = {false, false, false, false};
bool  melepas        = false;
int   lastTick[JML]  = {-1, -1, -1, -1};

// base 180 (servo posisi)
float bPos = 90, bTgt = 90, bVel = 0;
int   baseDepan = 90;          // sudut servo saat lengan menghadap depan (tersimpan)
int   baseArah = -1;         // arah putar base: 1 atau -1 (tombol BALIK KIRI-KANAN di web, tersimpan)
float bOut = 90, bOutVel = 0;  // posisi keluaran base (sudah dihaluskan)
bool  baseAktif = false;
bool  baseGoing = false;       // true selama base masih bergerak

bool     tugas = false, bawa = false;
uint8_t  tahap = 0;
float    A1 = 0, R1 = 0, A2 = 0, R2 = 0;
uint32_t tTunggu = 0;
float    S_FAR = 0, E_FAR = 0;

// ================= HALAMAN WEB =================
const char HALAMAN[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang="id"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Arm</title>
<style>
:root{--bg:#f6f7f5;--fg:#1c2a20;--mut:#667;--card:#fff;--bd:#d5dad3;--rad:#0b1a10;--acc:#2e9e55}
@media (prefers-color-scheme:dark){:root{--bg:#121512;--fg:#e6ece7;--mut:#99a;--card:#1b201c;--bd:#333b34;--rad:#07110b;--acc:#46c478}}
body{margin:0;background:var(--bg);color:var(--fg);font-family:system-ui,sans-serif}
.w{max-width:760px;margin:auto;padding:14px}
h1{font-size:20px;margin:0 0 4px}
.g{display:grid;grid-template-columns:1fr 1fr;gap:12px}
@media(max-width:620px){.g{grid-template-columns:1fr}}
.c{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px;margin-bottom:12px}
.c h2{font-size:12px;margin:0 0 8px;color:var(--mut);text-transform:uppercase;letter-spacing:.04em}
canvas{width:100%;display:block;touch-action:none}
#cv{background:var(--rad);border-radius:50%}
.r{display:flex;gap:8px;margin-top:8px;flex-wrap:wrap}
button{flex:1;min-width:90px;padding:12px;font-size:14px;border-radius:8px;border:1px solid var(--bd);background:var(--card);color:var(--fg);cursor:pointer}
button.on{outline:3px solid var(--fg)}
.A{background:#e55;color:#fff;border:0}.T{background:#38c;color:#fff;border:0}
.go{background:var(--acc);color:#fff;border:0;font-weight:700}.st{background:#d33;color:#fff;border:0}
.hm{background:#f1b21b;color:#000;border:0;font-weight:700}
input[type=range]{width:100%;height:34px}
input[type=number]{flex:1;padding:10px;font-size:15px;border-radius:8px;border:1px solid var(--bd);background:var(--card);color:var(--fg);min-width:90px}
small{color:var(--mut)}#tx,#rd{font-size:14px;margin:8px 0 0}
</style></head><body><div class="w">
<h1>Kontrol Robot Arm</h1>
<small id="st">menghubungkan...</small>
<div class="g" style="margin-top:10px">
<div class="c"><h2>Radar (area depan -90&deg; s/d +90&deg;)</h2>
<canvas id="cv" width="340" height="340"></canvas>
<div class="r"><button id="bA" class="A" onclick="pilih(1)">TITIK AMBIL</button><button id="bT" class="T" onclick="pilih(2)">TITIK TARUH</button></div>
<div class="r"><button class="go" onclick="jalan()">JALANKAN</button><button class="st" onclick="stopD()">STOP</button><button onclick="reset()">RESET</button></div>
<p id="tx">Tentukan titik A dan T.</p><small id="pr"></small></div>
<div class="c"><h2>Lengan 3D (geser untuk memutar)</h2>
<canvas id="sv" width="340" height="340" style="cursor:grab"></canvas>
<div class="r"><button onclick="view3(-35,25)">Miring</button><button onclick="view3(180,10)">Depan</button><button onclick="view3(0,10)">Belakang</button><button onclick="view3(90,10)">Samping</button><button onclick="view3(0,90)">Atas</button></div>
<p id="rd">-</p></div>
</div>
<div class="c"><h2>Titik depan (referensi base)</h2>
<small>Geser slider Base (bagian Manual) sampai lengan menghadap lurus ke depan, lalu tekan SET TITIK DEPAN. Posisi itu disimpan sebagai 0&deg;, dan radar mencakup -90&deg; sampai +90&deg; dari titik ini. Tekan TES KANAN 45&deg;: base harus berputar ke sisi kanan radar. Kalau berputar ke kiri, tekan BALIK KIRI-KANAN (tersimpan).</small>
<div class="r"><button class="hm" onclick="titikDepan()">SET TITIK DEPAN (0&deg;)</button><button onclick="api('/g?a=0')">PUTAR KE DEPAN</button></div>
<div class="r"><button onclick="api('/g?a=-45')">TES KIRI 45&deg;</button><button onclick="api('/g?a=45')">TES KANAN 45&deg;</button><button onclick="api('/flip')">BALIK KIRI-KANAN</button></div></div>
<div class="c"><h2>Manual</h2>
<b>Base (ch0)</b>: <span id="v0">90</span>&deg; <small>(5&ndash;175)</small>
<input id="r0" type="range" min="5" max="175" value="90" oninput="kirim(0,this.value)" onchange="akhir(0,this.value)">
<div id="box"></div>
<div class="r"><button onclick="capit(G.cb)">TES BUKA CAPIT</button><button onclick="capit(G.ct)">TES TUTUP CAPIT</button></div>
<div class="r"><button onclick="lepas()">LEPAS SEMUA SERVO</button></div></div>
</div>
<script>
const $=id=>document.getElementById(id),cl=(v,a,b)=>Math.max(a,Math.min(b,v)),dg=180/Math.PI;
const TXT=["Mulai","Menarik lengan ke netral","Memutar ke titik ambil","Memanjangkan lengan ke titik ambil","Menurunkan lengan ke barang","Menutup capit (ambil)","Mengangkat barang","Menarik lengan ke netral","Memutar ke titik taruh","Memanjangkan lengan ke titik taruh","Menurunkan barang","Membuka capit (taruh)","Mengangkat lengan","Menarik lengan ke netral","Memutar kembali ke tengah"];
let G=null,SF=0,EF=0,P1=null,P2=null,sel=1,placed=false,wasK=false,msg='';
let S={t:0,s:0,ang:0,c1:100,c2:0,c3:0,k:0},cur={ang:0,c1:100,c2:0,c3:0},lt=[0,0,0,0];
const cv=$('cv'),cx=cv.getContext('2d'),sv=$('sv'),sx=sv.getContext('2d'),W=340,C=170,R=156;
function api(u){return fetch(u).then(r=>{$('st').innerText='terhubung';return r}).catch(()=>{$('st').innerText='terputus'})}
function ik(d,z){const dz=z-G.H;let D=Math.hypot(d,dz);D=cl(D,Math.abs(G.L1-G.L2)+1,G.L1+G.L2-.5);
const aT=Math.atan2(d,dz)*dg,del=Math.acos(cl((G.L1*G.L1+D*D-G.L2*G.L2)/(2*G.L1*D),-1,1))*dg,a1=aT-del,r=a1/dg,ex=G.L1*Math.sin(r),ez=G.H+G.L1*Math.cos(r);
let a2=Math.atan2(d-ex,z-ez)*dg;if(a2<-90)a2+=360; // luruskan lompatan sudut (lengan bawah menunjuk ke bawah-belakang)
return{a1:a1,a2:a2}}
const dOf=r=>G.D0+cl(r,0,1)*(G.D1-G.D0);
function fk(c1,c2){const a1=SF+G.c1f-c1,a2=a1+c2+EF,r1=a1/dg,r2=a2/dg,ex=G.L1*Math.sin(r1),ez=G.H+G.L1*Math.cos(r1);
return{a1:a1,a2:a2,ex:ex,ez:ez,tx:ex+G.L2*Math.sin(r2),tz:ez+G.L2*Math.cos(r2)}}
// ---- manual ----
function kirim(i,v){$('v'+i).innerText=v;const t=Date.now();if(t-lt[i]>80){lt[i]=t;api('/s?c='+i+'&a='+v)}}
function akhir(i,v){api('/s?c='+i+'&a='+v)}
function lepas(){api('/x')}
function capit(v){$('v3').innerText=v;$('r3').value=v;api('/s?c=3&a='+v)}
function build(){let h="";const n=["","Naik (ch1)","Turun (ch2)","Capit (ch3)"];
for(let i=1;i<4;i++){const mn=G.mn[i-1],mx=G.mx[i-1],v=G.rest[i-1];
h+=`<p><b>${n[i]}</b>: <span id="v${i}">${v}</span>&deg; <small>(${mn}&ndash;${mx})</small><input id="r${i}" type="range" min="${mn}" max="${mx}" value="${v}" oninput="kirim(${i},this.value)" onchange="akhir(${i},this.value)"></p>`}
$('box').innerHTML=h}
// ---- titik depan & kalibrasi ----
function titikDepan(){api('/h').then(()=>{msg='Titik depan diset: arah base sekarang = 0 derajat.'})}
// ---- radar ----
function pilih(n){sel=n;$('bA').classList.toggle('on',n==1);$('bT').classList.toggle('on',n==2)}
function pred(p){if(!p)return'-';const d=dOf(p.r/100),q=ik(d,G.ZB);return Math.round(d)+' (ch1 '+Math.round(cl(G.c1f+SF-q.a1,G.mn[0],G.mx[0]))+'\u00b0, ch2 '+Math.round(cl(q.a2-q.a1-EF,G.mn[1],G.mx[1]))+'\u00b0)'}
function hint(){msg=P1&&P2?"Siap dijalankan.":(P1?"Tentukan titik taruh (T).":"Tentukan titik ambil (A).");if(G)$('pr').innerText='Jarak ambil: '+pred(P1)+' | Jarak taruh: '+pred(P2)}
function reset(){if(S.t)return;P1=P2=null;placed=false;pilih(1);hint()}
cv.addEventListener('pointerdown',e=>{if(S.t)return;const b=cv.getBoundingClientRect(),s=W/b.width,dx=(e.clientX-b.left)*s-C,dy=(e.clientY-b.top)*s-C;
let a=Math.round(Math.atan2(dx,-dy)*180/Math.PI);a=cl(a,-90,90);const p={a:a,r:Math.round(Math.min(Math.hypot(dx,dy)/R,1)*100)};
if(sel==1){P1=p;placed=false;pilih(2)}else P2=p;hint()});
function jalan(){if(S.t)return;if(!P1||!P2){msg="Tentukan kedua titik dulu.";return}placed=false;api(`/go?a1=${P1.a}&r1=${P1.r}&a2=${P2.a}&r2=${P2.r}`)}
function stopD(){api('/stop');msg='Dihentikan.'}
function xy(a,r){const t=a*Math.PI/180;return[C+r*R*Math.sin(t),C-r*R*Math.cos(t)]}
function gRadar(){cx.clearRect(0,0,W,W);cx.strokeStyle='#2d6b3f';cx.fillStyle='#4aa';cx.lineWidth=1;cx.font='11px sans-serif';
for(let k=1;k<=4;k++){cx.beginPath();cx.arc(C,C,R*k/4,0,7);cx.stroke();cx.fillText(k*25+'%',C+3,C-R*k/4+11)}
cx.beginPath();cx.moveTo(C,C-R);cx.lineTo(C,C+R);cx.moveTo(C-R,C);cx.lineTo(C+R,C);cx.stroke();cx.fillText('DEPAN',C-18,12);cx.fillStyle='#000a';cx.fillRect(0,C,W,C);cx.fillStyle='#8a8';cx.fillText('area belakang tidak terjangkau',C-80,C+24);
const F=fk(cur.c1,cur.c2),r=cl((F.tx-G.D0)/(G.D1-G.D0),0,1),h=xy(cur.ang,r);
cx.strokeStyle='#ff0';cx.lineWidth=3;cx.beginPath();cx.moveTo(C,C);cx.lineTo(h[0],h[1]);cx.stroke();
cx.fillStyle='#fff';cx.beginPath();cx.arc(C,C,5,0,7);cx.fill();
function dot(p,c,t){if(!p)return;const q=xy(p.a,p.r/100);cx.fillStyle=c;cx.beginPath();cx.arc(q[0],q[1],9,0,7);cx.fill();cx.fillStyle='#fff';cx.font='bold 11px sans-serif';cx.fillText(t,q[0]-4,q[1]+4)}
if(P1&&P2){const a=xy(P1.a,P1.r/100),b=xy(P2.a,P2.r/100);cx.strokeStyle='#fff6';cx.setLineDash([5,5]);cx.lineWidth=1;cx.beginPath();cx.moveTo(a[0],a[1]);cx.lineTo(b[0],b[1]);cx.stroke();cx.setLineDash([])}
dot(P1,'#e55','A');dot(P2,'#38c','T');
let o=null;if(S.k)o=h;else if(placed&&P2)o=xy(P2.a,P2.r/100);else if(P1)o=xy(P1.a,P1.r/100);
if(o){cx.fillStyle='#fb3';cx.fillRect(o[0]-6,o[1]-6,12,12);cx.strokeStyle='#000';cx.strokeRect(o[0]-6,o[1]-6,12,12)}
cx.fillStyle='#0f0';cx.beginPath();cx.arc(h[0],h[1],4,0,7);cx.fill()}
// ---- 3D ----
let cam={yaw:-35*Math.PI/180,pit:25*Math.PI/180,zoom:1};
function view3(y,p){cam.yaw=y*Math.PI/180;cam.pit=p*Math.PI/180}
(function(){let d=null,pd=0;const pts=new Map();
sv.addEventListener('pointerdown',e=>{pts.set(e.pointerId,e);sv.setPointerCapture(e.pointerId);d={x:e.clientX,y:e.clientY};if(pts.size==2){const[a,b]=[...pts.values()];pd=Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY)}});
sv.addEventListener('pointermove',e=>{if(!pts.has(e.pointerId))return;pts.set(e.pointerId,e);
if(pts.size==2){const[a,b]=[...pts.values()],n=Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY);if(pd)cam.zoom=cl(cam.zoom*n/pd,.5,2.5);pd=n;return}
if(!d)return;cam.yaw+=(e.clientX-d.x)*.01;cam.pit=cl(cam.pit+(e.clientY-d.y)*.01,-.1,1.5708);d={x:e.clientX,y:e.clientY}});
const up=e=>{pts.delete(e.pointerId);d=null;pd=0};sv.addEventListener('pointerup',up);sv.addEventListener('pointercancel',up);
sv.addEventListener('wheel',e=>{e.preventDefault();cam.zoom=cl(cam.zoom*(e.deltaY<0?1.1:.9),.5,2.5)},{passive:false})})();
function g3d(){const fg=getComputedStyle(document.documentElement).getPropertyValue('--fg').trim()||'#222';
const cy0=Math.cos(cam.yaw),sy0=Math.sin(cam.yaw),cp=Math.cos(cam.pit),sp=Math.sin(cam.pit),S3=.9*cam.zoom;
const P=(x,y,z)=>{const xr=x*cy0-y*sy0,yr=x*sy0+y*cy0;return[170+xr*S3,200-(z*cp+yr*sp)*S3]};
sx.clearRect(0,0,340,340);sx.lineCap='round';sx.lineJoin='round';
const line=(a,b,w,c)=>{sx.strokeStyle=c;sx.lineWidth=w;sx.beginPath();sx.moveTo(...P(...a));sx.lineTo(...P(...b));sx.stroke()};
const ring=(r,c,w)=>{sx.strokeStyle=c;sx.lineWidth=w;sx.beginPath();for(let i=0;i<=48;i++){const t=i/48*Math.PI*2,p=P(Math.sin(t)*r,Math.cos(t)*r,0);i?sx.lineTo(...p):sx.moveTo(...p)}sx.stroke()};
const Rw=G.D1;ring(Rw,'#2d8a50',1.5);ring(dOf(.5),'#2d8a5088',1);ring(G.D0,'#2d8a5055',1);
line([-Rw,0,0],[Rw,0,0],1,'#2d8a5088');line([0,-Rw,0],[0,Rw,0],1,'#2d8a5088');line([0,0,0],[0,Rw,0],2.5,'#e55');
sx.fillStyle='#e55';sx.font='bold 11px sans-serif';const lf=P(0,Rw+8,0);sx.fillText('DEPAN',lf[0]-18,lf[1]);
const fl=(a,r)=>{const t=a*Math.PI/180,d=dOf(r);return[Math.sin(t)*d,Math.cos(t)*d]};
const mark=(p,c,t)=>{if(!p)return;const[x,y]=fl(p.a,p.r/100),q=P(x,y,0);sx.fillStyle=c;sx.beginPath();sx.arc(q[0],q[1],7,0,7);sx.fill();sx.fillStyle='#fff';sx.font='bold 10px sans-serif';sx.fillText(t,q[0]-3,q[1]+3)};
mark(P1,'#e55','A');mark(P2,'#38c','T');
const cube=(x,y,z,s)=>{const h=s/2,c=[[-h,-h],[h,-h],[h,h],[-h,h]];sx.fillStyle='#fb3';sx.strokeStyle='#000';sx.lineWidth=1;
sx.beginPath();c.forEach((k,i)=>{const p=P(x+k[0],y+k[1],z+s);i?sx.lineTo(...p):sx.moveTo(...p)});sx.closePath();sx.fill();sx.stroke();
c.forEach(k=>{sx.beginPath();sx.moveTo(...P(x+k[0],y+k[1],z));sx.lineTo(...P(x+k[0],y+k[1],z+s));sx.stroke()})};
const b=cur.ang*Math.PI/180,fx=Math.sin(b),fy=Math.cos(b),sxv=Math.cos(b),syv=-Math.sin(b);
const Q=(u,h,o)=>[fx*u+sxv*(o||0),fy*u+syv*(o||0),h];
const K=fk(cur.c1,cur.c2),a2=K.a2/dg,eu=K.ex,eh=K.ez,wu=eu+(G.L2-22)*Math.sin(a2),wh=eh+(G.L2-22)*Math.cos(a2);
const du=Math.sin(a2),dh=Math.cos(a2),open=cl((cur.c3-G.ct)/(G.cb-G.ct),0,1)*.5,off=3+open*22,tip=Q(wu+du*22,wh+dh*22,0);
if(!S.k){let o=null;if(placed&&P2)o=fl(P2.a,P2.r/100);else if(P1)o=fl(P1.a,P1.r/100);if(o)cube(o[0],o[1],0,12)}
ring(22,fg,2);line([0,0,0],[0,0,G.H],10,'#667');
line(Q(0,G.H,0),Q(eu,eh,0),9,'#e08a2e');line(Q(eu,eh,0),Q(wu,wh,0),8,'#3b8bd9');
sx.fillStyle=fg;[Q(0,G.H,0),Q(eu,eh,0)].forEach(p=>{const q=P(...p);sx.beginPath();sx.arc(q[0],q[1],6,0,7);sx.fill()});
[-1,1].forEach(s=>line(Q(wu,wh,s*off),Q(wu+du*22,wh+dh*22,s*off),4,'#2c3'));
if(S.k)cube(tip[0],tip[1],tip[2]-6,12)}
// ---- loop & polling ----
function poll(){fetch('/st').then(r=>r.json()).then(j=>{if(wasK&&!j.k)placed=true;wasK=!!j.k;S=j;$('st').innerText='terhubung';
$('tx').innerText=j.t?"Berjalan: "+(TXT[j.s]||""):msg||"Siap";
$('rd').innerText='Base '+j.ang.toFixed(1)+'\u00b0  |  ch1 '+j.c1.toFixed(0)+'\u00b0  ch2 '+j.c2.toFixed(0)+'\u00b0  capit '+j.c3.toFixed(0)+'\u00b0'}).catch(()=>{$('st').innerText='terputus'})}
function loop(){if(G){const k=.3;cur.c1+=(S.c1-cur.c1)*k;cur.c2+=(S.c2-cur.c2)*k;cur.c3+=(S.c3-cur.c3)*k;
let da=S.ang-cur.ang;da=((da+540)%360)-180;cur.ang+=da*k;gRadar();g3d()}requestAnimationFrame(loop)}
fetch('/cfg').then(r=>r.json()).then(j=>{G=j;const F=ik(G.D1,G.ZB);SF=F.a1;EF=F.a2-F.a1;
cur={ang:0,c1:j.rest[0],c2:j.rest[1],c3:j.rest[2]};$('r0').value=j.bd;$('v0').innerText=j.bd;S.c1=cur.c1;S.c2=cur.c2;S.c3=cur.c3;build();
pilih(1);hint();setInterval(poll,200);requestAnimationFrame(loop)}).catch(()=>{$('st').innerText='terputus'});
</script></body></html>
)rawliteral";

// ================= FUNGSI BANTU =================
void matikanChannel(int ch) {
  pca.setPWM(ch, 0, 4096);
}

// ================= INVERSE KINEMATICS (sama dengan simulasi) =================
// d = jarak mendatar ujung capit dari sumbu base, z = tinggi ujung capit
// a1 = sudut lengan atas, a2 = sudut lengan bawah (derajat dari vertikal ke atas, + ke depan)
void ik(float d, float z, float &a1, float &a2) {
  float dz = z - G_H;
  float D = sqrtf(d * d + dz * dz);
  D = fmaxf(fabsf(G_L1 - G_L2) + 1.0f, fminf(D, G_L1 + G_L2 - 0.5f));
  float angT = atan2f(d, dz) * RAD_TO_DEG;
  float c = (G_L1 * G_L1 + D * D - G_L2 * G_L2) / (2.0f * G_L1 * D);
  c = fmaxf(-1.0f, fminf(1.0f, c));
  float del = acosf(c) * RAD_TO_DEG;
  a1 = angT - del;
  float r1 = a1 * DEG_TO_RAD;
  float ex = G_L1 * sinf(r1);
  float ez = G_H + G_L1 * cosf(r1);
  a2 = atan2f(d - ex, z - ez) * RAD_TO_DEG;
  // FIX: pada titik dekat, lengan bawah menunjuk ke bawah dan sedikit ke belakang,
  // atan2 lalu melompat ke sudut negatif (mis. -171 padahal seharusnya 189).
  // Luruskan supaya sudut tetap kontinu dengan titik-titik yang lebih jauh.
  if (a2 < -90.0f) a2 += 360.0f;
}

// r: 0 (tengah radar) .. 1 (tepi), z: tinggi ujung capit
void setArm(float r, float z, int capit) {
  r = fmaxf(0.0f, fminf(1.0f, r));
  float d = G_D0 + r * (G_D1 - G_D0);
  float a1, a2;
  ik(d, z, a1, a2);
  float c1 = CH1_FAR + S_FAR - a1;
  float c2 = (a2 - a1) - E_FAR;
  posTarget[1] = constrain(c1, (float)BATAS_MIN[0], (float)BATAS_MAX[0]);
  posTarget[2] = constrain(c2, (float)BATAS_MIN[1], (float)BATAS_MAX[1]);
  posTarget[3] = constrain(capit, BATAS_MIN[2], BATAS_MAX[2]);
  for (int i = 1; i < JML; i++) aktif[i] = true;
  melepas = false;
}

// ================= UPDATE SERVO 180 (ch1..ch3) =================
const float V_MIN       = 5.0f;             // kecepatan minimum saat mendekati target (anti merayap/ngadet)
const float FILTER_W    = 16.0f;            // makin besar makin responsif, makin kecil makin halus
const float US_PER_TICK = 132.0f / 27.0f;   // ~4.889 us per langkah PCA9685 (prescale 131 @ 27 MHz)

// Filter orde-2 (critically damped): kecepatan dan percepatan selalu kontinu,
// jadi tidak ada hentakan saat mulai, berhenti, atau ganti target.
void haluskan(float &o, float &ov, float target, float dt) {
  float acc = FILTER_W * FILTER_W * (target - o) - 2.0f * FILTER_W * ov;
  ov += acc * dt;
  o  += ov * dt;
  if (fabsf(target - o) < 0.03f && fabsf(ov) < 0.3f) { o = target; ov = 0; }
}

// Tulis PWM langsung dalam satuan tick (12 bit), hanya kalau nilainya berubah.
void tulisKanal(int ch, float deg) {
  int t = (int)((US_MIN + (deg / 180.0f) * (US_MAX - US_MIN)) / US_PER_TICK + 0.5f);
  if (t != lastTick[ch]) { lastTick[ch] = t; pca.setPWM(ch, 0, t); }
}

void updateServo(float dt) {
  const float vmax = tugas ? VMAX_TUGAS * skala : VMAX;
  const float amax = tugas ? AMAX_TUGAS * skala : AMAX;

  // Mode otomatis: ch1 dan ch2 digerakkan serempak (sampai di target bersamaan),
  // jadi ujung capit bergerak mendekati garis lurus (turun tegak / memanjang rapi),
  // tidak melengkung dan menyeret lantai.
  float maxErr = 0;
  if (tugas) {
    for (int i = 1; i <= 2; i++) {
      if (!aktif[i]) continue;
      float e = fabsf(posTarget[i] - posNow[i]);
      if (e > maxErr) maxErr = e;
    }
  }

  for (int i = 1; i < JML; i++) {
    if (!aktif[i]) continue;

    float err  = posTarget[i] - posNow[i];
    float aerr = fabsf(err);

    float vmaxI = vmax, amaxI = amax;
    if (tugas && i <= 2 && maxErr > 1.0f) {
      float ratio = aerr / maxErr;
      if (ratio > 1.0f) ratio = 1.0f;
      if (ratio < 0.05f) ratio = 0.05f;
      vmaxI = vmax * ratio;
      amaxI = amax * ratio;
    }

    if (aerr < 0.15f) {
      posNow[i] = posTarget[i];
      vel[i] = 0;
    } else {
      float dir = (err > 0) ? 1.0f : -1.0f;
      float vDes = sqrtf(2.0f * amaxI * 0.7f * aerr);
      if (vDes > vmaxI) vDes = vmaxI;
      if (vDes < V_MIN) vDes = V_MIN;
      float vCap = aerr / dt;
      if (vDes > vCap) vDes = vCap;
      vDes *= dir;

      float dv = amaxI * dt;
      if (vel[i] < vDes) { vel[i] += dv; if (vel[i] > vDes) vel[i] = vDes; }
      else               { vel[i] -= dv; if (vel[i] < vDes) vel[i] = vDes; }

      float stepPos = vel[i] * dt;
      if (fabsf(stepPos) > aerr) { stepPos = err; vel[i] = 0; }
      posNow[i] += stepPos;
    }

    float mn = BATAS_MIN[i - 1], mx = BATAS_MAX[i - 1];
    if (posNow[i] < mn) { posNow[i] = mn; vel[i] = 0; }
    if (posNow[i] > mx) { posNow[i] = mx; vel[i] = 0; }

    haluskan(outPos[i], outVel[i], posNow[i], dt);
  }
}

// ================= BASE 180 (ch0, servo posisi) =================
// deg = sudut radar: 0 = depan, + = kanan (searah jarum jam), - = kiri
void putarKe(float deg) {
  bTgt = constrain(baseDepan + baseArah * deg, BASE_MIN_DEG, BASE_MAX_DEG);
  baseAktif = true;
  baseGoing = true;
}

float sudutBase() {
  return baseArah * (bPos - baseDepan);
}

// profil gerak halus, sama dengan servo lengan
void updateBase(float dt) {
  if (!baseAktif) return;
  const float vmax = tugas ? BASE_V_TUGAS : VMAX;
  const float amax = tugas ? BASE_A_TUGAS : AMAX;

  float err  = bTgt - bPos;
  float aerr = fabsf(err);

  if (aerr < 0.15f) {
    bPos = bTgt;
    bVel = 0;
  } else {
    float dir = (err > 0) ? 1.0f : -1.0f;
    float vDes = sqrtf(2.0f * amax * 0.7f * aerr);
    if (vDes > vmax) vDes = vmax;
    if (vDes < V_MIN) vDes = V_MIN;
    float vCap = aerr / dt;
    if (vDes > vCap) vDes = vCap;
    vDes *= dir;

    float dv = amax * dt;
    if (bVel < vDes) { bVel += dv; if (bVel > vDes) bVel = vDes; }
    else             { bVel -= dv; if (bVel < vDes) bVel = vDes; }

    float stepPos = bVel * dt;
    if (fabsf(stepPos) > aerr) { stepPos = err; bVel = 0; }
    bPos += stepPos;
  }
  bPos = constrain(bPos, BASE_MIN_DEG, BASE_MAX_DEG);
  baseGoing = !(fabsf(bTgt - bPos) < 0.5f && fabsf(bVel) < 1.0f);

  haluskan(bOut, bOutVel, bPos, dt);
}

// Kirim PWM ke PCA9685 (dipanggil tiap 20 ms, sama dengan periode PWM 50 Hz)
void tulisPWM() {
  for (int i = 1; i < JML; i++) if (aktif[i]) tulisKanal(i, outPos[i]);
  if (baseAktif) tulisKanal(0, bOut);
}

// ================= LEPAS SERVO =================
void cekLepas() {
  if (!melepas) return;
  if (baseAktif && baseGoing) return;
  for (int i = 1; i < JML; i++) {
    if (fabsf(posNow[i] - posTarget[i]) > 0.5f || fabsf(vel[i]) > 1.0f) return;
  }
  for (int i = 1; i < JML; i++) {
    matikanChannel(i);
    aktif[i] = false;
    vel[i] = 0;
    lastTick[i] = -1;
  }
  matikanChannel(0);
  baseAktif = false;
  bVel = 0;
  lastTick[0] = -1;
  melepas = false;
}

// ================= TUGAS AMBIL & TARUH =================
// Sampai benar-benar (ketat): dipakai di tahap yang menyentuh barang / lantai.
bool armSampai() {
  for (int i = 1; i < JML; i++) {
    if (!aktif[i]) continue;
    if (fabsf(posNow[i] - posTarget[i]) > 0.5f || fabsf(vel[i]) > 1.0f) return false;
    if (fabsf(outPos[i] - posTarget[i]) > 0.8f) return false;   // keluaran PWM juga sudah menyusul
  }
  return true;
}

// Hampir sampai (longgar): untuk menyambung gerakan tanpa berhenti.
// tol = toleransi ch1/ch2, tolCapit < 0 berarti capit tidak dicek.
bool armDekat(float tol, float tolCapit) {
  for (int i = 1; i <= 2; i++) {
    if (aktif[i] && fabsf(outPos[i] - posTarget[i]) > tol) return false;
  }
  if (tolCapit >= 0 && aktif[3] && fabsf(outPos[3] - posTarget[3]) > tolCapit) return false;
  return true;
}

bool baseDekat(float tol) {
  return fabsf(bTgt - bPos) < tol;
}

void setCapit(int capit) {
  posTarget[3] = constrain(capit, BATAS_MIN[2], BATAS_MAX[2]);
  aktif[3] = true;
  melepas = false;
}

void updateTugas() {
  if (!tugas) return;
  uint32_t now = millis();

  // pelankan hanya saat menurunkan ke barang (tahap 4) dan menaruh barang (tahap 10)
  skala = (tahap == 4 || tahap == 10) ? SKALA_TURUN : 1.0f;

  // Posisi netral = lengan tertarik di tengah radar (r = 0), terangkat.
  // Lengan kembali ke netral sebelum base berputar, dan memanjang sesuai jarak titik
  // setelah base hampir menghadap titik itu. Tahap yang tidak menyentuh barang saling
  // tumpang-tindih supaya gerakan mengalir dan cepat.
  switch (tahap) {
    case 0:  // tarik ke netral, capit tertutup
      setArm(0, G_ZL, CAPIT_TUTUP); tahap = 1; break;
    case 1:  // lengan hampir netral -> mulai putar base ke titik ambil, capit mulai membuka
      if (armDekat(TOL_PUTAR, -1)) { putarKe(A1); setCapit(CAPIT_BUKA); tahap = 2; } break;
    case 2:  // base hampir menghadap titik ambil -> mulai panjangkan lengan
      if (baseDekat(TOL_BASE)) { setArm(R1, G_ZL, CAPIT_BUKA); tahap = 3; } break;
    case 3:  // lengan hampir di atas barang, base sudah berhenti, capit hampir terbuka -> turunkan
      if (armDekat(TOL_SAMBUNG, TOL_CAPIT) && !baseGoing) { setArm(R1, G_ZB, CAPIT_BUKA); tahap = 4; } break;
    case 4:  // sudah di barang (ketat) -> tutup capit
      if (armSampai()) { setArm(R1, G_ZB, CAPIT_TUTUP); tTunggu = now; tahap = 5; } break;
    case 5:  // capit menjepit (ketat) -> angkat barang
      if (armSampai() && now - tTunggu > JEDA_CAPIT) { bawa = true; setArm(R1, G_ZL, CAPIT_TUTUP); tahap = 6; } break;
    case 6:  // barang hampir terangkat -> tarik lengan ke netral
      if (armDekat(TOL_SAMBUNG, -1)) { setArm(0, G_ZL, CAPIT_TUTUP); tahap = 7; } break;
    case 7:  // lengan hampir netral -> putar base ke titik taruh
      if (armDekat(TOL_PUTAR, -1)) { putarKe(A2); tahap = 8; } break;
    case 8:  // base hampir menghadap titik taruh -> panjangkan lengan
      if (baseDekat(TOL_BASE)) { setArm(R2, G_ZL, CAPIT_TUTUP); tahap = 9; } break;
    case 9:  // lengan hampir di atas titik taruh, base berhenti -> turunkan barang
      if (armDekat(TOL_SAMBUNG, -1) && !baseGoing) { setArm(R2, G_ZB, CAPIT_TUTUP); tahap = 10; } break;
    case 10: // sudah turun (ketat) -> buka capit
      if (armSampai()) { setArm(R2, G_ZB, CAPIT_BUKA); tTunggu = now; bawa = false; tahap = 11; } break;
    case 11: // capit terbuka penuh (ketat) -> angkat lengan
      if (armSampai() && now - tTunggu > JEDA_LEPAS) { setArm(R2, G_ZL, CAPIT_BUKA); tahap = 12; } break;
    case 12: // lengan hampir terangkat -> tarik ke netral sambil menutup capit
      if (armDekat(TOL_SAMBUNG, -1)) { setArm(0, G_ZL, CAPIT_TUTUP); tahap = 13; } break;
    case 13: // lengan hampir netral -> base kembali ke tengah (depan)
      if (armDekat(TOL_PUTAR, -1)) { putarKe(0); tahap = 14; } break;
    case 14: // semua selesai (ketat)
      if (!baseGoing && armSampai()) { tugas = false; tahap = 0; skala = 1.0f; } break;
  }
}

// ================= HANDLER WEB =================
void handleRoot() {
  server.send_P(200, "text/html", HALAMAN);
}

void handleCfg() {
  String j = "{";
  j += "\"H\":" + String(G_H, 1) + ",\"L1\":" + String(G_L1, 1) + ",\"L2\":" + String(G_L2, 1);
  j += ",\"D0\":" + String(G_D0, 1) + ",\"D1\":" + String(G_D1, 1);
  j += ",\"ZB\":" + String(G_ZB, 1) + ",\"ZL\":" + String(G_ZL, 1);
  j += ",\"c1f\":" + String(CH1_FAR);
  j += ",\"cb\":" + String(CAPIT_BUKA) + ",\"ct\":" + String(CAPIT_TUTUP);
  j += ",\"bd\":" + String(baseDepan);
  j += ",\"mn\":[";
  for (int i = 0; i < 3; i++) { j += BATAS_MIN[i]; if (i < 2) j += ","; }
  j += "],\"mx\":[";
  for (int i = 0; i < 3; i++) { j += BATAS_MAX[i]; if (i < 2) j += ","; }
  j += "],\"rest\":[";
  for (int i = 0; i < 3; i++) { j += BELAKANG[i]; if (i < 2) j += ","; }
  j += "]}";
  server.send(200, "application/json", j);
}

bool sibuk() {
  if (tugas) { server.send(409, "text/plain", "busy"); return true; }
  return false;
}

void handleServo() {
  if (sibuk()) return;
  if (!server.hasArg("c") || !server.hasArg("a")) { server.send(400, "text/plain", "bad request"); return; }
  int c = server.arg("c").toInt();
  int a = server.arg("a").toInt();
  if (c < 0 || c > 3) { server.send(400, "text/plain", "bad channel"); return; }
  if (c == 0) {                       // base 180
    bTgt = constrain((float)a, BASE_MIN_DEG, BASE_MAX_DEG);
    baseAktif = true;
    melepas = false;
    server.send(200, "text/plain", "ok");
    return;
  }
  a = constrain(a, BATAS_MIN[c - 1], BATAS_MAX[c - 1]);
  posTarget[c] = a;
  aktif[c] = true;
  melepas = false;
  server.send(200, "text/plain", "ok");
}

void handleLepas() {
  if (sibuk()) return;
  putarKe(0);
  for (int i = 1; i < JML; i++) {
    posTarget[i] = BELAKANG[i - 1];
    aktif[i] = true;
  }
  melepas = true;
  server.send(200, "text/plain", "ok");
}

// /go?a1=sudut&r1=persen&a2=sudut&r2=persen   (sudut -90..90, 0 = depan)
void handleGo() {
  if (sibuk()) return;
  if (!server.hasArg("a1") || !server.hasArg("r1") || !server.hasArg("a2") || !server.hasArg("r2")) {
    server.send(400, "text/plain", "bad request");
    return;
  }
  A1 = constrain(server.arg("a1").toInt(), -90, 90);
  R1 = constrain(server.arg("r1").toInt(), 0, 100) / 100.0f;
  A2 = constrain(server.arg("a2").toInt(), -90, 90);
  R2 = constrain(server.arg("r2").toInt(), 0, 100) / 100.0f;
  bawa = false;
  tahap = 0;
  tugas = true;
  melepas = false;
  server.send(200, "text/plain", "ok");
}

// /g?a=sudut : putar base ke sudut radar tertentu (0 = depan)
void handleG() {
  if (sibuk()) return;
  melepas = false;
  putarKe(server.arg("a").toFloat());
  server.send(200, "text/plain", "ok");
}

// SET TITIK DEPAN: posisi servo base sekarang dijadikan 0 derajat (depan), disimpan di memori
void handleHome() {
  if (sibuk()) return;
  baseDepan = (int)(bPos + 0.5f);
  pref.putInt("bd", baseDepan);
  server.send(200, "text/plain", "ok");
}

// BALIK KIRI-KANAN: tukar arah putar base (kalau radar dan arah putar asli terbalik)
void handleFlip() {
  if (sibuk()) return;
  baseArah = -baseArah;
  pref.putInt("ba", baseArah);
  server.send(200, "text/plain", String(baseArah));
}

void handleStop() {
  tugas = false;
  bawa = false;
  tahap = 0;
  skala = 1.0f;
  bTgt = bPos; bVel = 0; baseGoing = false;
  for (int i = 1; i < JML; i++) {
    posTarget[i] = posNow[i];
    vel[i] = 0;
  }
  server.send(200, "text/plain", "ok");
}

void handleStatus() {
  String j = "{\"t\":";
  j += tugas ? "true" : "false";
  j += ",\"s\":" + String(tahap);
  j += ",\"ang\":" + String(sudutBase(), 1);
  j += ",\"c1\":" + String(posNow[1], 1);
  j += ",\"c2\":" + String(posNow[2], 1);
  j += ",\"c3\":" + String(posNow[3], 1);
  j += ",\"k\":";
  j += bawa ? "1" : "0";
  j += "}";
  server.send(200, "application/json", j);
}

// ================= TASK KONTROL (core terpisah dari web server) =================
// Gerakan servo dihitung tiap 10 ms secara tepat waktu, tidak terganggu
// oleh web server / WiFi, sehingga tidak ada gerakan tersendat.
void kontrolTask(void *arg) {
  TickType_t t = xTaskGetTickCount();
  uint32_t last = micros();
  uint8_t n = 0;
  for (;;) {
    vTaskDelayUntil(&t, pdMS_TO_TICKS(10));
    uint32_t now = micros();
    float dt = (now - last) / 1000000.0f;
    last = now;
    if (dt > 0.05f) dt = 0.05f;
    updateTugas();
    updateServo(dt);
    updateBase(dt);
    cekLepas();
    if ((++n & 1) == 0) tulisPWM();     // PWM diperbarui tiap 20 ms
  }
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);

  pref.begin("arm", false);
  baseDepan = pref.getInt("bd", 90);
  baseArah = pref.getInt("ba", -1);
  bPos = baseDepan; bTgt = baseDepan;

  Wire.begin();
  Wire.setClock(400000);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);

  // kalibrasi IK: titik terjauh di lantai = ch1 CH1_FAR, ch2 0
  float fa1, fa2;
  ik(G_D1, G_ZB, fa1, fa2);
  S_FAR = fa1;
  E_FAR = fa2 - fa1;

  // Lengan dianggap mulai dari pose istirahat. Semua servo langsung ditahan di pose itu
  // saat menyala, jadi tidak ada hentakan di gerakan pertama.
  for (int i = 1; i < JML; i++) {
    posNow[i] = BELAKANG[i - 1];
    posTarget[i] = BELAKANG[i - 1];
    outPos[i] = BELAKANG[i - 1];
    outVel[i] = 0;
    aktif[i] = true;
  }
  bPos = bTgt = bOut = baseDepan;
  bOutVel = 0;
  baseAktif = true;

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/",       handleRoot);
  server.on("/cfg",    handleCfg);
  server.on("/s",      handleServo);
  server.on("/x",      handleLepas);
  server.on("/go",     handleGo);
  server.on("/g",      handleG);
  server.on("/h",      handleHome);
  server.on("/flip",   handleFlip);
  server.on("/stop",   handleStop);
  server.on("/st",     handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  xTaskCreatePinnedToCore(kontrolTask, "kontrol", 4096, NULL, 2, NULL, 1);
}

void loop() {
  server.handleClient();
  delay(2);
}