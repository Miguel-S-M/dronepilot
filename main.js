import * as THREE from 'three';
import { buildFromSelection } from './src/build.js';
import { qrot } from './src/math.js';

let sel = {}; try { sel = JSON.parse(localStorage.getItem('dronesim.build') || '{}'); } catch {}
const quad = buildFromSelection(sel).quad, P = quad.P, DT = 0.001, CTRL_EVERY = 4;            // física 1 kHz, controle 250 Hz
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x9ec3e6); scene.fog = new THREE.Fog(0x9ec3e6, 40, 400);
scene.add(new THREE.HemisphereLight(0xffffff, 0x556655, 1.1)); const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(30, 60, 20); scene.add(sun);
const ground = new THREE.Mesh(new THREE.PlaneGeometry(2000, 2000), new THREE.MeshLambertMaterial({ color: 0x6f8f5a })); ground.rotation.x = -Math.PI/2; scene.add(ground);
scene.add(new THREE.GridHelper(400, 200, 0x3d5a2e, 0x4f7040));
for (let i = 0; i < 40; i++) {                                    // referências de profundidade/escala
  const h = 2 + (i*37 % 9), m = new THREE.Mesh(new THREE.BoxGeometry(1.5, h, 1.5), new THREE.MeshLambertMaterial({ color: i % 2 ? 0xb0a090 : 0x8a8f99 }));
  const a = i*2.4, r = 12 + (i*13 % 60); m.position.set(Math.cos(a)*r, h/2, Math.sin(a)*r - 10); scene.add(m);
}
const body = new THREE.Group(); scene.add(body);                  // modelo visual (não afeta a física)
const mat = c => new THREE.MeshLambertMaterial({ color: c });
body.add(new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.03, 0.10), mat(0x222222)));
for (const r of [Math.PI/4, -Math.PI/4]) { const arm = new THREE.Mesh(new THREE.BoxGeometry(P.A*2*1.414, 0.012, 0.016), mat(0x333333)); arm.rotation.y = r; body.add(arm); }
P.motors.forEach(m => { const c = new THREE.Mesh(new THREE.CylinderGeometry(P.D/2, P.D/2, 0.008, 20), mat(m.s > 0 ? 0xdd3333 : 0x3377dd)); c.position.set(m.x, 0.02, m.z); body.add(c); });
const nose = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.03, 0.03), mat(0xffaa00)); nose.position.set(0, 0.02, -0.07); body.add(nose);

const cams = { 1: new THREE.PerspectiveCamera(50, 1, 0.05, 2000), 2: new THREE.PerspectiveCamera(120, 1, 0.02, 2000), 3: new THREE.PerspectiveCamera(70, 1, 0.05, 2000) };
cams[1].position.set(0, 1.7, 8);                                  // olhos do piloto, FOV fixo, sem zoom
cams[2].position.set(0, 0.02, -0.08); cams[2].rotation.x = 25*Math.PI/180; body.add(cams[2]);   // FPV
let cam = 1;
const renderer = new THREE.WebGLRenderer({ antialias: true }); document.body.prepend(renderer.domElement);
const resize = () => { renderer.setSize(innerWidth, innerHeight); for (const c of Object.values(cams)) { c.aspect = innerWidth/innerHeight; c.updateProjectionMatrix(); } };
addEventListener('resize', resize); resize();

const keys = new Set(); let throttle = 0;
addEventListener('keydown', e => { keys.add(e.code); if ('123'.includes(e.key)) cam = +e.key; if (e.code === 'KeyR') { quad.reset(); throttle = 0; } if (e.code.startsWith('Arrow')) e.preventDefault(); });
addEventListener('keyup', e => keys.delete(e.code));
const k = (a, b) => (keys.has(a) ? 1 : 0) - (keys.has(b) ? 1 : 0);
function sticks() {
  let thr = k('KeyW', 'KeyS'), yaw = k('KeyD', 'KeyA'), roll = k('ArrowRight', 'ArrowLeft'), pitch = k('ArrowUp', 'ArrowDown');
  const g = navigator.getGamepads?.()[0]; const dz = x => Math.abs(x) < 0.08 ? 0 : x;
  if (g) { yaw += dz(g.axes[0]); thr -= dz(g.axes[1]); roll += dz(g.axes[2]); pitch -= dz(g.axes[3]); }
  const c = x => Math.max(-1, Math.min(1, x)); return { thr: c(thr), yaw: c(yaw), roll: c(roll), pitch: c(pitch) };
}

let last = performance.now(), acc = 0, steps = 0, cmd = null, st = sticks();
const hud = document.getElementById('hud'), deg = 180/Math.PI;
function frame(now) {
  const dt = Math.min((now - last)/1000, 0.1); last = now; acc += dt; st = sticks();
  throttle = Math.max(0, Math.min(1, throttle + st.thr*0.5*dt));
  const sp = { throttle, roll: st.roll*0.6, pitch: st.pitch*0.6, yawRate: st.yaw*2.5 };
  for (let n = 0; acc >= DT && n < 64; n++, acc -= DT, steps++) { if (steps % CTRL_EVERY === 0 || !cmd) cmd = quad.control(sp); quad.step(cmd, DT); }
  if (acc > DT*64) acc = 0;
  const s = quad.s; body.position.set(...s.p); body.quaternion.set(s.q[1], s.q[2], s.q[3], s.q[0]);
  if (cam === 1) cams[1].lookAt(body.position);
  if (cam === 3) { const t = new THREE.Vector3(s.p[0], s.p[1] + 1.2, s.p[2] + 4); cams[3].position.lerp(t, 1 - Math.exp(-4*dt)); cams[3].lookAt(body.position); }
  const up = qrot(s.q, [0,1,0]), fw = qrot(s.q, [0,0,-1]), rt = qrot(s.q, [1,0,0]);
  hud.textContent = `Altitude ${s.p[1].toFixed(2)} m   Vel ${Math.hypot(...s.v).toFixed(1)} m/s\nAcelerador ${(throttle*100).toFixed(0)}% (pairar ≈ ${(quad.hoverThrottle*100).toFixed(0)}%)\n` +
    `Pitch ${(Math.asin(fw[1])*deg).toFixed(0)}°  Roll ${(Math.asin(rt[1])*deg).toFixed(0)}°  Inclinação ${(Math.acos(up[1])*deg).toFixed(0)}°\n` +
    `Motores ${quad.omega.map(w => (w*60/2/Math.PI/1000).toFixed(1)).join(' ')} krpm\nCâmera: ${['', 'Piloto', 'FPV', '3ª pessoa'][cam]}`;
  renderer.render(scene, cams[cam]); requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
