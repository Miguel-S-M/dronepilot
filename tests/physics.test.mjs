import test from 'node:test';
import assert from 'node:assert/strict';
import { sub, len, qrot, qmul, qnorm } from '../src/math.js';
import { rk4 } from '../src/rigidBody.js';
import { Quad, G } from '../src/quad.js';
const I = (a, b, c) => [[a,0,0],[0,b,0],[0,0,c]], inv = (a, b, c) => [[1/a,0,0],[0,1/b,0],[0,0,1/c]];
const run = (s, b, F, tau, h, T) => { for (let i = 0, n = Math.round(T/h); i < n; i++) s = rk4(s, b, F, tau, h); return s; };
const st = (o = {}) => ({ p: [0,0,0], v: [0,0,0], q: [1,0,0,0], w: [0,0,0], ...o });
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) < tol, `${msg}: ${a} vs ${b}`);

test('T1 queda livre = solução analítica', () => {
  const m = 1.2, b = { mass: m, I: I(1,1,1), Iinv: inv(1,1,1) };
  const s = run(st({ p: [0,100,0], v: [3,5,0] }), b, [0, -m*G, 0], [0,0,0], 1e-3, 5);
  near(len(sub(s.p, [15, 125 - 0.5*G*25, 0])), 0, 1e-9, 'pos'); near(len(sub(s.v, [3, 5 - 5*G, 0])), 0, 1e-9, 'vel');
});
test('T2 torque constante (corpo esférico)', () => {
  const b = { mass: 1, I: I(.05,.05,.05), Iinv: inv(.05,.05,.05) }, al = 0.01/0.05, ang = 0.5*al*16;
  const s = run(st(), b, [0,0,0], [0,0,0.01], 1e-3, 4);
  near(s.w[2], al*4, 1e-8, 'ω'); near(Math.abs(s.q[0]), Math.cos(ang/2), 1e-8, 'q.w');
});
const asym = { mass: 1, I: I(.01,.02,.03), Iinv: inv(.01,.02,.03) };
test('T4 Dzhanibekov: conservação + cruzado com Python', () => {
  const s0 = st({ w: [0.1, 20, 0.1], q: qnorm([0.9, 0.1, 0.3, 0.2]) }), s = run(s0, asym, [0,0,0], [0,0,0], 1e-3, 10);
  const E = x => 0.5 * x.w.reduce((a, wi, i) => a + asym.I[i][i]*wi*wi, 0);
  const L = x => qrot(x.q, x.w.map((wi, i) => asym.I[i][i]*wi));
  assert.ok(Math.abs(E(s) - E(s0))/E(s0) < 1e-7); assert.ok(len(sub(L(s), L(s0)))/len(L(s0)) < 1e-7);
  const refW = [0.11252799398115741, -19.999933435537564, 0.10434326273205326];
  assert.ok(len(sub(s.w, refW)) < 1e-6, 'diverge do Python: ' + s.w);
});
test('T5 RK4 tem ordem 4 (razão ≈ 16)', () => {
  const b = { mass: 1, I: I(.02,.02,.04), Iinv: inv(.02,.02,.04) }, Om = 30;
  const err = h => len(sub(run(st({ w: [2,0,30] }), b, [0,0,0], [0,0,0], h, 10).w, [2*Math.cos(Om*10), 2*Math.sin(Om*10), 30]));
  near(err(2e-3)/err(1e-3), 16, 0.5, 'razão');
});
test('Quad: empuxo = peso => pairar', () => {
  const q = new Quad(); q.s.p = [0, 10, 0]; q.omega = q.omega.map(() => Math.sqrt(q.b.mass*G/4/(q.fMax/ (2618**2))));
  for (let i = 0; i < 3000; i++) q.step(q.control({ throttle: q.hoverThrottle, roll: 0, pitch: 0, yawRate: 0 }), 0.001);
  near(q.s.p[1], 10, 0.05, 'altura'); assert.ok(len(q.s.w) < 1e-3);
});
test('Quad: comando de inclinação 15° é seguido e estável', () => {
  const q = new Quad(); q.s.p = [0, 50, 0]; q.omega = [1,1,1,1].map(() => Math.sqrt(q.b.mass*G/4/(q.fMax/2618**2)));
  for (let i = 0; i < 3000; i++) q.step(q.control({ throttle: q.hoverThrottle, roll: 0.2618, pitch: 0, yawRate: 0 }), 0.001);
  const up = qrot(q.s.q, [0,1,0]); near(Math.acos(up[1]), 0.2618, 0.03, 'inclinação'); assert.ok(q.s.v[0] > 1, 'deveria acelerar para o lado');
});
test('Quad: massa e CG calculados', () => {
  const q = new Quad(); near(q.b.mass, 0.79, 1e-9, 'massa'); near(len(q.b.cg), 0, 1e-12, 'CG'); assert.ok(q.hoverThrottle > 0.3 && q.hoverThrottle < 0.5);
});
import { analyze, buildFromSelection, defaultSel } from '../src/build.js';
test('Configurador: configuração padrão é coerente', () => {
  const a = analyze(defaultSel);
  assert.ok(a.twr > 2 && a.hoverThrottle > 0.1 && a.hoverThrottle < 0.6 && a.flightMin > 1 && a.flightMin < 60, JSON.stringify(a));
});
test('Configurador: hélice grande demais gera aviso; componentes mudam o resultado', () => {
  assert.ok(analyze({ ...defaultSel, frame: 'f3', prop: 'p7' }).warns.some(w => w.includes('Hélice maior')));
  assert.ok(analyze({ ...defaultSel, battery: 'b6s1800' }).mass > analyze(defaultSel).mass);
  assert.ok(analyze({ ...defaultSel, battery: 'b6s1800' }).twr > analyze(defaultSel).twr);
});
test('Configurador: o drone montado paira com o acelerador calculado', () => {
  const { quad } = buildFromSelection({ ...defaultSel, frame: 'f7', prop: 'p7', motor: 'm2807', battery: 'b6s1300' }), P = quad.P;
  quad.s.p = [0, 10, 0]; quad.omega = [1,1,1,1].map(() => Math.sqrt(quad.b.mass*G/4/P.kT));
  for (let i = 0; i < 3000; i++) quad.step(quad.control({ throttle: quad.hoverThrottle, roll: 0, pitch: 0, yawRate: 0 }), 0.001);
  near(quad.s.p[1], 10, 0.1, 'altura');
});
