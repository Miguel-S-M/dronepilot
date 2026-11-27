// Quadricóptero X 5": massas -> CG/inércia, hélice T=Ct·ρ·n²·D⁴, motor 1ª ordem, mixer, controle P em cascata.
// Parâmetros marcados [EST] são ESTIMATIVAS típicas, não dados de componente real.
import { add, sub, mul, dot, cross, norm, m3inv, qrot, qrotInv } from './math.js';
import { rk4 } from './rigidBody.js';
export const G = 9.80665, RHO = 1.225;
export function makeParams(o = {}) {
  const A = (o.arm ?? 0.11) / Math.SQRT2;                      // motor a 'arm' do centro (X-quad)
  const p = { Ct: o.Ct ?? 0.10, Cq: o.Cq ?? 0.005, D: o.D ?? 0.127, wMax: o.wMax ?? 2618, tauM: o.tauM ?? 0.02, CdA: o.CdA ?? 0.01, A, // [EST]
    motors: [ { x: A, z: -A, s: -1 }, { x: -A, z: -A, s: 1 }, { x: A, z: A, s: 1 }, { x: -A, z: A, s: -1 } ] };
  p.kT = p.Ct * RHO * p.D**4 / (4*Math.PI**2);               // f = kT·ω²   (n = ω/2π)
  p.kQ = p.Cq * RHO * p.D**5 / (4*Math.PI**2);               // Q = kQ·ω²
  return p;
}
export const P = makeParams();
export function massProps(comps) {                  // comps: {m, pos, dims?}; tensor completo com eixos paralelos
  const mass = comps.reduce((s, c) => s + c.m, 0);
  const cg = mul(comps.reduce((s, c) => add(s, mul(c.pos, c.m)), [0,0,0]), 1/mass);
  const I = [[0,0,0],[0,0,0],[0,0,0]];
  for (const c of comps) {
    const r = sub(c.pos, cg), r2 = dot(r, r);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i][j] += c.m * ((i === j ? r2 : 0) - r[i]*r[j]);
    if (c.dims) { const [x, y, z] = c.dims, k = c.m/12; I[0][0] += k*(y*y+z*z); I[1][1] += k*(x*x+z*z); I[2][2] += k*(x*x+y*y); }
  }
  return { mass, cg, I, Iinv: m3inv(I) };
}
export const defaultComps = (p = P) => [
  { m: 0.45, pos: [0,0,0], dims: [0.10, 0.03, 0.10] },      // estrutura [EST]
  { m: 0.20, pos: [0,0,0], dims: [0.075, 0.03, 0.035] },    // bateria [EST]
  ...p.motors.map(m => ({ m: 0.035, pos: [m.x, 0, m.z] }))];  // motores+hélices [EST]
export class Quad {
  constructor(p = P, comps = defaultComps(p)) {
    this.P = p; this.b = massProps(comps); this.fMax = p.kT * p.wMax**2; this.reset();
    this.thrustMax = 4 * this.fMax; this.hoverThrottle = this.b.mass * G / this.thrustMax;
  }
  reset() { this.s = { p: [0, 0.05, 0], v: [0,0,0], q: [1,0,0,0], w: [0,0,0] }; this.omega = [0,0,0,0]; this.f = [0,0,0,0]; }
  // sp: {throttle 0..1, roll, pitch (rad), yawRate (rad/s)} -> {T, tau} (controle em ângulo, P em cascata)
  control(sp) {
    const s = this.s, up = qrot(s.q, [0,1,0]), fw = qrot(s.q, [0,0,-1]);
    const fh = norm([fw[0], 0, fw[2]]), rh = [-fh[2], 0, fh[0]];
    const upDes = norm(add(add([0,1,0], mul(rh, Math.tan(sp.roll))), mul(fh, Math.tan(sp.pitch))));
    const eB = qrotInv(s.q, cross(up, upDes));                    // erro de atitude no corpo
    const wSp = [6*eB[0], sp.yawRate, 6*eB[2]];                  // malha externa: P(ângulo)
    const I = this.b.I, kr = 25;                                  // malha interna: P(taxa) × inércia
    const tau = [I[0][0]*kr*(wSp[0]-s.w[0]), I[1][1]*kr*(wSp[1]-s.w[1]), I[2][2]*kr*(wSp[2]-s.w[2])];
    return { T: sp.throttle * this.thrustMax, tau };
  }
  mix({ T, tau }) {                                               // inverte [T,τx,τy,τz] = M·f (X-quad)
    const k = this.P.kQ / this.P.kT, a2 = this.P.A**2;
    return this.P.motors.map(m => T/4 - m.z*tau[0]/(4*a2) + m.x*tau[2]/(4*a2) - m.s*tau[1]/(4*k));
  }
  step(cmd, dt) {
    const fc = this.mix(cmd);
    for (let i = 0; i < 4; i++) {
      const wc = Math.sqrt(Math.min(Math.max(fc[i], 0), this.fMax) / this.P.kT), e = Math.exp(-dt / this.P.tauM);
      this.omega[i] = wc + (this.omega[i] - wc) * e;              // resposta NÃO instantânea
      this.f[i] = this.P.kT * this.omega[i]**2;
    }
    const s = this.s, tau = [0,0,0]; let T = 0;
    this.P.motors.forEach((m, i) => { T += this.f[i]; tau[0] -= m.z*this.f[i]; tau[2] += m.x*this.f[i]; tau[1] -= m.s*this.P.kQ/this.P.kT*this.f[i]; });
    const sp = Math.hypot(...s.v), drag = mul(s.v, -0.5*RHO*this.P.CdA*sp);
    const F = add(add(qrot(s.q, [0, T, 0]), [0, -this.b.mass*G, 0]), drag);
    this.s = rk4(s, this.b, F, tau, dt);
    if (this.s.p[1] < 0) {                                        // solo (SIMPLIFICADO): reação + atrito
      const v = this.s.v; this.s.p[1] = 0;
      this.s.v = [v[0]*0.98, Math.max(v[1], 0), v[2]*0.98]; this.s.w = mul(this.s.w, 0.9);
    }
  }
}
