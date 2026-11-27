// Corpo rígido 6DOF, RK4. ṗ=v, v̇=F/m, q̇=½q⊗(0,ω), ω̇=I⁻¹(τ−ω×Iω). Mundo: p,v; corpo: ω,τ.
import { add, mul, cross, m3v, qmul, qnorm } from './math.js';
const deriv = (s, b, F, tau) => ({
  p: s.v, v: mul(F, 1/b.mass), q: qmul(s.q, [0, ...s.w]).map(x => x*0.5),
  w: m3v(b.Iinv, add(tau, mul(cross(s.w, m3v(b.I, s.w)), -1))) });
const off = (s, d, h) => ({ p: add(s.p, mul(d.p, h)), v: add(s.v, mul(d.v, h)),
  q: s.q.map((x, i) => x + d.q[i]*h), w: add(s.w, mul(d.w, h)) });
export function rk4(s, b, F, tau, h) {
  const k1 = deriv(s, b, F, tau), k2 = deriv(off(s, k1, h/2), b, F, tau);
  const k3 = deriv(off(s, k2, h/2), b, F, tau), k4 = deriv(off(s, k3, h), b, F, tau);
  const c = h/6, sum = (a, b2, c2, d) => a.map((_, i) => (a[i] + 2*b2[i] + 2*c2[i] + d[i])*c);
  return { p: add(s.p, sum(k1.p, k2.p, k3.p, k4.p)), v: add(s.v, sum(k1.v, k2.v, k3.v, k4.v)),
    q: qnorm(s.q.map((x, i) => x + sum(k1.q, k2.q, k3.q, k4.q)[i])), w: add(s.w, sum(k1.w, k2.w, k3.w, k4.w)) };
}
