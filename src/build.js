// Monta o drone a partir da seleção do usuário e calcula as grandezas derivadas (estimadas).
import { parts } from './parts.js';
import { Quad, makeParams, G } from './quad.js';
export const defaultSel = { frame: 'f5', motor: 'm2306a', prop: 'p5', battery: 'b4s1500', esc: 'e45', imu: 'imu1', gps: 'gps0', baro: 'baro1', mag: 'mag0' };
const get = (k, id) => parts[k].find(x => x.id === id) ?? parts[k].find(x => x.id === defaultSel[k]);
const ETA = 0.65;                                              // [EST] eficiência motor+ESC+hélice
export function buildFromSelection(sel = {}) {
  const s = Object.fromEntries(Object.keys(defaultSel).map(k => [k, get(k, sel[k] ?? defaultSel[k])]));
  const V = 3.7 * s.battery.S, wMax = s.motor.kv * V * 0.85 * 2*Math.PI/60;   // 0,85 = fator de carga [EST]
  const P = makeParams({ arm: s.frame.wb/2, Ct: s.prop.Ct, Cq: s.prop.Cq, D: s.prop.D, wMax, CdA: s.frame.CdA });
  const r = s.frame.wb * 0.3;
  const comps = [ { m: s.frame.mass, pos: [0,0,0], dims: [r, .02, r] }, { m: s.battery.mass, pos: [0,.02,0], dims: [.075, .03, .035] },
    { m: s.esc.mass, pos: [0,-.01,0] }, ...['imu','gps','baro','mag'].map(k => ({ m: s[k].mass, pos: [0,.015,0] })),
    ...P.motors.map(m => ({ m: s.motor.mass + s.prop.mass, pos: [m.x, 0, m.z] })) ];
  return { s, V, P, quad: new Quad(P, comps) };
}
export function analyze(sel) {
  const { s, V, P, quad } = buildFromSelection(sel), m = quad.b.mass, warns = [];
  const wh = Math.sqrt(m*G/4/P.kT), Ih = 4*P.kQ*wh**3/ETA/V, Imax = 4*P.kQ*P.wMax**3/ETA/V;
  const twr = quad.thrustMax/(m*G), flightMin = s.battery.mAh/1000*0.8/Ih*60;
  if (s.prop.D > s.frame.maxProp + 1e-9) warns.push('Hélice maior que o máximo da estrutura.');
  if (Imax/4 > s.motor.imax) warns.push(`Corrente máx. por motor (~${(Imax/4).toFixed(0)} A) acima do limite do motor (${s.motor.imax} A).`);
  if (Imax/4 > s.esc.imax) warns.push(`Corrente máx. por motor (~${(Imax/4).toFixed(0)} A) acima do limite do ESC (${s.esc.imax} A).`);
  if (Imax > s.battery.C*s.battery.mAh/1000) warns.push('Corrente total acima da capacidade de descarga da bateria.');
  if (twr < 1) warns.push('Empuxo máximo menor que o peso: não decola.'); else if (twr < 2) warns.push('Relação empuxo/peso baixa (< 2): pouca margem de controle.');
  return { mass: m, cg: quad.b.cg, twr, thrustMax: quad.thrustMax, hoverThrottle: quad.hoverThrottle, hoverCurrent: Ih, maxCurrent: Imax,
    flightMin, voltage: V, maxRpm: P.wMax*60/2/Math.PI, warns };
}
