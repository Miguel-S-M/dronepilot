// Matemática em dupla precisão (números JS). Vetores = [x,y,z]; quaternion = [w,x,y,z] (corpo -> mundo).
export const add = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]];
export const sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
export const mul = (a, s) => [a[0]*s, a[1]*s, a[2]*s];
export const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
export const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
export const len = (a) => Math.sqrt(dot(a, a));
export const norm = (a) => { const l = len(a); return l > 1e-12 ? mul(a, 1/l) : [0,1,0]; };
export const qmul = (a, b) => [
  a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
  a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
export const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
export const qnorm = (q) => { const n = Math.hypot(...q); return q.map(x => x/n); };
export const qrot = (q, v) => qmul(qmul(q, [0, ...v]), qconj(q)).slice(1);       // corpo -> mundo
export const qrotInv = (q, v) => qrot(qconj(q), v);                              // mundo -> corpo
export const m3v = (m, v) => [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
export function m3inv(m) {
  const [[a,b,c],[d,e,f],[g,h,i]] = m;
  const det = a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g);
  if (Math.abs(det) < 1e-300) throw new Error('Tensor de inércia singular');
  return [[(e*i-f*h)/det, (c*h-b*i)/det, (b*f-c*e)/det],
          [(f*g-d*i)/det, (a*i-c*g)/det, (c*d-a*f)/det],
          [(d*h-e*g)/det, (b*g-a*h)/det, (a*e-b*d)/det]];
}
