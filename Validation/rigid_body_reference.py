"""
Referência em Python do núcleo físico 6DOF do Drone Simulator (Fase 1, etapa 1.2).

Implementa EXATAMENTE as mesmas equações do C# (Assets/_Project/Physics):

    ṗ = v                                   (posição, mundo)
    v̇ = F_mundo / m                         (velocidade, mundo)
    q̇ = 1/2 · q ⊗ (0, ω_corpo)              (orientação, corpo -> mundo)
    ω̇ = I⁻¹ · ( τ_corpo - ω × (I·ω) )      (Euler, velocidade angular no corpo)

Integrador: Runge-Kutta de 4a ordem, com renormalização do quaternion a cada passo.
Status de validação: "validado por referência matemática" (soluções analíticas).
"""
import json
import numpy as np


# ---------- quaternions [w, x, y, z] ----------
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw*bw - ax*bx - ay*by - az*bz,
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw])


def qrot(q, v):
    """Rotaciona v (corpo) para o mundo: q ⊗ (0,v) ⊗ q*"""
    qv = np.array([0.0, *v])
    qc = np.array([q[0], -q[1], -q[2], -q[3]])
    return qmul(qmul(q, qv), qc)[1:]


def qnorm(q):
    return q / np.linalg.norm(q)


# ---------- dinâmica ----------
class Body:
    def __init__(self, mass, inertia):
        self.m = mass
        self.I = np.array(inertia, dtype=float)      # tensor 3x3 (corpo)
        self.Iinv = np.linalg.inv(self.I)


def deriv(s, body, F_world, tau_body):
    p, v, q, w = s
    dp = v
    dv = F_world / body.m
    dq = 0.5 * qmul(q, np.array([0.0, *w]))
    dw = body.Iinv @ (tau_body - np.cross(w, body.I @ w))
    return (dp, dv, dq, dw)


def add(s, d, h):
    return tuple(x + h*dx for x, dx in zip(s, d))


def rk4_step(s, body, F_world, tau_body, h):
    k1 = deriv(s, body, F_world, tau_body)
    k2 = deriv(add(s, k1, h/2), body, F_world, tau_body)
    k3 = deriv(add(s, k2, h/2), body, F_world, tau_body)
    k4 = deriv(add(s, k3, h), body, F_world, tau_body)
    new = tuple(x + h/6*(a + 2*b + 2*c + d)
                for x, a, b, c, d in zip(s, k1, k2, k3, k4))
    p, v, q, w = new
    return (p, v, qnorm(q), w)


def simulate(s0, body, F, tau, h, T):
    s = s0
    n = int(round(T/h))
    for _ in range(n):
        s = rk4_step(s, body, F, tau, h)
    return s


def state(p=(0, 0, 0), v=(0, 0, 0), q=(1, 0, 0, 0), w=(0, 0, 0)):
    return (np.array(p, float), np.array(v, float),
            np.array(q, float), np.array(w, float))


# ---------- testes de validação ----------
results = {}
H, T = 1e-3, 10.0

# T1: queda livre com velocidade inicial (solução analítica exata)
m, g = 1.2, 9.80665
body = Body(m, np.eye(3))
s = simulate(state(p=(0, 100, 0), v=(3, 5, 0)), body,
             np.array([0, -m*g, 0]), np.zeros(3), H, 5.0)
exp_p = np.array([3*5, 100 + 5*5 - 0.5*g*25, 0])
exp_v = np.array([3, 5 - g*5, 0])
results["T1_free_fall"] = dict(
    err_pos=float(np.linalg.norm(s[0]-exp_p)),
    err_vel=float(np.linalg.norm(s[1]-exp_v)))

# T2: torque constante em corpo esférico (ω = τ/I · t; ângulo = ½αt² em torno de z)
Iz = 0.05
body = Body(1.0, np.eye(3)*Iz)
tau = np.array([0, 0, 0.01])
t = 4.0
s = simulate(state(), body, np.zeros(3), tau, H, t)
alpha = tau[2]/Iz
angle = 0.5*alpha*t*t
exp_q = np.array([np.cos(angle/2), 0, 0, np.sin(angle/2)])
results["T2_constant_torque"] = dict(
    err_omega=float(abs(s[3][2] - alpha*t)),
    err_quat=float(min(np.linalg.norm(s[2]-exp_q), np.linalg.norm(s[2]+exp_q))))

# T3: corpo axissimétrico sem torque
#     ω3 constante; (ω1, ω2) giram com Ω = (I3 - I1)/I1 · ω3
I1, I3 = 0.02, 0.04
body = Body(1.0, np.diag([I1, I1, I3]))
w0 = np.array([2.0, 0.0, 30.0])
s = simulate(state(w=w0), body, np.zeros(3), np.zeros(3), H, T)
Om = (I3 - I1)/I1 * w0[2]
exp_w = np.array([w0[0]*np.cos(Om*T), w0[0]*np.sin(Om*T), w0[2]])
results["T3_symmetric_top"] = dict(err_omega=float(np.linalg.norm(s[3]-exp_w)))

# T4: corpo assimétrico sem torque (efeito Dzhanibekov):
#     energia cinética e momento angular (mundo) conservados
body = Body(1.0, np.diag([0.01, 0.02, 0.03]))
w0 = np.array([0.1, 20.0, 0.1])
s0 = state(w=w0, q=qnorm(np.array([0.9, 0.1, 0.3, 0.2])))


def energy(s):
    return 0.5 * s[3] @ (body.I @ s[3])


def L_world(s):
    return qrot(s[2], body.I @ s[3])


sT = simulate(s0, body, np.zeros(3), np.zeros(3), H, T)
results["T4_asymmetric_torque_free"] = dict(
    rel_energy_drift=float(abs(energy(sT)-energy(s0))/energy(s0)),
    rel_L_drift=float(np.linalg.norm(L_world(sT)-L_world(s0))/np.linalg.norm(L_world(s0))),
    quat_norm_err=float(abs(np.linalg.norm(sT[2]) - 1)))
ref_T4 = dict(q=sT[2].tolist(), w=sT[3].tolist())


# T5: ordem de convergência do RK4 no mesmo problema do T3 (esperado: razão ≈ 16 ao dividir h por 2)
def _err_T3(h):
    b = Body(1.0, np.diag([I1, I1, I3]))
    r = simulate(state(w=np.array([2.0, 0.0, 30.0])), b, np.zeros(3), np.zeros(3), h, T)
    return float(np.linalg.norm(r[3]-exp_w))


ratio = _err_T3(2e-3) / _err_T3(1e-3)
results["T5_rk4_convergence_order"] = dict(ratio_deviation_from_16=float(abs(ratio - 16.0)))

limits = dict(T1_free_fall=1e-9, T2_constant_torque=1e-8,
              T3_symmetric_top=1e-5, T4_asymmetric_torque_free=1e-7,
              T5_rk4_convergence_order=0.5)
ok = True
for name, vals in results.items():
    for k, v in vals.items():
        good = v < limits[name]
        ok &= good
        print(f"{'OK    ' if good else 'FALHOU'} {name}.{k} = {v:.3e} (limite {limits[name]:.0e})")
print("\nTODOS OS TESTES PASSARAM" if ok else "\nHÁ FALHAS")
print("\nReferência T4 (teste cruzado em C#):", json.dumps(ref_T4))
json.dump(dict(T4=ref_T4), open("reference_values.json", "w"), indent=2)
