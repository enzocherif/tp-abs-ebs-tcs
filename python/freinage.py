"""Braking (ABS, EBD) and traction (TCS) models, rewritten from the Simulink models of the lab.

    from freinage import simuler_abs, simuler_ebd, simuler_tcs

Each function returns a dict of numpy arrays (time histories) plus a few scalar results. The equations are the
ones of the Simulink models (`modeles/TP_ABS_CHERIF.slx`, `modeles/TP_EBS_CHERIF.slx`) block by block; the
README at the root of the repository lists them with the report's notation.

Integration: fixed step DT = 0.1 ms, the sampling period of the discrete controllers of the report (10 kHz).
The wheel equation is integrated semi-implicitly (the tyre force is linearised around the current slip), because
near standstill the tyre makes it very stiff; everything else is explicit Euler.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

DT = 1e-4                       # s, fixed step = sampling period of the discrete controllers
G = 9.81                        # m/s²

# Tyre-road friction coefficient as a function of the slip g (1-D Lookup Table of the Simulink models).
# Peak 0.95 at g = 0.2, 0.62 when the wheel is locked (g = 1).
G_TABLE = np.linspace(0.0, 1.0, 21)
F_TABLE = np.array([0, 0.60, 0.92, 0.94, 0.95, 0.93, 0.90, 0.85, 0.80, 0.75, 0.70, 0.67, 0.66, 0.65, 0.645,
                    0.64, 0.637, 0.635, 0.63, 0.625, 0.62])
G_OPT = 0.2                     # slip target of every controller (peak of the table)

# Roads (extension: the report only uses the dry road). The whole table and the Coulomb limit f are scaled.
ROUTES = {"sec": 1.0, "mouille": 0.7, "neige": 0.3, "verglas": 0.1}

CORRECTEURS = ("aucun", "pi", "pi_discret", "tor", "tor_ameliore")


def frottement(g, k_route: float = 1.0):
    """f(g) with the lookup table, linear extrapolation outside [0, 1] like the Simulink block."""
    g = np.asarray(g, dtype=float)
    f = np.interp(g, G_TABLE, F_TABLE)
    f = np.where(g < 0, F_TABLE[1] / G_TABLE[1] * g, f)                 # slope of the first segment
    f = np.where(g > 1, F_TABLE[-1] + (F_TABLE[-1] - F_TABLE[-2]) / 0.05 * (g - 1), f)
    return k_route * f


_FT = [float(x) for x in F_TABLE]
_PENTES = [(_FT[i + 1] - _FT[i]) / 0.05 for i in range(20)]


def _f(g: float, k_route: float) -> float:
    """Scalar version of frottement() (the simulation loops call it 100 000 times per run)."""
    i = 0 if g < 0 else (19 if g >= 1 else int(g * 20))
    return k_route * (_FT[i] + _PENTES[i] * (g - 0.05 * i))


def pente(g: float, k_route: float = 1.0) -> float:
    """df/dg of the table at g (segment slope), used by the semi-implicit wheel step."""
    i = 0 if g < 0 else (19 if g >= 1 else int(g * 20))
    return k_route * _PENTES[i]


@dataclass(frozen=True)
class Voiture:
    """Parameters of Cte_TP_ABS_CHERIF.m."""
    m: float = 1000.0           # kg
    v0: float = 27.77           # m/s (100 km/h)
    r: float = 0.3              # wheel radius (m)
    J: float = 0.5              # wheel inertia (kg·m²)
    f: float = 0.8              # friction limit of the "no slip" (Coulomb) regime
    h: float = 0.7              # height of the centre of gravity (m)
    d_av: float = 1.5           # CG to front axle (m)
    d_ar: float = 1.5           # CG to rear axle (m)
    Kp: float = 100.0
    Ki: float = 10.0
    Kd: float = 0.0
    Ts: float = 1e-4            # the constants file writes "Ts = 0,0001;", which MATLAB reads as Ts = 0
    tau_hydro: float = 0.01     # hydraulic lag 1/(0.01 s + 1)

    @property
    def L(self) -> float:
        return self.d_av + self.d_ar

    def modifier(self, **k) -> "Voiture":
        return replace(self, **k)


VOITURE = Voiture()


def consigne(t: float, type_: str, valeur: float) -> float:
    """Braking demand (N): step at t = 0 ("Freinage" block) or ramp from 0 ("Ramp" block, slope in N/s)."""
    return valeur if type_ == "echelon" else valeur * t


class Correcteur:
    """The ABS corrections of the "Subsystem1" block, on the slip error e = 0.2 − g.

    PI (continuous or discrete) and bang-bang: the output is dk/dt, where k in [0, 1] multiplies the brake torque
    (root "Integrator Limited" block, initial value 0, limits 0 and 1).
    Improved bang-bang (ABS_Control): the output is a force added to the driver's demand (report §3.9.3).
    """

    def __init__(self, nom: str, v: Voiture):
        if nom not in CORRECTEURS or nom == "aucun":
            raise ValueError(f"unknown controller {nom!r}, expected one of {CORRECTEURS[1:]}")
        self.nom, self.v = nom, v
        self.k = 0.0                            # factor on the brake torque
        self.integrale = 0.0                    # continuous PI: ∫e
        self.e_prec = 0.0                       # discrete PI: e[k-1]
        self.u_prec = 0.0                       # discrete PI: u[k-1]
        self.dti = 0.0                          # discrete PI: Discrete-Time Integrator state
        self.force = 0.0                        # ABS_Control: current_force (persistent)
        self.lisse = 0.0                        # ABS_Control: smoothed_force (persistent)

    def __call__(self, g: float) -> float:
        e = G_OPT - g
        v = self.v
        if self.nom == "pi":                    # "PID TEMPS CONTINU": Kp·e + Ki·∫e (Kd = 0)
            self.integrale += e * DT
            return v.Kp * e + v.Ki * self.integrale
        if self.nom == "pi_discret":            # "PID TEMPS DISCRET": velocity form + Discrete-Time Integrator
            u = self.u_prec + v.Kp * (e - self.e_prec) + self.dti
            self.dti += DT * v.Ki * v.Ts * e    # forward Euler, sample time 0.1 ms
            self.e_prec, self.u_prec = e, u
            return u
        if self.nom == "tor":                   # bang-bang ±400, integrated by the limited integrator
            return 400.0 if e > 0 else (-400.0 if e < 0 else 0.0)
        # "tor_ameliore": MATLAB function ABS_Control, called at every step (10 kHz)
        if e > 0:
            self.force += 100
        elif e < 0:
            self.force -= 100
        self.force = min(max(self.force, -5500.0), 2000.0)
        self.lisse = 0.5 * self.lisse + 0.5 * self.force
        return self.lisse

    def couple(self, g: float, F_dem: float) -> float:
        """Brake torque on the wheel for the demand F_dem (N) and the slip g; advances the controller by DT."""
        if self.nom == "tor_ameliore":
            return max(self.v.r * (F_dem + self(g)), 0.0)
        self.k = min(max(self.k + DT * self(g), 0.0), 1.0)
        return self.k * self.v.r * F_dem


def _pas_roue(omega: float, couple_frein: float, v_voit: float, N: float, v: Voiture, k_route: float) -> float:
    """One semi-implicit step of J·dω/dt = −C_frein + r·f(g)·N with g = 1 − r·ω / V, ω limited to [0, 1000]."""
    if v_voit <= 1e-6:
        return 0.0
    g = 1.0 - v.r * omega / v_voit
    c_route = v.r * _f(g, k_route) * N
    dc_domega = v.r * pente(g, k_route) * N * (-v.r / v_voit)       # ≤ 0 on the rising part of the table
    den = max(1.0 - DT / v.J * dc_domega, 0.5)
    omega += DT / v.J * (-couple_frein + c_route) / den
    if couple_frein >= 0:
        # f(0) = 0: a braked wheel cannot overtake the car. Near standstill the time step is longer than the
        # wheel's time constant, so without this the wheel overshoots, g < 0 and the tyre pushes the car.
        omega = min(omega, v_voit / v.r)
    return min(max(omega, 0.0), 1000.0)


def _sortie(hist: dict, t_arret: float | None) -> dict:
    out = {k: np.asarray(x) for k, x in hist.items()}
    out["t_arret"] = t_arret
    out["distance"] = float(out["x"][-1])
    return out


def simuler_abs(correcteur: str = "aucun", type_: str = "echelon", valeur: float = 3000.0,
                v: Voiture = VOITURE, route: str = "sec", t_max: float = 10.0, hydraulique: bool = True,
                pas_enreg: int = 10) -> dict:
    """Model of TP_ABS_CHERIF.slx: one wheel and a quarter of the car (4 identical wheels, N = m·g/4).

    Car:   m·dV/dt = −4·F_frein,  F_frein = F_dem if F_dem ≤ f·N, else f(g)·N        ("Modèle de Freinage")
    Wheel: J·dω/dt = −k·r·F_dem + r·f(g)·N,  V_roue = r·ω                          ("Roue")
    Slip:  g = 1 − V_roue / V_voiture
    F_dem goes through the hydraulic lag 1/(0.01 s + 1). k = 1 without ABS; with the PI and bang-bang ABS dk/dt
    is the controller output and k stays in [0, 1]. The improved bang-bang (ABS_Control) is wired as in the
    report (§3.9.3): C_frein = r·F_dem + r·force_correction, kept ≥ 0. The run stops when V ≤ 0.0001 m/s.
    """
    kr = ROUTES[route]
    N = v.m * G / 4
    corr = Correcteur(correcteur, v) if correcteur != "aucun" else None
    V, omega, x, F_dem, c_frein = v.v0, v.v0 / v.r, 0.0, 0.0, 0.0
    hist = {n: [] for n in ("t", "v_voiture", "v_roue", "g", "f_dem", "c_frein", "f_frein", "x")}
    t_arret = None
    n_pas = int(round(t_max / DT))
    for i in range(n_pas + 1):
        t = i * DT
        cible = consigne(t, type_, valeur)
        F_dem = F_dem + DT / v.tau_hydro * (cible - F_dem) if hydraulique else cible
        g = 1.0 - v.r * omega / V if V > 1e-6 else 1.0
        F = F_dem if F_dem <= kr * v.f * N else _f(g, kr) * N
        if i % pas_enreg == 0:
            for n, val in zip(hist, (t, V, v.r * omega, g, F_dem, c_frein, F, x)):
                hist[n].append(val)
        if V <= 1e-4:
            t_arret = t
            break
        c_frein = corr.couple(g, F_dem) if corr else v.r * F_dem
        omega = _pas_roue(omega, c_frein, V, N, v, kr)
        x += V * DT
        V = max(V - DT * 4 * F / v.m, 0.0)
        omega = min(omega, V / v.r)              # braked wheel: never faster than the car
    return _sortie(hist, t_arret)


def charges(a: float, v: Voiture) -> tuple[float, float]:
    """Axle loads during braking (report eq. 2 and 3, |a| as in the model): N_av, N_ar."""
    transfert = v.m * abs(a) * v.h / v.L
    return v.m * G * v.d_ar / v.L + transfert, v.m * G * v.d_av / v.L - transfert


def simuler_ebd(ebd: bool = True, type_: str = "echelon", valeur: float = 2500.0, correcteur: str = "aucun",
                v: Voiture = VOITURE, route: str = "sec", t_max: float = 12.0, pas_enreg: int = 10) -> dict:
    """Model of TP_EBS_CHERIF.slx: front and rear axles with load transfer.

    Loads:   N_av = m·g·d_ar/L + m·|a|·h/L,  N_ar = m·g·d_av/L − m·|a|·h/L,  a = dV/dt
    Axle i:  F_i = F_dem,i if F_dem,i ≤ f·N_i, else f(g_i)·N_i;   m·dV/dt = −(F_av + F_ar)
    Wheel i: J·dω_i/dt = −k_i·r·F_dem,i + r·f(g_i)·N_i / 2
    Without EBD each axle receives the full demand (F_dem,i = F_dem). With EBD ("Répartition Du Freinage")
    F_dem,i = F_dem·N_i/(N_av + N_ar), so the two axles share the demand in proportion to their load.
    """
    kr = ROUTES[route]
    corrs = [Correcteur(correcteur, v) if correcteur != "aucun" else None for _ in range(2)]
    V, x, a = v.v0, 0.0, 0.0
    om = [v.v0 / v.r, v.v0 / v.r]
    hist = {n: [] for n in ("t", "v_voiture", "v_av", "v_ar", "g_av", "g_ar", "N_av", "N_ar", "F_av", "F_ar",
                            "dem_av", "dem_ar", "x")}
    t_arret = None
    for i in range(int(round(t_max / DT)) + 1):
        t = i * DT
        dem = consigne(t, type_, valeur)
        N = charges(a, v)
        d = [dem * N[0] / sum(N), dem * N[1] / sum(N)] if ebd else [dem, dem]
        gs = [1.0 - v.r * o / V if V > 1e-6 else 1.0 for o in om]
        F = [d[j] if d[j] <= kr * v.f * N[j] else _f(gs[j], kr) * N[j] for j in range(2)]
        if i % pas_enreg == 0:
            for n, val in zip(hist, (t, V, v.r * om[0], v.r * om[1], gs[0], gs[1], N[0], N[1], F[0], F[1],
                                     d[0], d[1], x)):
                hist[n].append(val)
        if V <= 1e-5:
            t_arret = t
            break
        for j in range(2):
            c = corrs[j].couple(gs[j], d[j]) if corrs[j] else v.r * d[j]
            om[j] = _pas_roue(om[j], c, V, N[j] / 2, v, kr)
        a = -(F[0] + F[1]) / v.m
        x += V * DT
        V = max(V + DT * a, 0.0)
        om = [min(o, V / v.r) for o in om]
    return _sortie(hist, t_arret)


# ---------------------------------------------------------------------------------------------------- traction
@dataclass(frozen=True)
class Moteur:
    """Electric drive. R, Kb, Km, J, b, m, r and the 400 V battery come from Cte_Traction.m; I_max and tau_i are
    added (the lab model has no current limit, so its motor produced 28 000 N·m at standstill)."""
    R: float = 0.01             # Ω, winding resistance
    Kb: float = 0.7             # V/(rad/s), back-EMF constant
    Km: float = 0.7             # N·m/A, torque constant
    J: float = 0.5              # kg·m², rotor + wheel
    b: float = 0.00005          # N·m·s, viscous friction
    m: float = 1500.0           # kg
    r: float = 0.3              # m
    U_max: float = 400.0        # V
    I_max: float = 8000.0       # A: 5600 N·m at the wheel, more than the dry-road grip (4200 N·m)
    tau_i: float = 0.005        # s, response time of the inverter's current loop

    def couple_max(self, omega: float) -> float:
        """Torque available at the wheel speed omega: current limit, then voltage limit (back-EMF)."""
        return self.Km * max(min(self.I_max, (self.U_max - self.Kb * omega) / self.R), 0.0)

    def modifier(self, **k) -> "Moteur":
        return replace(self, **k)


MOTEUR = Moteur()


def simuler_tcs(correcteur: str = "aucun", pedale: float = 1.0, mot: Moteur = MOTEUR, route: str = "sec",
                t_max: float = 10.0, v_cible: float | None = 100 / 3.6, pas_enreg: int = 10) -> dict:
    """Standing start with traction control (extension, after tcs2.slx and Cte_Traction.m; not in the report).

    Motor:  i follows i_ref = k·pedale·min(I_max, (U_max − Kb·ω)/R) with the time constant tau_i;  C_m = Km·i
    Wheel:  J·dω/dt = C_m − b·ω − r·F,   F = f(s)·m·g   (one equivalent driven wheel, as in tcs2.slx)
    Car:    m·dV/dt = F
    Slip:   s = (V_roue − V) / max(V_roue, V, 1 m/s)   (mirror of the braking slip; 1 m/s avoids 0/0 at rest)
    The TCS uses the ABS controllers on e = 0.2 − s: their output is dk/dt and k in [0, 1] scales the motor
    torque (k = 1 without TCS). The run stops at t_max or when V reaches v_cible (default 100 km/h).
    """
    kr = ROUTES[route]
    corr = Correcteur(correcteur, VOITURE) if correcteur != "aucun" else None
    N = mot.m * G
    V, omega, i_m, x, k = 0.0, 0.0, 0.0, 0.0, (0.0 if corr else 1.0)
    hist = {n: [] for n in ("t", "v_voiture", "v_roue", "g", "k", "couple", "F", "x")}
    t_cible = None
    for n in range(int(round(t_max / DT)) + 1):
        t = n * DT
        vr = mot.r * omega
        s = (vr - V) / max(vr, V, 1.0)
        F = _f(s, kr) * N
        if n % pas_enreg == 0:
            for nom, val in zip(hist, (t, V, vr, s, k, mot.Km * i_m, F, x)):
                hist[nom].append(val)
        if v_cible is not None and V >= v_cible:
            t_cible = t
            break
        if corr:
            k = min(max(k + DT * corr(s), 0.0), 1.0)
        i_ref = k * pedale * mot.couple_max(omega) / mot.Km
        i_m += DT / mot.tau_i * (i_ref - i_m)
        # semi-implicit wheel step (tyre force linearised in ω)
        dF_domega = pente(s, kr) * N * mot.r / max(vr, V, 1.0)
        den = 1.0 + DT / mot.J * mot.r * dF_domega if dF_domega > 0 else 1.0
        omega = max(omega + DT / mot.J * (mot.Km * i_m - mot.b * omega - mot.r * F) / den, 0.0)
        x += V * DT
        V = max(V + DT * F / mot.m, 0.0)
    out = {k_: np.asarray(x_) for k_, x_ in hist.items()}
    out["t_cible"] = t_cible
    out["distance"] = float(out["x"][-1])
    return out


def resume(r: dict) -> dict:
    """Stopping distance, stopping time and mean slip of a braking run."""
    g = r["g"] if "g" in r else np.maximum(r["g_av"], r["g_ar"])
    roule = r["v_voiture"] > 0.5
    return {"distance": r["distance"], "t_arret": r["t_arret"],
            "g_moyen": float(np.mean(g[roule])) if roule.any() else float("nan")}
