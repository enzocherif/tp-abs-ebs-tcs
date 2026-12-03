"""Figures of the report (README at the root of the repository).

    python figures_rapport.py                 # writes the PNGs into ../docs/figures/
    python figures_rapport.py abs tcs         # only some of them

All figures are recomputed with the models in freinage.py: if a model changes, run this script again.
"""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from freinage import (CORRECTEURS, F_TABLE, G, G_TABLE, MOTEUR, ROUTES, VOITURE, charges, frottement, resume,
                      simuler_abs, simuler_ebd, simuler_tcs)

SORTIE = Path(__file__).resolve().parent.parent / "docs" / "figures"

VOIT = "#2B6CB0"        # car speed
ROUE = "#E07A1F"        # wheel speed (front wheel in the EBD figures)
ARR = "#8E44AD"         # rear wheel
CIBLE = "#2E9E5B"       # slip target 0.2
GRIS = "#8A8F98"
NOM_CORR = {"aucun": "no ABS", "pi": "PI, continuous time", "pi_discret": "PI, discrete time (10 kHz)",
            "tor": "bang-bang", "tor_ameliore": "improved bang-bang"}
COUL_CORR = {"aucun": "#B03A2E", "pi": "#2B6CB0", "pi_discret": "#5DADE2", "tor": "#D68910",
             "tor_ameliore": "#2E9E5B"}
ROUTE_EN = {"sec": "dry", "mouille": "wet", "neige": "snow", "verglas": "ice"}
# Table 2 of the report: stopping distance (m) for 2000, 4000 and 6000 N
TABLEAU_2 = {"pi": (49.59, 43.76, 43.67), "pi_discret": (49.59, 43.82, 43.67), "tor": (49.46, 41.66, 41.65),
             "tor_ameliore": (41.98, 42.71, 41.70)}

plt.rcParams.update({"figure.dpi": 110, "savefig.dpi": 140, "axes.grid": True, "grid.alpha": 0.3,
                     "axes.spines.top": False, "axes.spines.right": False, "font.size": 9.5,
                     "axes.titlesize": 10.5, "legend.fontsize": 8.5, "legend.frameon": False})


def _enregistrer(fig, nom: str) -> None:
    SORTIE.mkdir(parents=True, exist_ok=True)
    fig.savefig(SORTIE / nom, bbox_inches="tight")
    plt.close(fig)
    print("  ", nom)


def _vitesses(ax, r, titre):
    ax.plot(r["t"], r["v_voiture"] * 3.6, color=VOIT, label="car")
    ax.plot(r["t"], r["v_roue"] * 3.6, color=ROUE, label="wheel")
    fin = f"stops in {r['t_arret']:.2f} s, {r['distance']:.1f} m" if r["t_arret"] else ""
    ax.set(title=titre, xlabel="time (s)", ylabel="speed (km/h)")
    ax.text(0.98, 0.95, fin, transform=ax.transAxes, ha="right", va="top", fontsize=8.5, color="#333")


def _glissement(ax, r):
    ax.plot(r["t"], r["g"], color=ROUE)
    ax.axhline(0.2, color=CIBLE, ls="--", lw=1)
    ax.set(xlabel="time (s)", ylabel="slip g", ylim=(-0.05, 1.05))


# --------------------------------------------------------------------------------------------- 1. tyre
def pneu() -> None:
    """f(g) lookup table: grip as a function of the wheel slip."""
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    g = np.linspace(0, 1, 401)
    for route, k in ROUTES.items():
        ax.plot(g, frottement(g, k), lw=2 if route == "sec" else 1.3,
                label=f"{ROUTE_EN[route]} (×{k:g})" + (" — the lab's table" if route == "sec" else ""))
    ax.plot(G_TABLE, F_TABLE, "o", ms=3.5, color="#1F3A5F")
    ax.axvline(0.2, color=CIBLE, ls="--", lw=1)
    ax.annotate("peak 0.95 at g = 0.2:\ntarget of every ABS controller", (0.2, 0.95), (0.3, 1.0), fontsize=8.5,
                arrowprops=dict(arrowstyle="->", color="#555"))
    ax.annotate("locked wheel: 0.62", (1.0, 0.62), (0.72, 0.42), fontsize=8.5,
                arrowprops=dict(arrowstyle="->", color="#555"))
    ax.set(title="Tyre–road friction coefficient f(g) (1-D Lookup Table of the models)",
           xlabel="slip g = 1 − V_wheel / V_car", ylabel="f(g)", ylim=(0, 1.08), xlim=(0, 1.02))
    ax.legend(loc="lower right")
    _enregistrer(fig, "01_pneu.png")


# --------------------------------------------------------------------------------------------- 2. without ABS
def sans_abs() -> None:
    cas = [("echelon", 1000, "step 1000 N"), ("echelon", 3000, "step 3000 N"), ("rampe", 200, "ramp 200 N/s"),
           ("rampe", 600, "ramp 600 N/s")]
    fig, axs = plt.subplots(2, 4, figsize=(14, 5.6), sharex="col", gridspec_kw={"height_ratios": [1.6, 1]})
    for j, (ty, val, titre) in enumerate(cas):
        r = simuler_abs("aucun", ty, val)
        _vitesses(axs[0, j], r, f"No ABS, {titre}")
        _glissement(axs[1, j], r)
        axs[0, j].set_xlabel("")
    axs[0, 0].legend(loc="lower left")
    fig.suptitle("Braking without ABS: past f·N = 1962 N per wheel the wheel locks (g = 1) and the car slides",
                 y=1.0)
    fig.tight_layout()
    _enregistrer(fig, "02_sans_abs.png")


# --------------------------------------------------------------------------------------------- 3. ABS controllers
def abs_correcteurs() -> None:
    cas = [("echelon", 3000, "step 3000 N"), ("echelon", 6000, "step 6000 N"), ("rampe", 600, "ramp 600 N/s")]
    corrs = ["pi", "pi_discret", "tor", "tor_ameliore"]
    fig, axs = plt.subplots(len(corrs), 3, figsize=(13, 11), sharex=True, sharey=True)
    for i, c in enumerate(corrs):
        for j, (ty, val, titre) in enumerate(cas):
            r = simuler_abs(c, ty, val)
            ax = axs[i, j]
            ax.plot(r["t"], r["v_voiture"] * 3.6, color=VOIT, label="car")
            ax.plot(r["t"], r["v_roue"] * 3.6, color=ROUE, lw=0.9, label="wheel")
            a2 = ax.twinx()
            roule = r["v_voiture"] > 3 / 3.6           # the slip is meaningless near standstill
            a2.plot(r["t"][roule], r["g"][roule], color=GRIS, lw=0.6, alpha=0.8)
            a2.axhline(0.2, color=CIBLE, ls="--", lw=1)
            a2.set_ylim(0, 1.0)
            a2.grid(False)
            a2.spines["top"].set_visible(False)
            if j < 2:
                a2.set_yticklabels([])
            else:
                a2.set_ylabel("slip g (grey)")
            ax.set_title(f"{NOM_CORR[c]}, {titre}")
            ax.text(0.98, 0.95, f"{r['distance']:.1f} m, mean g = {resume(r)['g_moyen']:.2f}",
                    transform=ax.transAxes, ha="right", va="top", fontsize=8.5)
            if j == 0:
                ax.set_ylabel("speed (km/h)")
            if i == len(corrs) - 1:
                ax.set_xlabel("time (s)")
    axs[0, 0].legend(loc="lower left")
    fig.suptitle("The four ABS controllers: speeds (left axis) and slip (right axis, target 0.2 dashed)", y=1.0)
    fig.tight_layout()
    _enregistrer(fig, "03_abs_correcteurs.png")


def zoom_abs() -> None:
    """First 0.6 s of a 6000 N step: how each controller reaches the 0.2 slip."""
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.8))
    for c in CORRECTEURS:
        r = simuler_abs(c, "echelon", 6000, t_max=0.25, pas_enreg=1)
        axs[0].plot(r["t"], r["g"], color=COUL_CORR[c], lw=1.2, label=NOM_CORR[c])
        axs[1].plot(r["t"], r["c_frein"], color=COUL_CORR[c], lw=1.0)
    axs[0].axhline(0.2, color=CIBLE, ls="--", lw=1)
    axs[0].set(title="Slip, 6000 N step", xlabel="time (s)", ylabel="g", ylim=(-0.02, 1.02))
    axs[1].set(title="Brake torque actually applied to the wheel", xlabel="time (s)", ylabel="N·m")
    axs[0].legend(loc="center right")
    fig.suptitle("First quarter of a second of a 6000 N step", y=1.02)
    fig.tight_layout()
    _enregistrer(fig, "04_zoom_abs.png")


def tableau() -> None:
    """Stopping distances against Table 2 of the report."""
    forces = (2000, 4000, 6000)
    corrs = ["pi", "pi_discret", "tor", "tor_ameliore"]
    fig, ax = plt.subplots(figsize=(10, 3.9))
    largeur = 0.2
    for i, c in enumerate(corrs):
        d = [simuler_abs(c, "echelon", F)["distance"] for F in forces]
        x = np.arange(3) + (i - 1.5) * largeur
        ax.bar(x, d, largeur * 0.9, color=COUL_CORR[c], label=NOM_CORR[c])
        ax.plot(x, TABLEAU_2[c], "_", color="k", ms=15, mew=2)
        for xi, di, ri in zip(x, d, TABLEAU_2[c]):
            ax.text(xi, di + 0.6, f"{di:.1f}", ha="center", fontsize=7.5)
    d0 = [simuler_abs("aucun", "echelon", F)["distance"] for F in forces]
    ax.plot(np.arange(3), d0, "x", color=COUL_CORR["aucun"], ms=9, mew=2, label="no ABS")
    for xi, di in enumerate(d0):
        if di > 55:                                  # at 2000 N it sits on the bars
            ax.text(xi + 0.08, di, f"{di:.1f}", va="center", fontsize=7.5, color=COUL_CORR["aucun"])
    ax.plot([], [], "_", color="k", ms=15, mew=2, label="Table 2 of the report")
    ax.set_xticks(range(3), [f"{F} N" for F in forces])
    ax.set(ylim=(35, 66), ylabel="stopping distance (m)", title="Stopping distance from 100 km/h: Python "
           "(bars) against Table 2 of the report (black lines)")
    ax.legend(ncol=6, loc="upper center", bbox_to_anchor=(0.5, -0.1), fontsize=8)
    _enregistrer(fig, "05_tableau_distances.png")


# --------------------------------------------------------------------------------------------- 4. EBD
def transfert() -> None:
    a = np.linspace(0, 10, 101)
    Nav, Nar = np.array([charges(x, VOITURE) for x in a]).T
    fig, ax = plt.subplots(figsize=(7, 3.6))
    ax.plot(a, Nav, color=ROUE, label="front axle N_av")
    ax.plot(a, Nar, color=ARR, label="rear axle N_ar")
    ax.axvline(5, color=GRIS, ls=":", lw=1)
    n5 = charges(5, VOITURE)
    ax.annotate(f"|a| = 5 m/s² (report §4.3):\nN_av = {n5[0]:.0f} N, N_ar = {n5[1]:.0f} N", (5, n5[1]),
                (5.6, 2000), fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#555"))
    ax.set(title="Load transfer when braking (m = 1000 kg, h = 0.7 m, L = 3 m)", xlabel="deceleration |a| (m/s²)",
           ylabel="axle load (N)", ylim=(0, 8500))
    ax.legend(loc="upper left")
    _enregistrer(fig, "06_transfert_charge.png")


def ebd() -> None:
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.8), sharey=True)
    cas = [(False, 2500), (True, 2500), (False, 8000), (True, 8000)]
    for ax, (avec, F) in zip(axs, cas):
        r = simuler_ebd(avec, "echelon", F, t_max=15)
        ax.plot(r["t"], r["v_voiture"] * 3.6, color=VOIT, label="car")
        ax.plot(r["t"], r["v_av"] * 3.6, color=ROUE, label="front wheel")
        ax.plot(r["t"], r["v_ar"] * 3.6, color=ARR, label="rear wheel")
        ax.set(title=f"{F} N, {'with' if avec else 'without'} EBD", xlabel="time (s)")
        ax.text(0.98, 0.95, f"stops in {r['t_arret']:.1f} s\n{r['distance']:.0f} m", transform=ax.transAxes,
                ha="right", va="top", fontsize=8.5)
    axs[0].set_ylabel("speed (km/h)")
    axs[0].legend(loc="lower left")
    fig.suptitle("Two axles with load transfer, no ABS. Without EBD the rear wheel locks first; with EBD the "
                 "two axles share the demand", y=1.02)
    fig.tight_layout()
    _enregistrer(fig, "07_ebd.png")


# --------------------------------------------------------------------------------------------- 5. extensions
def routes() -> None:
    """Stopping distance from 100 km/h on each road, 6000 N step (extension)."""
    corrs = ["aucun", "pi", "tor", "tor_ameliore"]
    fig, ax = plt.subplots(figsize=(9, 3.8))
    largeur = 0.2
    for i, c in enumerate(corrs):
        d = []
        for route in ROUTES:
            r = simuler_abs(c, "echelon", 6000, route=route, t_max=60)
            d.append(r["distance"])
        x = np.arange(4) + (i - 1.5) * largeur
        ax.bar(x, d, largeur * 0.9, color=COUL_CORR[c], label=NOM_CORR[c])
        for xi, di in zip(x, d):
            ax.text(xi, di * 1.03, f"{di:.0f}", ha="center", fontsize=7.5)
    ax.set_yscale("log")
    ax.set_xticks(range(4), [ROUTE_EN[r] for r in ROUTES])
    ax.set(ylabel="stopping distance (m, log scale)", title="Emergency braking (6000 N) from 100 km/h on four "
           "roads (extension: f(g) scaled by the road)")
    ax.legend(ncol=4, loc="upper left")
    _enregistrer(fig, "08_routes.png")


def tcs() -> None:
    fig, axs = plt.subplots(1, 3, figsize=(15, 3.9))
    for c in ("aucun", "pi", "tor"):
        r = simuler_tcs(c, 1.0, route="mouille", v_cible=None, t_max=6, pas_enreg=10)
        lab = {"aucun": "no TCS"}.get(c, NOM_CORR[c])
        axs[0].plot(r["t"], r["v_voiture"] * 3.6, color=COUL_CORR[c], label=f"car, {lab}")
        axs[0].plot(r["t"], r["v_roue"] * 3.6, color=COUL_CORR[c], lw=0.7, ls="--")
        n = 50                                       # 50 ms running mean (points every 1 ms)
        moy = np.convolve(r["g"], np.ones(n) / n, mode="same")
        axs[1].plot(r["t"], r["g"], color=COUL_CORR[c], lw=0.3, alpha=0.25)
        axs[1].plot(r["t"][n:-n], moy[n:-n], color=COUL_CORR[c], lw=1.6, label=lab)
    axs[0].set(title="Full throttle from standstill, wet road", xlabel="time (s)", ylabel="speed (km/h)",
               xlim=(0, 6), ylim=(0, 220))
    axs[0].annotate("no TCS: the wheel spins up\nto 560 km/h (back-EMF limit)", (0.12, 212), (2.6, 196),
                    fontsize=8, arrowprops=dict(arrowstyle="->", color="#555"))
    axs[0].legend(loc="upper left", fontsize=8)
    axs[0].text(0.98, 0.04, "dashed: driven wheel", transform=axs[0].transAxes, ha="right", fontsize=8)
    axs[1].axhline(0.2, color=CIBLE, ls="--", lw=1)
    axs[1].set(title="Wheelspin s = (V_wheel − V_car) / V_wheel (bold: 50 ms mean)", xlabel="time (s)",
               ylabel="s", ylim=(0, 1.02), xlim=(0, 6))
    axs[1].legend(loc="upper right", fontsize=8)
    largeur = 0.25
    for i, c in enumerate(("aucun", "pi", "tor")):
        t = []
        for route in ("sec", "mouille", "neige"):
            r = simuler_tcs(c, 1.0, route=route, t_max=20)
            t.append(r["t_cible"] or np.nan)
        x = np.arange(3) + (i - 1) * largeur
        axs[2].bar(x, t, largeur * 0.9, color=COUL_CORR[c], label={"aucun": "no TCS"}.get(c, NOM_CORR[c]))
        for xi, ti in zip(x, t):
            axs[2].text(xi, ti + 0.2, f"{ti:.1f}", ha="center", fontsize=7.5)
    ideal = [27.78 / (0.95 * G * ROUTES[r]) for r in ("sec", "mouille", "neige")]
    for xi, ti in enumerate(ideal):
        axs[2].plot([xi - 0.4, xi + 0.4], [ti, ti], color="k", lw=2)
    axs[2].plot([], [], color="k", lw=2, label="grip limit (s = 0.2 all the way)")
    axs[2].set_xticks(range(3), ["dry", "wet", "snow"])
    axs[2].set(title="0–100 km/h time", ylabel="s", ylim=(0, 18))
    axs[2].legend(fontsize=8, loc="upper left")
    fig.suptitle("Traction control (extension): the ABS controllers reused on the wheelspin", y=1.02)
    fig.tight_layout()
    _enregistrer(fig, "09_tcs.png")


def capture_appli() -> None:
    """Screenshot of the whole window during an ABS run (needs a display)."""
    from PIL import ImageGrab
    import app_freinage
    app = app_freinage.Appli()

    def lancer():
        app.correcteur.set("Improved bang-bang")
        app.valeur.var.set(6000)
        app.valeur.maj()
        app.lancer()

    def capturer():
        app.update()
        x, y = app.winfo_rootx(), app.winfo_rooty()
        ImageGrab.grab((x, y, x + app.winfo_width(), y + app.winfo_height())).save(SORTIE / "10_appli.png")
        print("   10_appli.png")
        app.quitter()
    app.after(800, lancer)
    app.after(3000, capturer)
    try:
        app.mainloop()
    except Exception:                       # customtkinter touches the title bar after the window is gone
        pass


TOUTES = [pneu, sans_abs, abs_correcteurs, zoom_abs, tableau, transfert, ebd, routes, tcs]

if __name__ == "__main__":
    noms = sys.argv[1:]
    a_faire = [f for f in TOUTES + [capture_appli] if not noms or f.__name__ in noms]
    if not noms:
        a_faire = TOUTES
    print(f"Figures -> {SORTIE}")
    for f in a_faire:
        f()
