"""ABS / EBD / TCS simulator — user interface.

    python app_freinage.py

Left column: system (ABS on one wheel, EBD on two axles, TCS at standstill), controller, braking demand (step or
ramp) or throttle, road. Top: warning lights and the results. Centre: the car seen from the side, animated in
real time (red wheel = locked, amber wheel = spinning), and three plots that follow the animation.
"Run" (or Enter) simulates and animates; "Keep" leaves the previous runs in grey on the speed plot.
"""
from __future__ import annotations

import math
import time
import tkinter as tk
from pathlib import Path

import customtkinter as ctk
import matplotlib
matplotlib.use("TkAgg")
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.colors as mcolors
import matplotlib.text
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.figure import Figure
from matplotlib.patches import Circle, Ellipse, PathPatch, Polygon, Rectangle, Wedge
from matplotlib.path import Path as MPath
from matplotlib.transforms import Affine2D

from freinage import MOTEUR, ROUTES, VOITURE, resume, simuler_abs, simuler_ebd, simuler_tcs

ICI = Path(__file__).parent
SORTIE = ICI / "resultats"

# ------------------------------------------------------------------ palette (same family as the cornering app)
ASPHALTE = "#1F2226"
PANNEAU = "#2A2E33"
GRAVIER = "#3A3F46"
MARQUAGE = "#ECE9E1"
POUSSIERE = "#9AA0A6"
VOIT = "#4C8DF6"        # car speed
ROUE = "#F5A524"        # wheel / front wheel
ARR = "#C792EA"         # rear wheel
CIBLE = "#2E9E5B"       # slip target
BLOQ = "#F2545B"        # locked wheel
PATINE = "#F5A524"      # spinning wheel
LANCER = "#2E9E5B"
SURVOL = "#4A5058"
F = "Bahnschrift"
F_GRAS = "Bahnschrift SemiBold"

SYSTEMES = {"ABS (one wheel)": "abs", "EBD (two axles)": "ebd", "TCS (standing start)": "tcs"}
CORRECTEURS = {"None": "aucun", "PI, continuous time": "pi", "PI, discrete time": "pi_discret",
               "Bang-bang": "tor", "Improved bang-bang": "tor_ameliore"}
ROUTES_NOMS = {"Dry": "sec", "Wet": "mouille", "Snow": "neige", "Ice": "verglas"}
CONSIGNES = {"Step": "echelon", "Ramp": "rampe"}
# ------------------------------------------------------------------ side view of the car (metres)
LONG_VOIT = 4.5                                  # drawn car length
R_DESSIN = 0.33                                  # drawn wheel radius
X_ROUES = (-1.35, 1.35)                          # rear and front wheel centres (wheelbase 2.7 m)
Y_BAS, Y_HAUT = -1.05, 3.0                        # visible height of the scene
BORD_LOIN = 0.35                                 # far edge of the road
DUREE_FUMEE = 1.2                                # s, life of a smoke puff
CIEL_HAUT, CIEL_BAS = "#131826", "#4A4656"       # dusk sky
BITUME = "#33373D"
CARROSSERIE = "#3B78E0"                          # same blue as the car-speed curve
FEU_ETEINT, FEU_ALLUME = "#5E1C1C", "#FF4A4A"

# outlines as (command, points): M move, L line, C cubic Bezier (two control points, end point)
CAISSE = [("M", (-2.2, 0.38)), ("L", (-2.27, 0.62)), ("C", (-2.31, 0.82), (-2.22, 0.94), (-2.04, 0.96)),
          ("L", (-1.6, 1.0)), ("C", (-1.15, 1.04), (-0.95, 1.41), (-0.5, 1.44)), ("L", (0.38, 1.46)),
          ("C", (0.8, 1.44), (0.95, 1.12), (1.22, 1.01)), ("C", (1.65, 0.96), (2.05, 0.93), (2.18, 0.84)),
          ("C", (2.31, 0.75), (2.31, 0.5), (2.22, 0.42)), ("L", (2.06, 0.36)), ("L", (-2.2, 0.38))]
VITRES = [("M", (-1.42, 1.02)), ("C", (-1.08, 1.06), (-0.88, 1.34), (-0.48, 1.38)), ("L", (0.36, 1.4)),
          ("C", (0.7, 1.38), (0.86, 1.13), (1.06, 1.02)), ("L", (-1.42, 1.02))]
REFLET = [("M", (-1.2, 1.06)), ("C", (-0.95, 1.12), (-0.8, 1.3), (-0.55, 1.33)), ("L", (-0.3, 1.33)),
          ("L", (-0.75, 1.06)), ("L", (-1.2, 1.06))]


def _chemin(contour) -> MPath:
    sommets, codes = [], []
    for cmd, *pts in contour:
        sommets += pts
        codes += {"M": [MPath.MOVETO], "L": [MPath.LINETO], "C": [MPath.CURVE4] * 3}[cmd]
    sommets.append(contour[0][1])
    codes.append(MPath.CLOSEPOLY)
    return MPath(sommets, codes)


class Appli(ctk.CTk):
    def __init__(self) -> None:
        super().__init__()
        ctk.set_appearance_mode("dark")
        self.title("Braking and traction: ABS, EBD, TCS")
        self.geometry("1400x820")
        self.minsize(1100, 700)
        self.after(0, self._agrandir)
        self.configure(fg_color=ASPHALTE)
        self.resultat: dict | None = None
        self.systeme_sim = "abs"
        self.anciens: list[dict] = []
        self.anim_id = None
        self.t_anim = 0.0
        self.fond = None
        self.curseurs: list = []
        self.px_par_m = 40.0

        gauche = ctk.CTkScrollableFrame(self, width=300, fg_color=PANNEAU, corner_radius=12)
        gauche.pack(side="left", fill="y", padx=(12, 6), pady=12)
        droite = ctk.CTkFrame(self, fg_color=ASPHALTE)
        droite.pack(side="left", fill="both", expand=True, padx=(6, 12), pady=12)

        self.masses = {"abs": 1000.0, "ebd": 1000.0, "tcs": 1500.0}
        self.sys_prec = "abs"
        self._commandes(gauche)
        self._barre(droite)
        self._graphiques(droite)
        self._temps(droite)
        self.bind("<Return>", lambda e: self.lancer())
        self.protocol("WM_DELETE_WINDOW", self.quitter)
        self._maj_commandes()
        self._axes_vides()

    def _agrandir(self) -> None:
        """Maximise the window: "zoomed" exists on Windows (and macOS Tk), "-zoomed" on Linux."""
        try:
            self.state("zoomed")
        except tk.TclError:
            try:
                self.attributes("-zoomed", True)
            except tk.TclError:
                pass

    # ------------------------------------------------------------------------------------------------ widgets
    def _titre(self, p, texte):
        ctk.CTkLabel(p, text=texte, font=(F_GRAS, 15), text_color=MARQUAGE, anchor="w").pack(
            fill="x", padx=10, pady=(14, 4))

    def _segments(self, p, valeurs, defaut, cmd=None):
        s = ctk.CTkSegmentedButton(p, values=valeurs, font=(F, 13), command=cmd, selected_color=GRAVIER,
                                   selected_hover_color=SURVOL, unselected_color=ASPHALTE)
        s.set(defaut)
        s.pack(fill="x", padx=10, pady=4)
        return s

    def _curseur(self, p, titre, de, a, pas, v0, unite):
        cadre = ctk.CTkFrame(p, fg_color="transparent")
        cadre.pack(fill="x", padx=10, pady=4)
        haut = ctk.CTkFrame(cadre, fg_color="transparent")
        haut.pack(fill="x")
        lab = ctk.CTkLabel(haut, text=titre, font=(F, 13), text_color=POUSSIERE)
        lab.pack(side="left")
        val = ctk.CTkLabel(haut, text="", font=(F_GRAS, 13), text_color=MARQUAGE)
        val.pack(side="right")
        var = tk.DoubleVar(value=v0)

        def maj(_=None):
            val.configure(text=f"{var.get():g} {cadre.unite}")
        cadre.unite = unite
        s = ctk.CTkSlider(cadre, from_=de, to=a, number_of_steps=int(round((a - de) / pas)), variable=var,
                          command=maj, button_color=MARQUAGE, progress_color=GRAVIER)
        s.pack(fill="x", pady=(2, 0))
        cadre.maj, cadre.var, cadre.titre_lab, cadre.curseur = maj, var, lab, s
        maj()
        return cadre

    def _commandes(self, p) -> None:
        self._titre(p, "System")
        self.systeme = ctk.CTkOptionMenu(p, values=list(SYSTEMES), font=(F, 13), command=lambda _: self._maj_commandes(),
                                         fg_color=GRAVIER, button_color=GRAVIER, button_hover_color=SURVOL)
        self.systeme.pack(fill="x", padx=10, pady=4)
        self.aide = ctk.CTkLabel(p, text="", font=(F, 12), text_color=POUSSIERE, justify="left", wraplength=270,
                                 anchor="w")
        self.aide.pack(fill="x", padx=10, pady=(0, 4))

        self._titre(p, "Controller")
        self.correcteur = ctk.CTkOptionMenu(p, values=list(CORRECTEURS), font=(F, 13), fg_color=GRAVIER,
                                            button_color=GRAVIER, button_hover_color=SURVOL)
        self.correcteur.set("Bang-bang")
        self.correcteur.pack(fill="x", padx=10, pady=4)
        self.ebd = ctk.CTkSwitch(p, text="EBD (share the demand by axle load)", font=(F, 13), progress_color=LANCER,
                                 command=self._maj_commandes)
        self.ebd.select()

        self.titre_dem = ctk.CTkLabel(p, text="Driver", font=(F_GRAS, 15), text_color=MARQUAGE, anchor="w")
        self.titre_dem.pack(fill="x", padx=10, pady=(14, 4))
        self.type_dem = self._segments(p, list(CONSIGNES), "Step", lambda _: self._maj_commandes())
        self.valeur = self._curseur(p, "Brake force", 500, 10000, 100, 4000, "N")
        self.hydro = ctk.CTkSwitch(p, text="Hydraulic lag 1/(0.01 s + 1)", font=(F, 13), progress_color=LANCER)
        self.hydro.select()

        self._titre(p, "Road")
        self.route = self._segments(p, list(ROUTES_NOMS), "Dry")
        ctk.CTkLabel(p, text="The lab used the dry road. The others scale the\nwhole grip curve (×0.7, ×0.3, ×0.1).",
                     font=(F, 11), text_color=POUSSIERE, justify="left", anchor="w").pack(fill="x", padx=10)

        self._titre(p, "Car")
        self.vitesse = self._curseur(p, "Initial speed", 30, 160, 5, 100, "km/h")
        self.masse = self._curseur(p, "Mass", 600, 2500, 50, 1000, "kg")

        boutons = ctk.CTkFrame(p, fg_color="transparent")
        boutons.pack(fill="x", padx=10, pady=(18, 6))
        ctk.CTkButton(boutons, text="Run", font=(F_GRAS, 15), fg_color=LANCER, hover_color="#3DB26C", height=38,
                      command=self.lancer).pack(side="left", fill="x", expand=True, padx=(0, 4))
        ctk.CTkButton(boutons, text="Clear", font=(F, 14), fg_color=GRAVIER, hover_color=SURVOL, height=38,
                      width=80, command=self.effacer).pack(side="left", padx=(4, 0))
        self.garder = ctk.CTkSwitch(p, text="Keep previous runs (grey)", font=(F, 13), progress_color=LANCER)
        self.garder.pack(fill="x", padx=10, pady=4)
        ctk.CTkButton(p, text="Save figure", font=(F, 13), fg_color=GRAVIER, hover_color=SURVOL,
                      command=self.enregistrer).pack(fill="x", padx=10, pady=(4, 12))

    def _maj_commandes(self) -> None:
        s = SYSTEMES[self.systeme.get()]
        # one mass per system: the TCS motor of Cte_Traction.m drives 1500 kg, the braking models use 1000 kg
        self.masses[self.sys_prec] = self.masse.var.get()
        self.masse.var.set(self.masses[s])
        self.sys_prec = s
        self.vitesse.titre_lab.configure(text="Target speed" if s == "tcs" else "Initial speed")
        self.ebd.pack_forget()
        self.hydro.pack_forget()
        self.type_dem.pack_forget()
        if s == "tcs":
            self.titre_dem.configure(text="Driver: throttle")
            self.valeur.titre_lab.configure(text="Throttle")
            self.valeur.curseur.configure(from_=10, to=100, number_of_steps=18)
            self.valeur.unite = "%"
            if self.valeur.var.get() > 100:
                self.valeur.var.set(100)
            self.aide.configure(text="Full throttle from standstill to the target speed. The controller cuts the motor "
                                     "torque to keep the wheelspin near 0.2 (extension, not in the report).")
        else:
            self.titre_dem.configure(text="Driver: braking demand")
            ramp = CONSIGNES[self.type_dem.get()] == "rampe"
            # what the force means: per wheel (ABS), per axle without EBD, total shared by the EBD
            pour = "per wheel" if s == "abs" else ("total" if self.ebd.get() else "per axle")
            self.valeur.titre_lab.configure(text=f"{'Slope' if ramp else 'Brake force'}, {pour}")
            self.valeur.curseur.configure(from_=100 if ramp else 500, to=2000 if ramp else 10000,
                                          number_of_steps=19 if ramp else 95)
            self.valeur.unite = "N/s" if ramp else "N"
            v = self.valeur.var.get()
            if ramp and v > 2000:
                self.valeur.var.set(600)
            elif not ramp and v <= 100:
                self.valeur.var.set(4000)
            self.type_dem.pack(fill="x", padx=10, pady=4, after=self.titre_dem)
            if s == "abs":
                self.hydro.pack(fill="x", padx=10, pady=4, after=self.valeur)
                self.aide.configure(text="Model of TP_ABS_CHERIF.slx: one wheel carrying a quarter of the car. "
                                         "The force is per wheel; f·N = 1962 N on a dry road.")
            else:
                self.ebd.pack(fill="x", padx=10, pady=4, after=self.correcteur)
                self.aide.configure(text="Model of TP_EBS_CHERIF.slx: front and rear axles with load transfer "
                                         "(h = 0.7 m). Without EBD each axle receives the full demand.")
        self.valeur.maj()
        self.masse.maj()

    def _barre(self, p) -> None:
        barre = ctk.CTkFrame(p, fg_color=PANNEAU, corner_radius=12, height=86)
        barre.pack(fill="x", pady=(0, 8))
        self.voyants_c = tk.Canvas(barre, width=470, height=50, bg=PANNEAU, highlightthickness=0)
        self.voyants_c.pack(side="left", padx=12, pady=8)
        self.chiffres = ctk.CTkLabel(barre, text="", font=(F_GRAS, 16), text_color=MARQUAGE, justify="left",
                                     anchor="w")
        self.chiffres.pack(side="left", padx=12, fill="x", expand=True)
        self.message = ctk.CTkLabel(barre, text="Choose a case and press Run (or Enter).", font=(F, 13),
                                    text_color=POUSSIERE, justify="left", anchor="w", wraplength=340)
        self.message.pack(side="left", padx=12)
        self._dessiner_voyants({})

    def _dessiner_voyants(self, etat: dict) -> None:
        c = self.voyants_c
        c.delete("all")
        for i, (cle, nom, coul) in enumerate((("abs", "Controller acting", CIBLE), ("bloq", "Wheel locked", BLOQ),
                                              ("pat", "Wheelspin", PATINE))):
            x = 10 + i * 160
            on = etat.get(cle, False)
            c.create_oval(x, 14, x + 22, 36, fill=coul if on else GRAVIER, outline="")
            c.create_text(x + 30, 25, text=nom, anchor="w", fill=MARQUAGE if on else POUSSIERE, font=(F, 11))

    def _graphiques(self, p) -> None:
        cadre = ctk.CTkFrame(p, fg_color=PANNEAU, corner_radius=12)
        cadre.pack(fill="both", expand=True)
        self.fig = Figure(facecolor=PANNEAU)
        gs = self.fig.add_gridspec(3, 2, height_ratios=[1.25, 1, 1], hspace=0.38, wspace=0.18, left=0.06,
                                   right=0.98, top=0.99, bottom=0.07)
        self.ax_route = self.fig.add_subplot(gs[0, :])
        self.ax_v = self.fig.add_subplot(gs[1, 0])
        self.ax_g = self.fig.add_subplot(gs[1, 1])
        self.ax_f = self.fig.add_subplot(gs[2, 0])
        self.ax_x = self.fig.add_subplot(gs[2, 1])
        self.canvas = FigureCanvasTkAgg(self.fig, master=cadre)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=6, pady=6)
        self.canvas.mpl_connect("draw_event", self._apres_dessin)

    def _temps(self, p) -> None:
        bas = ctk.CTkFrame(p, fg_color="transparent")
        bas.pack(fill="x", pady=(8, 0))
        self.b_pause = ctk.CTkButton(bas, text="Pause", width=90, font=(F, 13), fg_color=GRAVIER,
                                     hover_color=SURVOL, command=self.basculer_animation)
        self.b_pause.pack(side="left")
        self.curseur_t = ctk.CTkSlider(bas, from_=0, to=1, command=self._glisser_temps, button_color=MARQUAGE,
                                       progress_color=GRAVIER)
        self.curseur_t.set(0)
        self.curseur_t.pack(side="left", fill="x", expand=True, padx=10)
        self.lab_t = ctk.CTkLabel(bas, text="t = 0.00 s", font=(F_GRAS, 13), text_color=MARQUAGE, width=90)
        self.lab_t.pack(side="left")
        self.lecture = ctk.CTkSegmentedButton(bas, values=["×1", "×2", "×4", "×8"], font=(F, 13), width=170,
                                              command=self._changer_lecture, selected_color=GRAVIER,
                                              selected_hover_color=SURVOL, unselected_color=PANNEAU)
        self.lecture.set("×1")
        self.lecture.pack(side="left", padx=(10, 0))

    # ------------------------------------------------------------------------------------------------ plots
    def _style(self, ax, titre, xl="", yl=""):
        ax.set_facecolor(ASPHALTE)
        ax.set_title(titre, color=MARQUAGE, fontsize=10, fontfamily=F, loc="left")
        ax.set_xlabel(xl, color=POUSSIERE, fontsize=9)
        ax.set_ylabel(yl, color=POUSSIERE, fontsize=9)
        ax.tick_params(colors=POUSSIERE, labelsize=8)
        for s in ax.spines.values():
            s.set_color(GRAVIER)
        ax.grid(color=GRAVIER, lw=0.5, alpha=0.6)

    def _axes_vides(self) -> None:
        for ax in (self.ax_route, self.ax_v, self.ax_g, self.ax_f, self.ax_x):
            ax.clear()
        self._style(self.ax_v, "Speeds", "time (s)", "km/h")
        self._style(self.ax_g, "Slip (target 0.2)", "time (s)", "")
        self._style(self.ax_f, "Forces", "time (s)", "")
        self._style(self.ax_x, "Distance", "time (s)", "m")
        self.curseurs = []
        self._route_fixe()
        self._scene()
        self.canvas.draw_idle()

    def _route_fixe(self) -> None:
        """Static part of the side view: sky, stars, road surface and verge (drawn once, kept in the background)."""
        ax = self.ax_route
        ax.clear()
        ax.set_facecolor(CIEL_BAS)
        ax.set_ylim(Y_BAS, Y_HAUT)
        ax.set_xlim(-12, 12)
        ax.axis("off")
        degrade = np.linspace(0, 1, 256)[:, None]
        ciel = mcolors.LinearSegmentedColormap.from_list("ciel", [CIEL_BAS, "#2E3445", CIEL_HAUT])
        ax.imshow(degrade, cmap=ciel, aspect="auto", extent=(-60, 60, BORD_LOIN, Y_HAUT), origin="lower", zorder=0,
                  interpolation="bicubic")
        rng = np.random.default_rng(7)
        ax.scatter(rng.uniform(-60, 60, 160), rng.uniform(1.9, Y_HAUT, 160), s=rng.uniform(0.3, 2.2, 160),
                   color="#DDE3F0", alpha=0.55, lw=0, zorder=0.5)
        ax.add_patch(Rectangle((-60, -0.8), 120, BORD_LOIN + 0.8, fc=BITUME, ec="none", zorder=1))
        ax.add_patch(Rectangle((-60, Y_BAS), 120, -0.8 - Y_BAS, fc="#1D2320", ec="none", zorder=1))
        ax.plot([-60, 60], [BORD_LOIN - 0.02] * 2, color="#7E858E", lw=1, zorder=1.5)

    def _scene(self) -> None:
        """Animated artists of the side view. The car stays in the middle; the world scrolls past it, each layer at
        its own speed (parallax). They are drawn in the order of self.animes."""
        ax = self.ax_route
        self.animes, self.couches = [], []          # couches: (artist, period, parallax factor)

        def ajout(art, periode=None, facteur=1.0):
            art.set_animated(True)
            if isinstance(art, (Circle, Ellipse, Polygon, PathPatch, Rectangle, Wedge)):
                ax.add_patch(art)
            elif not isinstance(art, matplotlib.text.Text) and art.axes is None:
                ax.add_collection(art)
            self.animes.append(art)
            if periode:
                self.couches.append((art, periode, facteur))
            return art

        W = 50.0
        # far and near hills (periodic profiles)
        for P, f, base, amp, coul in ((80.0, 0.06, 0.95, 0.38, "#2A303C"), (46.0, 0.16, 0.62, 0.3, "#222730")):
            xs = np.linspace(-W - P, W + P, 700)
            k = 2 * np.pi / P
            ys = BORD_LOIN + base + amp * (np.sin(k * xs) + 0.5 * np.sin(3 * k * xs + 1.3) + 0.25 * np.sin(5 * k * xs + 2))
            ajout(Polygon(np.r_[[[xs[0], BORD_LOIN]], np.c_[xs, ys], [[xs[-1], BORD_LOIN]]], closed=True, fc=coul,
                          ec="none"), P, f)
        # conifers
        P = 34.0
        rng = np.random.default_rng(3)
        pos = np.sort(rng.uniform(0, P, 9))
        sapins = []
        for n in range(-int((W + P) // P) - 1, int((W + P) // P) + 2):
            for x0 in pos:
                xc, h, l = x0 + n * P, rng.uniform(0.9, 1.9), rng.uniform(0.32, 0.55)
                sapins.append([(xc - l, BORD_LOIN + 0.2), (xc, BORD_LOIN + 0.2 + h), (xc + l, BORD_LOIN + 0.2)])
        ajout(PolyCollection(sapins, facecolors="#1A1E24", edgecolors="none"), P, 0.42)
        # street lamps: pole, arm, light cone and glow
        P = 30.0
        xs = np.arange(-W - P, W + P, P)
        ajout(PolyCollection([[(x + 0.75, 2.5), (x - 0.6, BORD_LOIN), (x + 2.2, BORD_LOIN)] for x in xs],
                             facecolors="#FFD98A", edgecolors="none", alpha=0.07), P)
        ajout(LineCollection([[(x, BORD_LOIN + 0.25), (x, 2.62), (x + 0.8, 2.56)] for x in xs], colors="#4B525B",
                             lw=2.2), P)
        cercle = np.c_[np.cos(np.linspace(0, 2 * np.pi, 24)), np.sin(np.linspace(0, 2 * np.pi, 24))]
        ajout(PolyCollection([cercle * rr + (x + 0.75, 2.52) for x in xs for rr in (0.42, 0.2)],
                             facecolors="#FFD98A", edgecolors="none", alpha=0.16), P)
        ajout(PolyCollection([cercle * 0.07 + (x + 0.75, 2.52) for x in xs], facecolors="#FFF3D1",
                             edgecolors="none"), P)
        # guard rail: posts every 2 m, then the rail itself
        P = 2.0
        ajout(LineCollection([[(x, BORD_LOIN + 0.02), (x, BORD_LOIN + 0.3)] for x in np.arange(-W - P, W + P, P)],
                             colors="#59606A", lw=1.6), P)
        ajout(LineCollection([[(-W, BORD_LOIN + 0.26), (W, BORD_LOIN + 0.26)]], colors="#8A929C", lw=2.4))
        # lane dashes and kerb
        P = 6.0
        ajout(LineCollection([[(x, -0.32), (x + 3, -0.32)] for x in np.arange(-W - P, W + P, P)], colors=MARQUAGE,
                             lw=2.6), P)
        P = 2.0
        xs = np.arange(-W - P, W + P, 1.0)
        ajout(LineCollection([[(x, -0.84), (x + 1, -0.84)] for x in xs], lw=4,
                             colors=["#8E3A3A" if int(round(x)) % 2 else "#A9ADB2" for x in xs]), P)
        # skid marks, shadow, headlight beam
        self.traces = ajout(LineCollection([], colors="#121417", lw=4.5, alpha=0.9))
        ajout(Ellipse((0, 0.01), LONG_VOIT + 0.5, 0.24, fc="black", alpha=0.45, ec="none"))
        # car body: everything here tilts together (pitch)
        self.caisse_arts = []

        def caisse(art):
            self.caisse_arts.append(ajout(art))
            return art
        caisse(Polygon([(2.2, 0.72), (9.5, -0.1), (9.5, 1.5)], closed=True, fc="#FFF1C4", alpha=0.07, ec="none"))
        caisse(PathPatch(_chemin(CAISSE), fc=CARROSSERIE, ec="#1B3E7A", lw=1.2))
        caisse(PathPatch(_chemin(VITRES), fc="#1E2A3A", ec="#0E1520", lw=0.8))
        caisse(PathPatch(_chemin(REFLET), fc="white", alpha=0.10, ec="none"))
        caisse(LineCollection([[(0.02, 1.0), (0.04, 1.42)]], colors=CARROSSERIE, lw=3.5))
        caisse(LineCollection([[(-2.12, 0.78), (2.16, 0.74)]], colors="white", lw=1, alpha=0.28))
        caisse(LineCollection([[(-0.02, 0.44), (0.0, 1.0)], [(1.12, 0.46), (1.16, 0.98)], [(-2.18, 0.44), (2.15, 0.44)]],
                              colors="#22508F", lw=0.9))
        caisse(LineCollection([[(-0.42, 0.86), (-0.2, 0.86)], [(0.72, 0.86), (0.92, 0.86)]], colors="#C9D6EA", lw=1.6))
        for xr in X_ROUES:
            caisse(Wedge((xr, R_DESSIN), 0.43, 0, 180, fc="#121418", ec="none"))
        caisse(Polygon([(2.02, 0.7), (2.25, 0.66), (2.23, 0.79), (2.06, 0.81)], closed=True, fc="#FFF4C8", ec="none"))
        self.halo_stop = caisse(Ellipse((-2.24, 0.8), 0.9, 0.6, fc="#FF3030", alpha=0.0, ec="none"))
        self.feu_stop = caisse(Polygon([(-2.27, 0.73), (-2.1, 0.75), (-2.1, 0.87), (-2.25, 0.87)], closed=True,
                                       fc=FEU_ETEINT, ec="none"))
        # wheels: tyre, sidewall, rim, motion-blur disc, spokes, hub, brake caliper, warning ring
        self.roues = []
        for xr in X_ROUES:
            c = (xr, R_DESSIN)
            ajout(Circle(c, R_DESSIN, fc="#111214", ec="none"))
            ajout(Circle(c, 0.265, fc="#24272B", ec="none"))
            ajout(Circle(c, 0.215, fc="#6F7780", ec="#9AA2AB", lw=0.8))
            flou = ajout(Circle(c, 0.215, fc="#B6BCC3", alpha=0.0, ec="none"))
            rayons = ajout(LineCollection([], colors="#DDE1E6", lw=2.2, capstyle="round"))
            ajout(Wedge(c, 0.2, 25, 75, width=0.075, fc="#D23B3B", ec="none"))
            ajout(Circle(c, 0.045, fc="#30353B", ec="#9AA2AB", lw=0.6))
            anneau = ajout(Circle(c, 0.36, fill=False, lw=3, ec=BLOQ, alpha=0.0))
            self.roues.append(dict(c=c, flou=flou, rayons=rayons, anneau=anneau))
        self.fumee_art = ajout(ax.scatter([], [], s=[], lw=0, color="#CDD1D6"))
        self.fleche = ajout(ax.text(0.012, 0.9, "", color=MARQUAGE, ha="left", va="top", fontsize=19, fontfamily=F, fontweight="bold",
                                    transform=ax.transAxes))
        self.dist_txt = ajout(ax.text(0.012, 0.6, "", color=POUSSIERE, ha="left", va="top", fontsize=11,
                                      fontfamily=F, transform=ax.transAxes))
        self.arret_txt = ajout(ax.text(0.988, 0.9, "", color=MARQUAGE, ha="right", va="top", fontsize=14,
                                       fontfamily=F, fontweight="bold", transform=ax.transAxes))

    # ------------------------------------------------------------------------------------------------ run
    def lancer(self) -> None:
        self.arreter_animation()
        s = SYSTEMES[self.systeme.get()]
        corr = CORRECTEURS[self.correcteur.get()]
        route = ROUTES_NOMS[self.route.get()]
        val = self.valeur.var.get()
        v = VOITURE.modifier(v0=self.vitesse.var.get() / 3.6, m=self.masse.var.get())
        tmax = 60.0 if route in ("neige", "verglas") else 25.0
        self.message.configure(text="Simulating…")
        self.update_idletasks()
        if self.resultat is not None and self.garder.get():
            self.anciens = (self.anciens + [dict(r=self.resultat, s=self.systeme_sim, nom=self.nom_cas)])[-4:]
        elif not self.garder.get():
            self.anciens = []
        if s == "abs":
            r = simuler_abs(corr, CONSIGNES[self.type_dem.get()], val, v, route, t_max=tmax,
                            hydraulique=bool(self.hydro.get()), pas_enreg=20)
            r["v_av"] = r["v_ar"] = r["v_roue"]
            r["g_av"] = r["g_ar"] = r["g"]
        elif s == "ebd":
            r = simuler_ebd(bool(self.ebd.get()), CONSIGNES[self.type_dem.get()], val, corr, v, route, t_max=tmax,
                            pas_enreg=20)
        else:
            mot = MOTEUR.modifier(m=self.masse.var.get())
            r = simuler_tcs(corr, val / 100, mot, route, t_max=40.0, v_cible=self.vitesse.var.get() / 3.6,
                            pas_enreg=20)
            r["v_ar"], r["v_av"] = r["v_roue"], r["v_voiture"]     # rear-wheel drive in the drawing
            r["g_ar"], r["g_av"] = r["g"], np.zeros_like(r["g"])
        self.resultat, self.systeme_sim = r, s
        self.nom_cas = f"{self.correcteur.get()}, {val:g} {self.valeur.unite}"
        self._tracer()
        self.animer()

    def _tracer(self) -> None:
        r, s = self.resultat, self.systeme_sim
        t = r["t"]
        self._axes_vides()
        for anc in self.anciens:
            if anc["s"] != s:                       # only runs of the same system are comparable
                continue
            ra = anc["r"]
            self.ax_v.plot(ra["t"], ra["v_voiture"] * 3.6, color=POUSSIERE, lw=1, alpha=0.5)
            self.ax_x.plot(ra["t"], ra["x"], color=POUSSIERE, lw=1, alpha=0.5)
            self.ax_x.text(ra["t"][-1], ra["x"][-1], " " + anc["nom"], color=POUSSIERE, fontsize=7, va="center")
        self.ax_v.plot(t, r["v_voiture"] * 3.6, color=VOIT, lw=1.6, label="car")
        if s == "ebd":
            self.ax_v.plot(t, r["v_av"] * 3.6, color=ROUE, lw=1, label="front wheel")
            self.ax_v.plot(t, r["v_ar"] * 3.6, color=ARR, lw=1, label="rear wheel")
            self.ax_g.plot(t, r["g_av"], color=ROUE, lw=0.8)
            self.ax_g.plot(t, r["g_ar"], color=ARR, lw=0.8)
            self.ax_f.plot(t, r["dem_av"], color=ROUE, lw=1, label="demand, front")
            self.ax_f.plot(t, r["dem_ar"], color=ARR, lw=1, label="demand, rear")
            self.ax_f.plot(t, r["N_ar"], color=ARR, lw=1, ls=":", label="rear axle load")
            self.ax_f.set_title("Axle demand and rear load", color=MARQUAGE, fontsize=10, fontfamily=F, loc="left")
            self.ax_f.set_ylabel("N", color=POUSSIERE, fontsize=9)
        else:
            nom_roue = "driven wheel" if s == "tcs" else "wheel"
            self.ax_v.plot(t, r["v_roue"] * 3.6, color=ROUE, lw=1, label=nom_roue)
            self.ax_g.plot(t, r["g"], color=ROUE, lw=0.8)
            if s == "abs":
                self.ax_f.plot(t, r["f_dem"] * VOITURE.r, color=POUSSIERE, lw=1, ls="--", label="driver: r·F_dem")
                self.ax_f.plot(t, r["c_frein"], color=ROUE, lw=0.8, label="applied to the wheel")
                self.ax_f.set_title("Brake torque on one wheel", color=MARQUAGE, fontsize=10, fontfamily=F,
                                    loc="left")
                self.ax_f.set_ylabel("N·m", color=POUSSIERE, fontsize=9)
            else:
                self.ax_f.plot(t, r["couple"], color=ROUE, lw=0.8, label="motor torque")
                self.ax_f.plot(t, r["F"] * MOTEUR.r, color=VOIT, lw=1, label="tyre: r·F")
                self.ax_f.set_title("Torques at the driven wheel", color=MARQUAGE, fontsize=10, fontfamily=F,
                                    loc="left")
                self.ax_f.set_ylabel("N·m", color=POUSSIERE, fontsize=9)
        if s == "tcs":                              # without TCS the wheel reaches 560 km/h: keep the car readable
            self.ax_v.set_ylim(0, max(r["v_voiture"].max() * 3.6 * 1.6, 20))
        self.ax_g.axhline(0.2, color=CIBLE, ls="--", lw=1)
        self.ax_g.set_ylim(-0.05, 1.05)
        self.ax_x.plot(t, r["x"], color=VOIT, lw=1.6)
        for ax in (self.ax_v, self.ax_f):
            ax.legend(fontsize=8, loc="upper right", frameon=True, facecolor=ASPHALTE, edgecolor=GRAVIER,
                      framealpha=0.85, labelcolor=MARQUAGE)
        for ax in (self.ax_v, self.ax_g, self.ax_f, self.ax_x):
            ax.set_xlim(0, t[-1] * 1.02)
        self.curseurs = [ax.axvline(0, color=MARQUAGE, lw=0.8, alpha=0.7, animated=True)
                         for ax in (self.ax_v, self.ax_g, self.ax_f, self.ax_x)]
        # skid marks: stretches where a wheel is locked or spinning, in road coordinates
        self.traces_monde = []
        for cle, dx in (("g_ar", X_ROUES[0]), ("g_av", X_ROUES[1])):
            mauvais = (np.abs(r[cle]) > 0.6) & (r["v_voiture"] > 0.3)
            bords = np.flatnonzero(np.diff(np.r_[0, mauvais.astype(int), 0]))
            for d, f in zip(bords[::2], bords[1::2] - 1):
                if r["x"][f] - r["x"][d] > 0.05:
                    self.traces_monde.append((r["x"][d] + dx, r["x"][f] + dx))
        # smoke puffs: one every 12 ms while a wheel is locked (braking) or spinning (TCS), left where emitted
        ft, fx = [np.empty(0)], [np.empty(0)]
        for cle, dx in (("g_ar", X_ROUES[0]), ("g_av", X_ROUES[1])):
            mauvais = r[cle] > 0.35 if s == "tcs" else (r[cle] > 0.9) & (r["v_voiture"] > 0.5)
            idx = np.flatnonzero(mauvais)
            if len(idx):
                idx = idx[np.r_[True, np.diff(np.floor(t[idx] / 0.012)) > 0]]
                ft.append(t[idx])
                fx.append(r["x"][idx] + dx)
        self.fumee_t, self.fumee_x = np.concatenate(ft), np.concatenate(fx)
        self.fumee_n = np.arange(len(self.fumee_t))
        # wheel angles (integral of each wheel's speed) and smoothed acceleration for the pitch
        dt = np.diff(t, prepend=t[0])
        self.angles = (np.cumsum(r["v_ar"] * dt) / R_DESSIN, np.cumsum(r["v_av"] * dt) / R_DESSIN)
        n = max(1, int(0.15 / max(t[1] - t[0], 1e-6)))
        self.acc = np.convolve(np.gradient(r["v_voiture"], t), np.ones(n) / n, mode="same")
        self._chiffres()
        self.fond = None
        self.canvas.draw()

    def _chiffres(self) -> None:
        r, s = self.resultat, self.systeme_sim
        if s == "tcs":
            t = r["t_cible"]
            texte = (f"0–{self.vitesse.var.get():.0f} km/h: {t:.2f} s" if t else
                     f"{r['v_voiture'][-1] * 3.6:.0f} km/h after {r['t'][-1]:.0f} s") + \
                    f"\nmean wheelspin {np.mean(r['g'][r['t'] > 0.3]):.2f}"
            g_moy = np.mean(r["g"][r["t"] > 0.3])
            self.message.configure(text="The driven wheel spins: the controller cuts the torque." if g_moy < 0.5
                                   else "Without traction control the wheel spins freely and the car barely "
                                        "accelerates.")
        else:
            res = resume(r) if s == "abs" else {"distance": r["distance"], "t_arret": r["t_arret"]}
            ta = res["t_arret"]
            texte = f"Stopped in {res['distance']:.1f} m" + (f", {ta:.2f} s" if ta else " (not stopped)")
            if s == "abs":
                texte += f"\nmean slip {res['g_moyen']:.2f}"
                bloque = np.mean(r["g"][r["v_voiture"] > 1] > 0.9) if (r["v_voiture"] > 1).any() else 0
                self.message.configure(text="The wheel locks: the car slides on f = 0.62 and cannot steer."
                                       if bloque > 0.5 else "The wheel keeps turning: the car can still steer.")
            else:
                def t_bloc(cle):
                    """First instant where the axle's slip passes 0.9 while the car still runs above 2 m/s."""
                    bloque = (r[cle] > 0.9) & (r["v_voiture"] > 2)
                    return r["t"][np.argmax(bloque)] if bloque.any() else None
                ta_, tb_ = t_bloc("g_av"), t_bloc("g_ar")
                texte += "\nlocks: front " + (f"{ta_:.2f} s" if ta_ is not None else "never") + \
                         ", rear " + (f"{tb_:.2f} s" if tb_ is not None else "never")
                if tb_ is not None and (ta_ is None or tb_ < ta_ - 0.02):
                    msg = "The rear locks first: the car would spin (oversteer)."
                elif ta_ is not None and tb_ is None:
                    msg = "Only the front locks: the car goes straight on (understeer)."
                elif ta_ is None and tb_ is None:
                    msg = "No wheel locks."
                else:
                    msg = "Both axles lock almost together."
                self.message.configure(text=msg)
        self.chiffres.configure(text=texte)

    # ------------------------------------------------------------------------------------------------ animation
    def _apres_dessin(self, _evt=None) -> None:
        ax = self.ax_route
        bb = ax.get_window_extent()
        if bb.height < 2:
            return
        # same scale on x and y: the visible length of road follows the width of the window
        demi = min((Y_HAUT - Y_BAS) * bb.width / bb.height / 2, 45)
        if abs(ax.get_xlim()[1] - demi) > 0.05:
            ax.set_xlim(-demi, demi)
            self.after(10, self.canvas.draw)         # draw_idle is ignored while a draw is running
            return
        self.px_par_m = bb.height / (Y_HAUT - Y_BAS)
        self.fond = self.canvas.copy_from_bbox(self.fig.bbox)
        self._placer(self.t_anim, blit=False)
        self._dessiner_animes()

    def _dessiner_animes(self) -> None:
        if self.fond is None:
            return
        self.canvas.restore_region(self.fond)
        for art in self.animes:
            self.ax_route.draw_artist(art)
        for c in self.curseurs:
            c.axes.draw_artist(c)
        self.canvas.blit(self.fig.bbox)

    def _placer(self, t_sim: float, blit: bool = True) -> None:
        r, s = self.resultat, self.systeme_sim
        ax = self.ax_route
        if r is None:                                   # parked car before the first run
            i, x, t_now, v = 0, 0.0, 0.0, 0.0
        else:
            i = int(np.clip(np.searchsorted(r["t"], t_sim), 0, len(r["t"]) - 1))
            x, t_now, v = r["x"][i], r["t"][i], r["v_voiture"][i]
        # scrolling layers
        for art, P, f in self.couches:
            art.set_transform(Affine2D().translate(-((x * f) % P), 0) + ax.transData)
        # pitch: nose down when braking, squat when accelerating (smoothed deceleration, purely visual)
        tangage = float(np.clip(self.acc[i] * 0.0045, -0.05, 0.05)) if r is not None else 0.0
        T = Affine2D().rotate_around(0.0, R_DESSIN, tangage) + ax.transData
        for art in self.caisse_arts:
            art.set_transform(T)
        # brake light
        if r is None or s == "tcs":
            frein = False
        elif s == "abs":
            frein = r["f_dem"][i] > 1
        else:
            frein = r["dem_av"][i] + r["dem_ar"][i] > 1
        self.feu_stop.set_facecolor(FEU_ALLUME if frein else FEU_ETEINT)
        self.halo_stop.set_alpha(0.28 if frein else 0.0)
        # wheels
        for k, (roue, cle) in enumerate(zip(self.roues, ("ar", "av"))):
            if r is None:
                ang, om, g = 0.0, 0.0, 0.0
            else:
                ang, om, g = self.angles[k][i], r["v_" + cle][i] / R_DESSIN, r["g_" + cle][i]
            net = float(np.clip(1.15 - abs(om) / 45, 0.12, 1.0))       # spokes fade out with speed
            cx, cy = roue["c"]
            a0 = -ang
            roue["rayons"].set_segments([[(cx + 0.05 * math.cos(a0 + j * 2 * math.pi / 5),
                                           cy + 0.05 * math.sin(a0 + j * 2 * math.pi / 5)),
                                          (cx + 0.2 * math.cos(a0 + j * 2 * math.pi / 5),
                                           cy + 0.2 * math.sin(a0 + j * 2 * math.pi / 5))] for j in range(5)])
            roue["rayons"].set_alpha(net)
            roue["flou"].set_alpha(0.6 * (1 - net))
            if r is not None and s != "tcs" and g > 0.9 and v > 0.3:
                roue["anneau"].set_edgecolor(BLOQ)
                roue["anneau"].set_alpha(0.95)
            elif r is not None and s == "tcs" and g > 0.4:
                roue["anneau"].set_edgecolor(PATINE)
                roue["anneau"].set_alpha(0.95)
            else:
                roue["anneau"].set_alpha(0.0)
        # skid marks (road coordinates) and smoke
        if r is None:
            self.traces.set_segments([])
            self.fumee_art.set_offsets(np.empty((0, 2)))
        else:
            demi = ax.get_xlim()[1]
            self.traces.set_segments([[(max(a, x - demi) - x, 0.0), (min(b, x + X_ROUES[1]) - x, 0.0)]
                                      for a, b in self.traces_monde if a < x + X_ROUES[1] and b > x - demi])
            age = t_now - self.fumee_t
            m = (age >= 0) & (age < DUREE_FUMEE)
            a, n = age[m], self.fumee_n[m]
            px = self.fumee_x[m] - x - 0.35 * a
            py = 0.12 + 0.6 * a + (0.08 + 0.25 * a) * np.sin(n * 12.9898)
            diam = (0.3 + 1.7 * a) * (0.8 + 0.4 * np.abs(np.sin(n * 78.233))) * self.px_par_m * 72 / self.fig.dpi
            self.fumee_art.set_offsets(np.c_[px, py] if len(a) else np.empty((0, 2)))
            self.fumee_art.set_sizes(diam ** 2)
            couleurs = np.tile([0.8, 0.82, 0.85, 0.0], (len(a), 1))
            couleurs[:, 3] = 0.2 * (1 - a / DUREE_FUMEE) ** 1.5
            self.fumee_art.set_facecolors(couleurs)
        # texts
        self.fleche.set_text(f"{v * 3.6:.0f} km/h")
        self.dist_txt.set_text(f"{x:.1f} m    t = {t_now:.2f} s" if r is not None else "Press Run")
        fini = r is not None and i == len(r["t"]) - 1
        if fini and s != "tcs" and r["t_arret"]:
            self.arret_txt.set_text(f"Stopped after {r['distance']:.1f} m")
        elif fini and s == "tcs" and r["t_cible"]:
            self.arret_txt.set_text(f"{self.vitesse.var.get():.0f} km/h in {r['t_cible']:.2f} s")
        else:
            self.arret_txt.set_text("")
        if r is None:
            if blit:
                self._dessiner_animes()
            return
        for cur in self.curseurs:
            cur.set_xdata([t_now, t_now])
        # warning lights
        g_max = max(r["g_av"][i], r["g_ar"][i])
        if s == "abs":
            agit = CORRECTEURS[self.correcteur.get()] != "aucun" and r["c_frein"][i] < 0.98 * VOITURE.r * r["f_dem"][i]
        elif s == "tcs":
            agit = r["k"][i] < 0.98 and CORRECTEURS[self.correcteur.get()] != "aucun"
        else:
            agit = False
        self._dessiner_voyants({"abs": bool(agit and v > 0.3),
                                "bloq": s != "tcs" and g_max > 0.9 and v > 0.3,
                                "pat": s == "tcs" and r["g"][i] > 0.4})
        self.lab_t.configure(text=f"t = {t_now:.2f} s")
        if blit:
            self._dessiner_animes()

    def _facteur(self) -> float:
        return float(self.lecture.get().lstrip("×"))

    def animer(self, depuis: float = 0.0) -> None:
        self.t_anim = self.t_depart = depuis
        self.t0_mur = time.perf_counter()
        self.b_pause.configure(text="Pause")
        self._image_suivante()

    def _changer_lecture(self, _valeur=None) -> None:
        """New playback speed: carry on from the current instant."""
        if self.anim_id is not None:
            self.arreter_animation()
            self.animer(self.t_anim)

    def _image_suivante(self) -> None:
        r = self.resultat
        self.t_anim = self.t_depart + (time.perf_counter() - self.t0_mur) * self._facteur()
        fin = r["t"][-1]
        if self.t_anim >= fin:
            self.t_anim = fin
        self._placer(self.t_anim)
        self.curseur_t.set(self.t_anim / fin if fin > 0 else 0)
        if self.t_anim < fin:
            self.anim_id = self.after(30, self._image_suivante)
        else:
            self.anim_id = None
            self.b_pause.configure(text="Replay")

    def arreter_animation(self) -> None:
        if self.anim_id is not None:
            self.after_cancel(self.anim_id)
            self.anim_id = None

    def basculer_animation(self) -> None:
        if self.resultat is None:
            return
        if self.anim_id is not None:
            self.arreter_animation()
            self.b_pause.configure(text="Play")
        else:
            depuis = 0.0 if self.t_anim >= self.resultat["t"][-1] else self.t_anim
            self.animer(depuis)

    def _glisser_temps(self, valeur) -> None:
        if self.resultat is None:
            return
        self.arreter_animation()
        self.b_pause.configure(text="Play")
        self.t_anim = float(valeur) * self.resultat["t"][-1]
        self._placer(self.t_anim)

    # ------------------------------------------------------------------------------------------------ misc
    def effacer(self) -> None:
        self.arreter_animation()
        self.resultat = None
        self.anciens = []
        self.fond = None
        self.chiffres.configure(text="")
        self.message.configure(text="Choose a case and press Run (or Enter).")
        self._dessiner_voyants({})
        self._axes_vides()

    def enregistrer(self) -> None:
        SORTIE.mkdir(exist_ok=True)
        n = len(list(SORTIE.glob("freinage_*.png"))) + 1
        p = SORTIE / f"freinage_{n:02d}.png"
        self.fig.savefig(p, dpi=130, facecolor=self.fig.get_facecolor())
        self.message.configure(text=f"Saved: {p.name} (in python/resultats)")

    def quitter(self) -> None:
        self.arreter_animation()
        self.quit()
        self.destroy()


if __name__ == "__main__":
    Appli().mainloop()
