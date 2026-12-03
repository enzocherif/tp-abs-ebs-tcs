# ABS, EBD and TCS: modelling and simulation of braking aids

Lab report, SYSMER 3A (SeaTech), MICROC course, supervised by Prof. Valentin Gies. Original work by Enzo Cherif and
Ewen Guivarch, November 2024, in MATLAB/Simulink
([full report, in French](rapport/CR_ABS_CHERIF_GUIVARCH.pdf)).

This README is the report rewritten around a **Python version** of the models, which needs no MATLAB licence. Every
figure below is recomputed by [`python/figures_rapport.py`](python/figures_rapport.py) from the equations of the
Simulink models, which were read block by block from the `.slx` files. The Python results match the stopping
distances of the report within 0.5 %.

![Interface](docs/figures/10_appli.png)

## Contents

1. [What the lab studies](#1-what-the-lab-studies)
2. [Parameters](#2-parameters)
3. [Braking model](#3-braking-model)
4. [Braking without ABS](#4-braking-without-abs)
5. [ABS controllers](#5-abs-controllers)
6. [Stopping distances](#6-stopping-distances)
7. [Electronic brakeforce distribution (EBD)](#7-electronic-brakeforce-distribution-ebd)
8. [Extension: other roads](#8-extension-other-roads)
9. [Extension: traction control (TCS)](#9-extension-traction-control-tcs)
10. [Verification](#10-verification)
11. [What the Simulink files actually contain](#11-what-the-simulink-files-actually-contain)
12. [Limits](#12-limits)
13. [Repository and how to run](#13-repository-and-how-to-run)

## 1. What the lab studies

A car brakes from 100 km/h. If the brake torque is larger than what the tyre can transmit, the wheel locks: the
car slides on a lower friction coefficient, stops later, and can no longer be steered. The lab builds:

- a model of the car, the wheel and the tyre–road contact, and the braking without ABS;
- four **ABS** controllers that keep the wheel slip near its optimum: PI in continuous time, PI in discrete time
  (10 kHz), bang-bang, and an improved bang-bang;
- a two-axle model with **load transfer**, which shows that the rear wheels lock first, and an **EBD** that shares
  the braking between the axles.

The Python version adds two extensions that the report lists as future work: other roads (wet, snow, ice) and
**traction control** (TCS) on a standing start.

## 2. Parameters

From `modeles/Cte_TP_ABS_CHERIF.m`:

| Symbol | Value | Meaning |
|---|---|---|
| $m$ | 1000 kg | mass of the car |
| $V_0$ | 27.77 m/s | initial speed (100 km/h) |
| $r$ | 0.3 m | wheel radius |
| $J$ | 0.5 kg·m² | inertia of one wheel |
| $f$ | 0.8 | friction limit of the "no slip" regime |
| $N = mg/4$ | 2452.5 N | load on one wheel (ABS model) |
| $K_p,\ K_i,\ K_d$ | 100, 10, 0 | PI gains |
| $T_s$ | 0.1 ms | sampling period of the discrete controllers |
| $h$ | 0.7 m | height of the centre of gravity |
| $d_{av} = d_{ar}$ | 1.5 m | centre of gravity to front and rear axles, $L = 3$ m |

## 3. Braking model

### Tyre–road contact

The friction coefficient depends on the **slip** of the wheel, the relative speed difference between the car and
the wheel:

$$g = 1 - \frac{V_{roue}}{V_{voiture}}, \qquad V_{roue} = r\,\omega$$

$g = 0$ is a free-rolling wheel and $g = 1$ a locked wheel. The models use a 21-point lookup table $f(g)$ with a
peak of 0.95 at $g = 0.2$ and 0.62 for a locked wheel. Every ABS controller aims at $g = 0.2$.

![Tyre curve](docs/figures/01_pneu.png)

The brake force on one wheel has two regimes ("Modèle de Freinage" block). As long as the demand stays below the
grip limit, the tyre transmits it; above, the force follows the table:

$$F_{frein} = \begin{cases} F_{dem} & \text{if } F_{dem} \le f\,N \\\\ f(g)\,N & \text{otherwise} \end{cases}
\qquad f\,N = 0.8 \times 2452.5 = 1962\ \text{N}$$

### Car and wheel

The car is a point mass braked by four identical wheels (report §2.8):

$$m\,\frac{dV_{voiture}}{dt} = -4\,F_{frein}$$

Each wheel is a rigid disc that receives the brake torque and the road torque (report §2.13):

$$J\,\frac{d\omega}{dt} = -C_{frein} + r\,f(g)\,N, \qquad C_{frein} = k\cdot r\,F_{dem}$$

$k = 1$ without ABS. The ABS changes $k$ (or adds a correction, §5). The wheel speed is limited to $[0, 1000]$ rad/s
and the run stops when $V_{voiture} \le 10^{-4}$ m/s.

### Hydraulic lag

The driver's demand reaches the brake through a first-order lag (report §2.16):

$$H(s) = \frac{1}{0.01\,s + 1}$$

It changes the stopping distances by less than 0.1 m (for example 41.62 m instead of 41.55 m with the bang-bang
ABS at 4000 N).

## 4. Braking without ABS

The demand is a step at $t = 0$ or a ramp. Below $f\,N = 1962$ N per wheel the wheel keeps rolling with a small
slip. Above, the slip runs past the peak of the table, the tyre force decreases, the wheel decelerates even faster
and **locks** in about 0.15 s.

![Without ABS](docs/figures/02_sans_abs.png)

| Demand | Stopping distance | Time | Maximum slip |
|---|---|---|---|
| step 1000 N | 96.7 m | 6.95 s | 0.03 |
| step 3000 N | 62.4 m | 4.53 s | 1 (locked) |
| ramp 200 N/s | 154.5 m | 8.34 s | 0.06 |
| ramp 600 N/s | 91.7 m | 5.40 s | 1 (locked after 4.1 s) |

With the wheel locked, the car decelerates at $0.62\,g$: $V_0^2 / (2 \times 0.62\,g) = 63.4$ m, against 41.4 m at the
peak $f = 0.95$. The ABS is there to recover these 22 m and, above all, to keep the wheels turning so that the car
can still be steered.

## 5. ABS controllers

All controllers work on the slip error (report §3.1.1):

$$e = g_{cible} - g, \qquad g_{cible} = 0.2$$

### PI in continuous time

$$u(t) = K_p\,e(t) + K_i \int_0^t e\,d\tau$$

In the model the PI output is not applied directly: it goes through a limited integrator (initial value 0, limits
0 and 1) whose output $k$ multiplies the driver's brake torque:

$$\frac{dk}{dt} = u, \qquad 0 \le k \le 1, \qquad C_{frein} = k\cdot r\,F_{dem}$$

### PI in discrete time

The report (§3.3.1) gives the usual velocity form at 10 kHz:

$$u[k] = u[k-1] + K_p\,(e[k] - e[k-1]) + K_i\,T_s\,e[k]$$

The Simulink model is wired differently. The proportional part is in velocity form, but the integral part goes
through a gain $K_i T_s$ and then a "Discrete-Time Integrator" (sample time $T_s$), which integrates it a second
time instead of adding it once:

$$u[k] = u[k-1] + K_p\,(e[k] - e[k-1]) + I[k], \qquad I[k+1] = I[k] + T_s \cdot K_i\,T_s\,e[k]$$

The sum of the proportional increments is just $K_p\,e[k]$, and the integral term is
$K_i T_s \int e\,dt = 10^{-3} \int e\,dt$, negligible. The discrete "PI" of the model is in practice a
proportional controller $u \approx K_p\,e$. The continuous PI is too, since $K_i = 10$ against $K_p = 100$ and
the error changes sign every few hundredths of a second. This is why both give the same distances (49.6, 43.8
and 43.7 m), within 0.06 m of a pure P ($K_i = 0$). The Python version follows the model.

### Bang-bang

The correction is $\pm 400$ according to the sign of $e$, integrated by the same limited integrator (report §3.5):

$$\frac{dk}{dt} = 400\,\mathrm{sign}(e), \qquad C_{frein} = k\cdot r\,F_{dem}$$

$k$ goes from 0 to 1 in 2.5 ms, so the brake torque switches very fast: the slip stays within a few hundredths of 0.2.

### Improved bang-bang

The MATLAB function `ABS_Control` (report §3.9), called at every step (10 kHz), moves a force by steps of 100 N,
saturates it and smooths it:

$$F_c \leftarrow \mathrm{sat}_{[-5500,\ 2000]}\big(F_c + 100\,\mathrm{sign}(e)\big), \qquad
\bar F_c \leftarrow 0.5\,\bar F_c + 0.5\,F_c$$

The report adds the correction to the driver's torque (§3.9.3):

$$C_{frein} = r\,F_{dem} + r\,\bar F_c \quad (\ge 0)$$

Because the correction is added and not multiplied, it can **raise** the braking above the demand (up to
+2000 N). That is why it stops in 42.0 m even at 2000 N, where the other controllers cannot do better than the
driver's 2000 N.

![ABS controllers](docs/figures/03_abs_correcteurs.png)

The two PI oscillate around 0.2 (from 0.1 to 0.33) with a period of about 0.1 s. Both bang-bang controllers hold the
slip much closer to 0.2, at the cost of a brake torque that switches all the time. Below about 10 km/h the slip
oscillates wildly with every controller: the slip is a ratio of two small speeds.

![First quarter of a second](docs/figures/04_zoom_abs.png)

## 6. Stopping distances

From 100 km/h on a dry road, as in Table 2 of the report:

| Controller | 2000 N (report) | 2000 N (Python) | 4000 N (report) | 4000 N (Python) | 6000 N (report) | 6000 N (Python) |
|---|---|---|---|---|---|---|
| no ABS | – | 49.5 | – | 63.0 | – | 63.2 |
| PI, continuous | 49.59 | 49.61 | 43.76 | 43.84 | 43.67 | 43.73 |
| PI, discrete | 49.59 | 49.62 | 43.82 | 43.82 | 43.67 | 43.71 |
| bang-bang | 49.46 | 49.48 | 41.66 | 41.62 | 41.65 | 41.62 |
| improved bang-bang | 41.98 | 41.98 | 42.71 | 42.53 | 41.70 | 41.74 |

![Stopping distances](docs/figures/05_tableau_distances.png)

- At 2000 N the demand is just above $f\,N = 1962$ N: the wheel does not lock even without ABS, and only the improved
  bang-bang, which can add braking, does better.
- From 4000 N, without ABS the wheel locks (63 m). Every ABS brings the distance back to 42–44 m. The physical
  limit at $f = 0.95$ is 41.4 m: the bang-bang controllers are within 0.3 m of it.
- The PI lose about 2 m because their slip oscillates between 0.1 and 0.33 instead of staying at the peak.

## 7. Electronic brakeforce distribution (EBD)

### Load transfer

At rest the load is shared according to the position of the centre of gravity (report §4.2):

$$N_{av} = m g\,\frac{d_{ar}}{L} = 0.5\,mg, \qquad N_{ar} = m g\,\frac{d_{av}}{L} = 0.5\,mg$$

When braking at the deceleration $a$, the inertia force applied at height $h$ moves load to the front axle
(report §4.3):

$$N_{av} = \frac{m g\,d_{ar} + m\,|a|\,h}{L}, \qquad N_{ar} = \frac{m g\,d_{av} - m\,|a|\,h}{L}$$

At $|a| = 5$ m/s², $N_{ar} = m \times 11.215 / 3 = 3.738\,m$ N: 3738 N for 1000 kg. The rear stays on the
ground; it would only lift at $|a| = g\,d_{av}/h = 21$ m/s².

![Load transfer](docs/figures/06_transfert_charge.png)

### Two-axle model

`TP_EBS_CHERIF.slx` separates the axles. The acceleration is the derivative of the car speed, and each axle has its
own brake model and wheel:

$$F_i = \begin{cases} F_{dem,i} & \text{if } F_{dem,i} \le f\,N_i \\\\ f(g_i)\,N_i & \text{otherwise} \end{cases}
\qquad m\,\frac{dV}{dt} = -(F_{av} + F_{ar})$$

$$J\,\frac{d\omega_i}{dt} = -r\,F_{dem,i} + r\,f(g_i)\,\frac{N_i}{2}$$

Without EBD each axle receives the driver's demand. With EBD the demand is shared in proportion to the axle loads
(report §4.7):

$$F_{dem,av} = F_{dem}\,\frac{N_{av}}{N_{av} + N_{ar}}, \qquad F_{dem,ar} = F_{dem}\,\frac{N_{ar}}{N_{av} + N_{ar}}$$

![EBD](docs/figures/07_ebd.png)

- **Without EBD, 2500 N**: the rear wheel locks after 0.14 s while the front keeps rolling, as in the report
  (figure 50). On a real car a locked rear axle makes it spin.
- **With EBD, 2500 N**: no wheel locks. Both axles have the same ratio demand/grip, so they reach the limit
  together. At 8000 N both lock, the front first (0.05 s), then the rear (0.10 s).
- **The stopping distance doubles** at 2500 N (77 m → 154 m). In this model the axles share the demand instead of
  each receiving it, so the total braking force is halved (2500 N instead of 5000 N). The report says the EBD
  reduces the distance: the simulation does not show it. A fair comparison would keep the same total force; then
  the EBD changes which axle locks, not the distance (at 8000 N: 63.3 m without, 63.0 m with).

## 8. Extension: other roads

The report only uses a dry road. Here the whole table $f(g)$ and the limit $f$ are scaled: ×0.7 wet, ×0.3 snow,
×0.1 ice. Emergency braking at 6000 N from 100 km/h:

![Roads](docs/figures/08_routes.png)

| Road | no ABS | PI | bang-bang | improved bang-bang | limit at the peak |
|---|---|---|---|---|---|
| dry | 63 m | 44 m | 42 m | 42 m | 41 m |
| wet | 90 m | 62 m | 59 m | 59 m | 59 m |
| snow | 211 m | 142 m | 138 m | 138 m | 138 m |
| ice | 634 m | 417 m | 414 m | **633 m** | 414 m |

On ice the improved bang-bang fails: its correction cannot go below −5500 N, so with a 6000 N demand the brake
torque never drops under $r \times 500$ N = 150 N·m, more than the 70 N·m the tyre can transmit on ice. The wheel
locks as without ABS. Its limits were tuned for a dry road; the controllers that scale the torque with $k$ do not
have this problem.

## 9. Extension: traction control (TCS)

The repository holds unfinished traction models (`TCS1.slx`, `tcs2.slx`, `Cte_Traction.m`). They are not in the
report. The Python version builds a standing start from their parameters and reuses the ABS controllers on the
**wheelspin**.

Electric motor (R, $K_b$, $K_m$, J and the 400 V battery from `Cte_Traction.m`). The torque is limited by the current
and, at speed, by the back-EMF:

$$C_{max}(\omega) = K_m \min\left(I_{max},\ \frac{U_{max} - K_b\,\omega}{R}\right), \qquad
\tau_i\,\frac{di}{dt} = k\,p\,\frac{C_{max}}{K_m} - i$$

$p$ is the throttle (0 to 1), $I_{max} = 8000$ A (5600 N·m at the wheel) and $\tau_i = 5$ ms; both are additions,
because `tcs2.slx` has no current limit (its motor gives 28 000 N·m at standstill).

One equivalent driven wheel carries the whole car, as in `tcs2.slx`:

$$J\,\frac{d\omega}{dt} = K_m\,i - b\,\omega - r\,F, \qquad F = f(s)\,m\,g, \qquad m\,\frac{dV}{dt} = F$$

$$s = \frac{V_{roue} - V_{voiture}}{\max(V_{roue},\ V_{voiture},\ 1\ \text{m/s})}$$

The controllers act on $e = 0.2 - s$ and their output $k$ scales the motor torque, exactly as for the ABS.

![TCS](docs/figures/09_tcs.png)

| 0–100 km/h | no TCS | PI | PI discrete | bang-bang | improved bang-bang | limit ($s$ = 0.2) |
|---|---|---|---|---|---|---|
| dry | 4.5 s | 4.1 s | 4.1 s | 3.2 s | 4.1 s | 3.0 s |
| wet | 6.4 s | 5.8 s | 5.7 s | 4.7 s | 6.0 s | 4.3 s |
| snow | 15.0 s | 12.9 s | 12.6 s | 11.1 s | 13.1 s | 9.9 s |

Without TCS the wheel spins up to about 560 km/h within 0.1 s and the car accelerates on the locked-wheel friction 0.62.
The bang-bang comes closest to the grip limit. The PI tuned for braking oscillate (slip between 0 and 0.6), so
they gain less: a TCS would need its own tuning.

## 10. Verification

- **Table 2 of the report**: the 12 stopping distances are reproduced within 0.2 m (§6).
- **Without ABS**: the 3000 N step stops in 4.53 s, against 4.52 s on the Simulink figure; the locked wheel
  decelerates at $0.62\,g$.
- **Physical limits**: the bang-bang stops in 41.6 m for a limit of 41.4 m at $f = 0.95$; on ice the controllers
  that work stop in 414–417 m, for a limit of 414 m at $0.095\,g$.
- **EBD**: stop in 5.55 s without EBD and 11.1 s with EBD at 2500 N, rear wheel locked at 0.14 s, as on the figures of
  the report (5.5 s, 11.1 s, 0.14 s).
- **Load transfer**: $N_{ar} = 3738$ N at 5 m/s², the value of report §4.4.
- **Time step**: 0.1 ms, the sampling period of the report. The wheel equation is integrated semi-implicitly
  because near standstill its time constant drops below the step.

## 11. What the Simulink files actually contain

Reading the `.slx` files block by block showed a few differences with the report:

- **`Ts = 0,0001;`** in `Cte_TP_ABS_CHERIF.m`: MATLAB reads the comma as a separator, so $T_s = 0$. The discrete PI
  then loses its integral term. The effect is small (49.62 / 43.78 / 43.68 m instead of 49.62 / 43.82 / 43.71 m).
- **StopTime "10é"** in `TP_ABS_CHERIF.slx`: a typo in the simulation stop time.
- **Improved bang-bang**: in the saved `TP_ABS_CHERIF.slx`, `ABS_Control` feeds the same limited integrator as the
  other controllers (multiplied by the torque), while the report describes an addition (§3.9.3). Only the addition
  reproduces Table 2 (41.98 m at 2000 N); the Python version follows the report.
- **EBD**: in the saved `TP_EBS_CHERIF.slx` the "Répartition Du Freinage" block is disconnected, so the file runs
  without EBD. The report's figures with EBD (stop in 11.1 s at 2500 N) match the proportional sharing above.
- **Wheel torque in the EBD model**: each wheel receives the whole axle demand $r\,F_{dem,i}$ but only half of the
  axle load $N_i/2$. The Python version keeps this to match the figures.
- **Car force in the ABS model**: below the limit $f\,N$, the car brakes with $F_{dem}$ even when the ABS reduces
  the torque on the wheel. Above the limit it follows $f(g)\,N$, which is the case in all the ABS runs.
- **`TCS.slx`** is a copy of the ABS model; `TCS1.slx` and `tcs2.slx` are traction drafts (§9).

## 12. Limits

- One quarter of the car in the ABS model; no steering, so the loss of control with locked wheels is only
  described, not simulated.
- One tyre curve, the same for all speeds; on other roads it is only scaled.
- No aerodynamic drag, flat road, rigid suspension (the load transfer is instantaneous).
- The slip, a ratio of two speeds, is not defined at standstill: all the controllers oscillate below about 10 km/h.
- The TCS is an extension without reference results; its motor current limit is an assumption.

## 13. Repository and how to run

| Path | Content |
|---|---|
| `python/` | Python version: models, interface, figures ([README](python/README.md)) |
| `docs/figures/` | Figures of this README, generated by `python/figures_rapport.py` |
| `modeles/` | Simulink models (`TP_ABS_CHERIF.slx`, `TP_EBS_CHERIF.slx`, `TCS*.slx`) and constants (`Cte_*.m`) |
| `modeles/version-initiale/` | First ABS model |
| `figures/` | Simulink figures of the report and screenshots of the block diagrams |
| `rapport/` | Report (PDF, in French) |
| `run_all.m` | MATLAB script: runs every ABS scenario of `TP_ABS_CHERIF.slx` (with the `Ts` and StopTime fixes of §11) and exports figures and a CSV to `results/` |

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install -r requirements.txt
.\.venv\Scripts\python app_freinage.py          # interface
.\.venv\Scripts\python figures_rapport.py       # regenerates docs/figures/
.\.venv\Scripts\python test_freinage.py         # checks the results against the report
```

The Simulink models need MATLAB/Simulink R2024b (`TP_ABS_GUIVARCH.slx`: R2022b). Run `Cte_TP_ABS_CHERIF.m` first,
then open and simulate a model.

The original Simulink block diagram:

![Simulink model](figures/modele/Modele_complet.png)
