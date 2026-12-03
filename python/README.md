# Python version of the ABS / EBD / TCS lab

The Simulink models of the lab, rewritten in Python so they run without MATLAB. The equations, parameters and
results are explained in the [main README](../README.md).

## Install

Python 3.10 or later.

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install -r requirements.txt
```

## Files

| File | Content |
|---|---|
| `freinage.py` | The models: tyre table, ABS on one wheel, two axles with EBD, TCS, and the four controllers |
| `app_freinage.py` | Interface: choose a case, watch the car brake, read the plots |
| `figures_rapport.py` | Regenerates the figures of the main README in `../docs/figures/` |
| `test_freinage.py` | Checks the models against the report (Table 2, EBD and no-ABS times, load transfer) |
| `requirements.txt` | Python packages |

## Interface

```powershell
.\.venv\Scripts\python app_freinage.py
```

- **System**: ABS (one wheel, `TP_ABS_CHERIF.slx`), EBD (two axles, `TP_EBS_CHERIF.slx`) or TCS (standing start).
- **Controller**: none, PI continuous, PI discrete, bang-bang, improved bang-bang. With EBD, a switch turns the
  load-based sharing on or off.
- **Driver**: step or ramp of brake force (per wheel for the ABS; per axle without EBD, total with EBD), or the
  throttle for the TCS.
  The hydraulic lag can be turned off in the ABS model.
- **Road**: dry (the lab), wet, snow, ice. **Car**: initial speed (target speed for the TCS) and mass (kept
  separately for each system: 1000 kg for braking, 1500 kg for the TCS by default).
- **Run** (or Enter) simulates and plays the run in real time, or 2, 4 or 8 times faster (buttons ×1 to ×8).
  The slider below the plots moves through time.
- Warning lights: the controller acting, a locked wheel (also drawn in red), wheelspin (amber).
- **Keep previous runs** leaves earlier runs of the same system in grey. **Save figure** writes a PNG to
  `python/resultats/`.

## Using the models

```python
from freinage import simuler_abs, simuler_ebd, simuler_tcs, VOITURE, resume

r = simuler_abs("tor", "echelon", 4000)                  # bang-bang, 4000 N step
print(r["distance"], r["t_arret"])                       # 41.6 m, 3.0 s

r = simuler_ebd(ebd=False, valeur=2500)                  # rear wheel locks at 0.14 s
r = simuler_tcs("tor", pedale=1.0, route="mouille")      # 0-100 km/h in 4.65 s
r = simuler_abs("pi", "rampe", 600, VOITURE.modifier(m=1500), route="neige", t_max=40)
```

| Argument | Values |
|---|---|
| `correcteur` | `"aucun"`, `"pi"`, `"pi_discret"`, `"tor"`, `"tor_ameliore"` |
| `type_` | `"echelon"` (step, value in N) or `"rampe"` (ramp, value in N/s) |
| `route` | `"sec"`, `"mouille"`, `"neige"`, `"verglas"` |
| `v` / `mot` | `VOITURE.modifier(...)` / `MOTEUR.modifier(...)` to change a parameter |

Each function returns a dictionary of NumPy arrays (`t`, `v_voiture`, `v_roue`, `g`, `x`, …) plus `distance` and
`t_arret` (or `t_cible` for the TCS). The time step is 0.1 ms; one run takes 0.05 to 0.5 s.

## Checks

```powershell
.\.venv\Scripts\python test_freinage.py       # or: pytest test_freinage.py
```

Six checks in about 2 s: the 9 distances of Table 2 within 0.3 m, the discrete PI against the continuous one, the
no-ABS stop (4.52 s, locked wheel, 63 m), the EBD times (5.5 s, 11.1 s, rear wheel locked at 0.14 s), the load
transfer (3738 N at 5 m/s²) and the TCS times.

## Figures

```powershell
.\.venv\Scripts\python figures_rapport.py                  # all figures
.\.venv\Scripts\python figures_rapport.py tableau tcs      # only some of them
.\.venv\Scripts\python figures_rapport.py capture_appli    # screenshot of the interface (needs a display)
```

## Differences from the Simulink models

- `Ts = 0,0001;` in `Cte_TP_ABS_CHERIF.m` sets $T_s = 0$ in MATLAB. The Python version uses 0.1 ms, the value
  meant by the report.
- The improved bang-bang adds its correction to the driver's torque, as in the report (§3.9.3). The saved `.slx`
  multiplies it instead, which does not reproduce Table 2.
- The EBD block is disconnected in the saved `TP_EBS_CHERIF.slx`; here it can be switched on and off.
- The wheel equation is integrated semi-implicitly, and the wheel can never turn faster than the car while braking.
  Without this, a fixed step of 0.1 ms makes the wheel overshoot near standstill.
- The other roads and the TCS are extensions. The TCS motor has a current limit (8000 A) and a 5 ms current lag
  that the draft `tcs2.slx` does not have.
