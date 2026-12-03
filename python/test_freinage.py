"""Checks the Python models against the results of the report and of the Simulink figures.

    python test_freinage.py          (or: pytest test_freinage.py)

If a change to freinage.py moves a stopping distance or a time beyond the tolerance, the corresponding test fails.
"""
from __future__ import annotations

import numpy as np

from freinage import VOITURE, charges, simuler_abs, simuler_ebd, simuler_tcs

# Table 2 of the report: stopping distance (m) from 100 km/h for a step of 2000, 4000 and 6000 N
TABLEAU_2 = {
    "pi": (49.59, 43.76, 43.67),
    "tor": (49.46, 41.66, 41.65),
    "tor_ameliore": (41.98, 42.71, 41.70),
}
TOLERANCE_M = 0.3


def test_tableau_2():
    for corr, attendus in TABLEAU_2.items():
        for F, attendu in zip((2000, 4000, 6000), attendus):
            d = simuler_abs(corr, "echelon", F)["distance"]
            assert abs(d - attendu) <= TOLERANCE_M, f"{corr} at {F} N: {d:.2f} m, report {attendu} m"


def test_pi_discret_comme_pi_continu():
    for F in (2000, 4000, 6000):
        d1 = simuler_abs("pi", "echelon", F)["distance"]
        d2 = simuler_abs("pi_discret", "echelon", F)["distance"]
        assert abs(d1 - d2) < 0.1, f"{F} N: continuous {d1:.2f} m, discrete {d2:.2f} m"


def test_sans_abs():
    r = simuler_abs("aucun", "echelon", 3000)
    assert abs(r["t_arret"] - 4.52) < 0.05                       # Simulink figure: 4.52 s
    assert r["g"][r["v_voiture"] > 1].max() > 0.99               # the wheel locks
    # locked wheel: deceleration f(1)·g = 0.62·g, so V0² / (2·0.62·g) = 63.4 m
    assert abs(r["distance"] - VOITURE.v0 ** 2 / (2 * 0.62 * 9.81)) < 1.5


def test_ebd():
    sans = simuler_ebd(False, "echelon", 2500)
    avec = simuler_ebd(True, "echelon", 2500)
    assert abs(sans["t_arret"] - 5.5) < 0.1                      # report figures: 5.5 s and 11.1 s
    assert abs(avec["t_arret"] - 11.1) < 0.1
    bloque_ar = (sans["g_ar"] > 0.9) & (sans["v_voiture"] > 2)
    assert abs(sans["t"][np.argmax(bloque_ar)] - 0.14) < 0.02    # rear wheel locks at 0.14 s
    assert not ((sans["g_av"] > 0.9) & (sans["v_voiture"] > 2)).any()   # the front keeps rolling
    roule = avec["v_voiture"] > 2                                # at standstill the slip is 1 by definition
    assert avec["g_av"][roule].max() < 0.9 and avec["g_ar"][roule].max() < 0.9


def test_transfert_de_charge():
    n_av, n_ar = charges(5.0, VOITURE)
    assert abs(n_ar - 3738.3) < 0.5                              # report §4.4
    assert abs(n_av + n_ar - VOITURE.m * 9.81) < 1e-6


def test_tcs():
    sans = simuler_tcs("aucun", 1.0, route="sec")["t_cible"]
    avec = simuler_tcs("tor", 1.0, route="sec")["t_cible"]
    assert avec < sans                                           # traction control helps
    assert abs(avec - 3.2) < 0.15 and abs(sans - 4.5) < 0.15


if __name__ == "__main__":
    import time
    echecs = 0
    for nom, f in [(n, f) for n, f in globals().items() if n.startswith("test_")]:
        t = time.perf_counter()
        try:
            f()
            print(f"ok      {nom}  ({time.perf_counter() - t:.1f} s)")
        except AssertionError as err:
            echecs += 1
            print(f"FAILED  {nom}: {err}")
    raise SystemExit(1 if echecs else 0)
