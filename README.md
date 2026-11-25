# TP ABS / EBS / EBD / TCS — SYSMER 3A (SeaTech)

Modélisation Simulink d'un véhicule et de ses systèmes d'aide au freinage et à la traction :

- **ABS** (anti-blocage des roues) : régulateur PID en temps continu et discret, régulateur tout-ou-rien (TOR) puis TOR amélioré
- **EBD** : répartition électronique du freinage
- **EBS / TCS** : freinage électronique et anti-patinage à l'accélération

Réalisé en binôme : E. Cherif & Guivarch.

## Contenu
| Dossier | Description |
|---|---|
| `modeles/` | Modèles Simulink (`TP_ABS_CHERIF.slx`, `TP_EBS_CHERIF.slx`, `TCS*.slx`) et constantes (`Cte_*.m`) |
| `modeles/version-initiale/` | Premier modèle ABS |
| `figures/` | Courbes de vitesse et de glissement (échelon, rampe, avec et sans ABS) |
| `rapport/` | Compte rendu (PDF) |

## Utilisation
MATLAB / Simulink **R2024b** (modèles enregistrés en R2024b, `TP_ABS_GUIVARCH.slx` en R2022b).
Lancer d'abord le script de constantes `Cte_TP_ABS_CHERIF.m`, puis ouvrir et simuler le modèle.
