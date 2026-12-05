"""Mostra la IK nella finestra MuJoCo: per ogni obiettivo disegna una sfera rossa, calcola la IK, ci porta il braccio
e stampa i termini del costo. Una freccia verde segue l'asse della pinza (dritta in giù = pinza verticale).
Uso: python tools/mostra_ik.py"""
import logging
import os
import pathlib
import sys
import time

os.environ["MUJOCO_GL"] = "glfw"
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

import mujoco
import mujoco.viewer
import numpy as np

from env import Sim, load_scenes
from picker.robot import PESO_DITA, PESO_VERTICALE, Braccio

# (obiettivo, angolo delle dita): uno basso, raggiungibile con la pinza verticale, e uno alto, dove si inclina
OBIETTIVI = [((0.30, 0.00, 0.05), np.pi / 2),
             ((0.30, 0.00, 0.20), np.pi / 2),
             ((0.20, 0.35, 0.10), 0.0),
             ((0.15, 0.42, 0.25), 0.0)]


def stampa_costo(braccio, obiettivo, angolo_dita):
    posizione, R = braccio.posa()
    direzione_dita = np.array([np.cos(angolo_dita), np.sin(angolo_dita), 0.0])
    errore_mm = np.linalg.norm(posizione - obiettivo) * 1000
    verticale = PESO_VERTICALE * (1 + R[2, 2])
    dita = PESO_DITA * (1 - (R[:, 1] @ direzione_dita) ** 2)
    print(f"  angoli giunti  {np.round(braccio.angoli_giunti, 2)}")
    print(f"  asse z pinza   {np.round(R[:, 2], 3)}   inclinazione {np.degrees(np.arccos(-R[2, 2])):.1f} gradi")
    print(f"  costo = {errore_mm ** 2:.2f} (posizione, {errore_mm:.1f} mm) + {verticale:.3f} (verticale)"
          f" + {dita:.3f} (dita)")


def disegna(viewer, obiettivo, braccio):
    """Sfera rossa sull'obiettivo e freccia verde lungo l'asse z della pinza (geometrie solo visive)."""
    scena = viewer.user_scn
    scena.ngeom = 0
    mujoco.mjv_initGeom(scena.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE, [0.012, 0, 0], np.asarray(obiettivo, float),
                        np.eye(3).flatten(), [1, 0, 0, 0.8])
    posizione, R = braccio.posa()
    mujoco.mjv_initGeom(scena.geoms[1], mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                        [0, 0.8, 0, 1])
    mujoco.mjv_connector(scena.geoms[1], mujoco.mjtGeom.mjGEOM_ARROW, 0.005, posizione - R[:, 2] * 0.08, posizione)
    scena.ngeom = 2


sim = Sim(load_scenes(1)[0])
braccio = Braccio(sim)
with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
    inizio_reale, inizio_sim = time.time(), sim.time
    obiettivo_attuale = [OBIETTIVI[0][0]]

    def aggiorna_finestra():
        disegna(viewer, obiettivo_attuale[0], braccio)
        viewer.sync()
        anticipo = (sim.time - inizio_sim) - (time.time() - inizio_reale)
        if anticipo > 0:
            time.sleep(anticipo)

    braccio.ogni_20ms = aggiorna_finestra
    for obiettivo, angolo_dita in OBIETTIVI:
        obiettivo_attuale[0] = obiettivo
        print(f"\nobiettivo {obiettivo}, dita a {np.degrees(angolo_dita):.0f} gradi")
        if not braccio.vai_a(obiettivo, angolo_dita, velocita=0.8):
            print("  non raggiungibile")
            continue
        braccio.attendi_arrivo()
        stampa_costo(braccio, np.asarray(obiettivo), angolo_dita)
        braccio.aspetta(1.5)              # una pausa per guardare la posa
    print("\nfinito: chiudi la finestra")
    while viewer.is_running():
        time.sleep(0.1)
