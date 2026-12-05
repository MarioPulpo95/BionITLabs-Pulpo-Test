"""Guarda il braccio muoversi in una finestra MuJoCo (serve uno schermo: lancialo sul PC, non via SSH).
Uso: python tools/guarda_braccio.py [livello] [scena]"""
import logging
import os
import pathlib
import sys
import time

os.environ["MUJOCO_GL"] = "glfw"          # finestra a schermo, non rendering off-screen EGL
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.DEBUG, format="%(levelname)s %(name)s: %(message)s")

import mujoco.viewer  # noqa: E402

from env import Sim, load_scenes  # noqa: E402
from picker.robot import Braccio  # noqa: E402

livello = int(sys.argv[1]) if len(sys.argv) > 1 else 1
scena = int(sys.argv[2]) if len(sys.argv) > 2 else 0
sim = Sim(load_scenes(livello)[scena])
braccio = Braccio(sim)

with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
    inizio_reale, inizio_sim = time.time(), sim.time

    def aggiorna_finestra():
        """Ridisegna e rallenta la simulazione al tempo reale, così si vede il movimento."""
        viewer.sync()
        anticipo = (sim.time - inizio_sim) - (time.time() - inizio_reale)
        if anticipo > 0:
            time.sleep(anticipo)

    braccio.ogni_20ms = aggiorna_finestra
    for sopra, angolo_dita in [((0.45, 0.05, 0.15), 0.0), ((0.15, 0.42, 0.20), 1.57), ((0.42, -0.25, 0.12), 0.8)]:
        print("vado sopra", sopra)
        braccio.vai_a(sopra, angolo_dita)                # movimento nei giunti fin sopra il punto
        braccio.linea_retta((sopra[0], sopra[1], 0.03))  # scendo dritto, pinza verticale
        braccio.pinza(0.0)                               # chiudo
        braccio.pinza(0.035)                             # apro
        braccio.linea_retta(sopra)                       # risalgo dritto
    print("finito: chiudi la finestra")
    while viewer.is_running():
        time.sleep(0.1)
