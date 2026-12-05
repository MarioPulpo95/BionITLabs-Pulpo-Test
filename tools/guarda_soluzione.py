"""Esegue solution.run su una scena e la mostra in una finestra MuJoCo.
Uso: python tools/guarda_soluzione.py [livello] [scena] [velocità]
     velocità 1 = tempo reale, 2 = il doppio,"""
import logging
import os
import pathlib
import sys
import time

os.environ["MUJOCO_GL"] = "glfw"          # su Windows EGL non esiste; anche le camere usano glfw
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

import mujoco.viewer
import solution
from env import Sim, load_scenes

livello = int(sys.argv[1]) if len(sys.argv) > 1 else 1
numero = int(sys.argv[2]) if len(sys.argv) > 2 else 0
velocita = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
sim = Sim(load_scenes(livello)[numero])

with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
    inizio_reale, inizio_sim = time.time(), sim.time
    passo_originale = sim.step

    def passo_con_finestra(n=1):
        """Avanza come sim.step, ma ogni 20 ms simulati ridisegna la finestra e rallenta al tempo reale."""
        for _ in range(n):
            passo_originale(1)
            if round(sim.time / 0.002) % 10 == 0:
                viewer.sync()
                anticipo = (sim.time - inizio_sim) / velocita - (time.time() - inizio_reale)
                if anticipo > 0:
                    time.sleep(anticipo)

    sim.step = passo_con_finestra
    solution.run(sim)
    print(f"finito dopo {sim.time:.0f} s simulati: chiudi la finestra")
    while viewer.is_running():
        time.sleep(0.1)
