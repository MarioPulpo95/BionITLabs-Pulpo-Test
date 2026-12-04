"""Verifica della percezione sulle 10 scene del livello 1"""
import logging
import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(name)s: %(message)s")

import numpy as np

from env import Sim, load_scenes
from picker.percezione import osserva_scena
from picker.robot import Braccio

SPESSORE_PARETE = 0.005   # m, dal file env/world.py: il lato nel file della scena è quello interno


def differenza_angolo_90(a, b):
    """Differenza tra due angoli di un quadrato, che è uguale ogni 90°."""
    d = (a - b) % (np.pi / 2)
    return min(d, np.pi / 2 - d)


def main():
    errori_centri, problemi = [], 0
    for scena in load_scenes(1):
        sim = Sim(scena)
        vista = osserva_scena(sim, Braccio(sim))
        sim.close()

        # tavolo
        errore_tavolo = abs(vista.z_tavolo - scena["table_z"]) * 1000

        # contenitore
        vero = scena["container"]
        c = vista.contenitore
        if c is None:
            print(f"{scena['id']}: contenitore NON trovato")
            problemi += 1
            continue
        errore_cont = np.linalg.norm(c.centro - [vero["x"], vero["y"]]) * 1000
        errore_lato = (c.lato - (vero["side"] + 2 * SPESSORE_PARETE)) * 1000
        errore_ang = np.degrees(differenza_angolo_90(c.angolo, vero["yaw"]))

        # oggetti: per ogni oggetto vero cerco quello trovato più vicino
        trovati = np.array([o.centro for o in vista.oggetti]) if vista.oggetti else np.zeros((0, 2))
        righe = []
        for o in scena["objects"]:
            if len(trovati) == 0:
                righe.append(f"{o['type']}: MANCANTE")
                problemi += 1
                continue
            distanze = np.linalg.norm(trovati - [o["x"], o["y"]], axis=1)
            j = int(np.argmin(distanze))
            errore = distanze[j] * 1000
            errore_altezza = (vista.oggetti[j].altezza - o["h"]) * 1000
            if errore > 20:
                problemi += 1
                righe.append(f"{o['type']}: MANCANTE ({errore:.0f} mm)")
            else:
                errori_centri.append(errore)
                righe.append(f"{o['type']} {errore:.0f}mm h{errore_altezza:+.0f}")
        if len(vista.oggetti) != len(scena["objects"]):
            problemi += 1

        print(f"{scena['id']}: tavolo {errore_tavolo:.1f} mm | contenitore centro {errore_cont:.0f} mm, "
              f"lato {errore_lato:+.0f} mm, angolo {errore_ang:.1f}° | oggetti {len(vista.oggetti)}/"
              f"{len(scena['objects'])}: " + ", ".join(righe))

    print(f"\nerrore medio sul centro degli oggetti {np.mean(errori_centri):.1f} mm, "
          f"massimo {np.max(errori_centri):.1f} mm; problemi: {problemi}")
    assert problemi == 0


if __name__ == "__main__":
    main()
