"""Esegue solution.run su tutte le scene di un livello e conta quanti oggetti finiscono nel contenitore.
Uso: python tools/valuta.py [livello] [prima scena] [ultima scena]

Per contare legge le posizioni vere degli oggetti dalla simulazione."""
import logging
import os
import pathlib
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

import numpy as np

import solution
from env import Sim, load_scenes


def oggetti_dentro(sim, scena):
    """Quanti oggetti hanno la base dentro il contenitore."""
    k = scena["container"]
    c, s = np.cos(k["yaw"]), np.sin(k["yaw"])
    dentro = 0
    for i in range(len(scena["objects"])):
        x, y, z = sim.data.body(f"object{i}").xpos
        dx, dy = x - k["x"], y - k["y"]
        locale = np.array([c * dx + s * dy, -s * dx + c * dy])
        if np.all(np.abs(locale) < k["side"] / 2) and z < scena["table_z"] + k["height"]:
            dentro += 1
    return dentro


def main():
    livello = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    scene = load_scenes(livello)
    prima = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    ultima = int(sys.argv[3]) if len(sys.argv) > 3 else len(scene) - 1
    totale_dentro = totale = 0
    risultati = []
    for scena in scene[prima:ultima + 1]:
        sim = Sim(scena)
        inizio = time.time()
        solution.run(sim)
        dentro, n = oggetti_dentro(sim, scena), len(scena["objects"])
        sim.close()
        totale_dentro += dentro
        totale += n
        risultati.append(f"{scena['id']}: {dentro}/{n} nel contenitore, {sim.time:.0f} s simulati, "
                         f"{time.time() - inizio:.0f} s reali")
        print(risultati[-1], flush=True)
    print("\n" + "\n".join(risultati))
    print(f"totale: {totale_dentro}/{totale} ({100 * totale_dentro / totale:.0f}%)")


if __name__ == "__main__":
    main()
