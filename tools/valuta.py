"""Esegue solution.run su tutte le scene di un livello e conta quanti oggetti finiscono nel contenitore.
Uso: python tools/valuta.py [livello] [prima scena] [ultima scena]"""
import logging
import os
import pathlib
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

import mujoco
import numpy as np

import solution
from env import Sim, load_scenes


def quota_della_base(sim, i):
    """Quota del punto più basso dell'oggetto i, qualunque sia la sua rotazione. Non uso l'origine del corpo: per la
    palla è il punto più basso solo finché non rotola (una palla ruotata di 136° ha l'origine sopra il centro)."""
    m, d = sim.model, sim.data
    corpo = m.body(f"object{i}").id
    piu_basso = np.inf
    for g in np.flatnonzero(m.geom_bodyid == corpo):
        asse_z = d.geom_xmat[g].reshape(3, 3)[2]              # componenti verticali degli assi del geom
        dimensioni = m.geom_size[g]
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE:
            sotto = dimensioni[0]
        elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:  # raggio, mezza altezza
            sotto = abs(asse_z[2]) * dimensioni[1] + np.sqrt(max(0.0, 1 - asse_z[2] ** 2)) * dimensioni[0]
        else:                                                  # box: mezze dimensioni
            sotto = np.abs(asse_z) @ dimensioni
        piu_basso = min(piu_basso, d.geom_xpos[g][2] - sotto)
    return piu_basso


def posizione_nel_contenitore(sim, scena, i):
    """Centro di massa dell'oggetto i nel riferimento del contenitore (x, y), quota della base sopra il tavolo e se è
    dentro: centro di massa dentro il quadrato e base sotto il bordo."""
    k = scena["container"]
    c, s = np.cos(k["yaw"]), np.sin(k["yaw"])
    x, y, _ = sim.data.body(f"object{i}").xipos
    dx, dy = x - k["x"], y - k["y"]
    locale = np.array([c * dx + s * dy, -s * dx + c * dy])
    base = quota_della_base(sim, i) - scena["table_z"]
    dentro = bool(np.all(np.abs(locale) < k["side"] / 2) and base < k["height"])
    return locale, base, dentro


def oggetti_dentro(sim, scena):
    """Quanti oggetti sono dentro il contenitore."""
    return sum(posizione_nel_contenitore(sim, scena, i)[2] for i in range(len(scena["objects"])))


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
