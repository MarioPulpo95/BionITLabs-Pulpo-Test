"""Esegue solution.run su una scena e, dopo ogni posa, stampa dove sono davvero gli oggetti: nel riferimento del
contenitore, quota della base sopra il tavolo, inclinazione, e se `valuta.py` lo conterebbe dentro (D) o no (-).
Serve a capire cosa è andato storto quando un oggetto manca: coricato, impilato, sul bordo, fuori.
Legge le posizioni vere dalla simulazione, come valuta.py: è uno strumento di diagnosi.
Uso: python tools/controlla_pose.py [livello] [scena]"""
import logging
import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
logging.getLogger("OpenGL").setLevel(logging.WARNING)

import numpy as np

import picker.presa as presa
import solution
from env import Sim, load_scenes


def stato(sim, scena):
    """Una riga per oggetto: posizione nel riferimento del contenitore (mm), quota della base, inclinazione."""
    k = scena["container"]
    c, s = np.cos(k["yaw"]), np.sin(k["yaw"])
    righe = []
    for i, o in enumerate(scena["objects"]):
        corpo = sim.data.body(f"object{i}")
        x, y, z = corpo.xpos
        dx, dy = x - k["x"], y - k["y"]
        locale = np.array([c * dx + s * dy, -s * dx + c * dy])
        inclinazione = np.degrees(np.arccos(np.clip(corpo.xmat.reshape(3, 3)[2, 2], -1, 1)))
        dentro = np.all(np.abs(locale) < k["side"] / 2) and z < scena["table_z"] + k["height"]
        righe.append(f"    object{i} {o['type']:6s} h {1000 * o['h']:3.0f}: ({1000 * locale[0]:+5.0f}, "
                     f"{1000 * locale[1]:+5.0f}) mm, base a {1000 * (z - scena['table_z']):4.0f} mm, "
                     f"inclinato {inclinazione:3.0f}°  {'D' if dentro else '-'}")
    return "\n".join(righe)


def main():
    livello = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    numero = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    scena = load_scenes(livello)[numero]
    k = scena["container"]
    sim = Sim(scena)
    print(f"{scena['id']}: contenitore lato interno {1000 * k['side']:.0f} mm, pareti alte {1000 * k['height']:.0f} mm")

    posa = presa.Compito.posa

    def posa_e_stampa(self, oggetto, scena_vista, z_trasporto):
        posa(self, oggetto, scena_vista, z_trasporto)
        self.braccio.aspetta(0.5)                       # lascio assestare l'oggetto
        print(f"--- dopo la posa {self.posati}, t = {sim.time:.1f} s\n{stato(sim, scena)}", flush=True)

    presa.Compito.posa = posa_e_stampa
    solution.run(sim)
    print(f"--- fine, t = {sim.time:.1f} s\n{stato(sim, scena)}")
    sim.close()


if __name__ == "__main__":
    main()
