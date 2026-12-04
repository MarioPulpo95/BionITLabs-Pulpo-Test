"""Verifica del modulo del braccio in una zona libera di una scena del livello 1: IK, precisione dei movimenti, pinza."""
import logging
import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
logging.basicConfig(level=logging.DEBUG, format="%(levelname)s %(name)s: %(message)s")

import numpy as np

from env import Sim, load_scenes 
from picker.robot import Braccio


def main():
    sim = Sim(load_scenes(1)[0])
    braccio = Braccio(sim)

    # Punti di partenza sopra il tavolo (x, y, z in metri, frame della base del robot).
    # Criteri di scelta:
    #   - zone LIBERE della scena 0: il test scende fino a 3 cm dal tavolo e un oggetto sotto la pinza falserebbe
    #     l'errore (oggetti tra x 0.07-0.36 e y -0.39..-0.06; vassoio circa x 0.15-0.41, y 0.06-0.32);
    #   - DIREZIONI diverse attorno alla base (davanti, sinistra, destra): il giunto 1 lavora nei due versi;
    #   - DISTANZE diverse dalla base (~0.30-0.48 m), fino quasi al limite di portata;
    #   - ALTEZZE diverse (0.10-0.20 m): in alto la pinza parte inclinata e scendendo deve raddrizzarsi.
    pos_sopra = [(0.45, 0.05, 0.15),     # davanti, oltre il bordo del vassoio
                 (0.15, 0.42, 0.20),     # a sinistra, oltre il lato del vassoio; parte inclinata (~19°)
                 (0.05, 0.30, 0.10),     # a sinistra, vicino alla base, accanto al vassoio
                 (0.42, -0.25, 0.12)]    # a destra, oltre le bottiglie
    for pos in pos_sopra:
        # 1) movimento nei giunti fin sopra il punto
        assert braccio.vai_a(pos, angolo_dita=0.3), f"punto non raggiungibile {pos}"
        braccio.attendi_arrivo()

        # 2) discesa in linea retta a 3 cm dal tavolo, come quando si va a prendere un oggetto
        pos_vicino_al_piano = (pos[0], pos[1], 0.03)
        assert braccio.linea_retta(pos_vicino_al_piano)
        braccio.attendi_arrivo()

        # 3) misuro sul robot simulato: errore = IK + inseguimento del controllore di posizione
        posizione, R = braccio.posa()
        errore_mm = np.linalg.norm(posizione - pos_vicino_al_piano) * 1000
        inclinazione = np.degrees(np.arccos(-R[2, 2]))      # angolo tra l'asse della pinza e la verticale
        print(f"{pos}: errore {errore_mm:.1f} mm, inclinazione {inclinazione:.0f} gradi")
        # 5 mm -> (dita aperte 70 mm, oggetti larghi al max ~55 mm);
        # in basso la pinza deve essere quasi verticale
        assert errore_mm < 5 and inclinazione < 10

        # 4) la pinza si chiude a vuoto (nessun oggetto in mezzo) e si riapre
        braccio.pinza(0.0)
        assert braccio.mezza_apertura < 0.002, "la pinza non si è chiusa"
        braccio.pinza(0.035)

        # 5) risalita in linea retta
        braccio.linea_retta(pos)
    print(f"ok, {sim.time:.1f} s simulati")


if __name__ == "__main__":
    main()
