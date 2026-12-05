"""Le strutture dati che descrivono la scena vista dalle camere: le produce la percezione, le usa la logica di presa.
Tutte le misure sono nel frame della base del robot, in metri e radianti."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Oggetto:
    centro: np.ndarray        # (x, y) del centro, m
    altezza: float            # m, dalla superficie del tavolo alla cima
    angolo_dita: float        # rad, direzione in cui chiudere le dita (lungo il lato corto dell'oggetto)
    larghezza: float          # m, ingombro lungo la direzione delle dita
    n_punti: int              # quanti punti 3D lo compongono: pochi punti = misura meno affidabile
    raggio: float = 0.03      # m, visto dall'alto: distanza massima dei suoi punti dal centro (ingombro)


@dataclass
class Contenitore:
    centro: np.ndarray        # (x, y), m
    lato: float               # m, lato esterno
    angolo: float             # rad, rotazione attorno alla verticale (il quadrato è uguale ogni 90°)
    altezza: float            # m, altezza delle pareti sopra il tavolo


@dataclass
class Nastro:
    x: float                  # m, centro del nastro lungo x: il nastro corre lungo y, verso -y
    larghezza: float          # m
    altezza: float            # m, quota della superficie del nastro sopra il tavolo


@dataclass
class Scena:
    z_tavolo: float                   # m, quota della superficie del tavolo
    oggetti: list                     # lista di Oggetto
    contenitore: Contenitore | None   # None se non è stato trovato
    nastro: Nastro | None = None      # None se non c'è (livelli 1 e 2)
