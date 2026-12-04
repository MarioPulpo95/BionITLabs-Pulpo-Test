"""Task: guardare il tavolo, prendere un oggetto alla volta e posarlo nel contenitore.

Ciclo:  osserva la scena -> sceglie un oggetto fuori dal contenitore -> lo prende dall'alto -> lo posa -> ricomincia.
Dopo ogni oggetto la scena viene osservata di nuovo: se un oggetto è stato urtato, la sua nuova posizione è quella vista.
"""
import logging

import numpy as np

from .percezione import osserva_scena
from .robot import DIST_PUNTA_DITA, DIST_PUNTO_PRESA, MEZZA_APERTURA_MAX

log = logging.getLogger(__name__)

ALTEZZA_SICURA = 0.20       # m sopra il tavolo: a questa quota il punto di presa si sposta tra oggetto e contenitore
MARGINE_SOPRA = 0.06        # m, il punto di presa si ferma sopra la cima dell'oggetto prima di scendere
SPAZIO_PUNTE = 0.004        # m, distanza minima tra la punta delle dita e il tavolo
PRESA_MINIMA = 0.004        # m, metà apertura: sotto, le dita si sono chiuse a vuoto
TENTATIVI_MAX = 3           # per oggetto: poi lo si lascia stare
PARETE = 0.005              # m, spessore delle pareti del contenitore (il fondo è spesso uguale)

# Dove posare gli oggetti nel contenitore, nel suo sistema di riferimento:
# prima il centro, poi verso gli angoli, così gli oggetti non finiscono uno sopra l'altro.
POSTI_NEL_CONTENITORE = [(0, 0), (0.065, 0.065), (-0.065, -0.065), (0.065, -0.065), (-0.065, 0.065)]


def altezza_di_presa(oggetto):
    """Quota del punto di presa sopra il tavolo: a metà oggetto, ma non troppo in basso le punte potrebbero toccare il tavolo
    (le punte sono DIST_PUNTA_DITA - DIST_PUNTO_PRESA = 23 mm sotto il punto di presa)."""
    minimo = DIST_PUNTA_DITA - DIST_PUNTO_PRESA + SPAZIO_PUNTE
    return max(oggetto.altezza / 2, minimo)


def dentro_al_contenitore(punto, contenitore):
    """True se il punto (x, y) cade dentro il quadrato del contenitore."""
    c, s = np.cos(contenitore.angolo), np.sin(contenitore.angolo)
    dx, dy = np.asarray(punto) - contenitore.centro
    locale = np.array([c * dx + s * dy, -s * dx + c * dy])          # punto nel riferimento del contenitore
    return bool(np.all(np.abs(locale) < contenitore.lato / 2))


def posto_nel_contenitore(contenitore, numero):
    """Il punto (x, y) dove posare l'oggetto."""
    a, b = POSTI_NEL_CONTENITORE[numero % len(POSTI_NEL_CONTENITORE)]
    c, s = np.cos(contenitore.angolo), np.sin(contenitore.angolo)
    return contenitore.centro + np.array([c * a - s * b, s * a + c * b])


def scegli_oggetto(oggetti, scartati):
    """Il prossimo oggetto da prendere: il più vicino alla base, così il braccio non passa sopra gli altri.
    `scartati` sono i centri degli oggetti già provati più di TENTATIVI_MAX volte."""
    candidati = [o for o in oggetti
                 if all(np.linalg.norm(o.centro - c) > 0.03 for c in scartati)]
    if not candidati:
        return None
    return min(candidati, key=lambda o: np.linalg.norm(o.centro))


class Compito:
    def __init__(self, sim, braccio):
        self.sim = sim
        self.braccio = braccio
        self.posati = 0

    def prendi(self, oggetto, z_tavolo):
        """Prende l'oggetto dall'alto. Restituisce True se dopo la chiusura le dita stringono qualcosa."""
        b = self.braccio
        x, y = oggetto.centro
        z_presa = z_tavolo + altezza_di_presa(oggetto)
        z_sopra = max(z_tavolo + oggetto.altezza + MARGINE_SOPRA, z_presa + 0.04)

        b.pinza(MEZZA_APERTURA_MAX, secondi=0.1)
        if not b.vai_a([x, y, z_sopra], oggetto.angolo_dita):
            return False
        b.attendi_arrivo()
        if not b.linea_retta([x, y, z_presa]):
            return False
        b.attendi_arrivo()
        b.pinza(0.0, secondi=0.6)
        presa = b.mezza_apertura > PRESA_MINIMA
        log.info("presa a (%.3f, %.3f): dita aperte di %.0f mm -> %s", x, y, 2000 * b.mezza_apertura,
                 "ok" if presa else "a vuoto")
        b.linea_retta([x, y, z_tavolo + max(ALTEZZA_SICURA, altezza_di_presa(oggetto) + 0.08)])
        return presa and b.mezza_apertura > PRESA_MINIMA          # ancora in mano dopo la salita?

    def posa(self, oggetto, scena):
        """Porta l'oggetto sopra il contenitore, lo abbassa fino al fondo e lo lascia."""
        b = self.braccio
        k = scena.contenitore
        x, y = posto_nel_contenitore(k, self.posati)
        presa = altezza_di_presa(oggetto)                     # dal fondo dell'oggetto al punto di presa
        z_trasporto = scena.z_tavolo + max(ALTEZZA_SICURA, presa + k.altezza + 0.04)
        z_rilascio = scena.z_tavolo + PARETE + 0.015 + presa  # fondo dell'oggetto 15 mm sopra il fondo

        b.vai_a([x, y, z_trasporto], k.angolo)
        b.attendi_arrivo()
        b.linea_retta([x, y, z_rilascio])
        b.pinza(MEZZA_APERTURA_MAX, secondi=0.4)
        b.linea_retta([x, y, z_trasporto])
        self.posati += 1

    def esegui(self):
        scartati, tentativi = [], {}
        while True:
            scena = osserva_scena(self.sim, self.braccio)
            if scena.contenitore is None:
                log.error("contenitore non trovato: mi fermo")
                return
            fuori = [o for o in scena.oggetti if not dentro_al_contenitore(o.centro, scena.contenitore)]
            oggetto = scegli_oggetto(fuori, scartati)
            if oggetto is None:
                log.info("nessun oggetto da prendere: fine (%d posati, t = %.1f s)", self.posati, self.sim.time)
                return

            chiave = tuple(np.round(oggetto.centro, 2))
            tentativi[chiave] = tentativi.get(chiave, 0) + 1
            log.info("oggetto in (%.3f, %.3f), alto %.0f mm: tentativo %d, t = %.1f s", *oggetto.centro,
                     oggetto.altezza * 1000, tentativi[chiave], self.sim.time)
            if self.prendi(oggetto, scena.z_tavolo):
                self.posa(oggetto, scena)
            else:
                self.braccio.pinza(MEZZA_APERTURA_MAX, secondi=0.2)
                if tentativi[chiave] >= TENTATIVI_MAX:
                    scartati.append(oggetto.centro)
