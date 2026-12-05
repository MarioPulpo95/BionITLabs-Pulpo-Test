"""Task: guardare il tavolo, prendere un oggetto alla volta e posarlo nel contenitore.

Ciclo:  osserva la scena -> sceglie un oggetto fuori dal contenitore -> lo prende dall'alto -> lo posa -> ricomincia.
Dopo ogni oggetto la scena viene osservata di nuovo: se un oggetto è stato urtato, la sua nuova posizione è quella vista.
"""
import logging

import numpy as np

from .percezione import nuvola_di_punti, osserva_scena, trova_oggetti
from .robot import DIST_PALMO, DIST_PUNTA_DITA, DIST_PUNTO_PRESA, MEZZA_APERTURA_MAX, PUNTO_PRESA

log = logging.getLogger(__name__)

ALTEZZA_SICURA = 0.20       # m sopra il tavolo: a questa quota il punto di presa si sposta tra oggetto e contenitore
MARGINE_SOPRA = 0.06        # m, il punto di presa si ferma sopra la cima dell'oggetto prima di scendere
DISTANZA_OSSERVAZIONE = 0.28  # m, da quanto lontano la camera del polso riguarda un oggetto prima di prenderlo
SPAZIO_PUNTE = 0.004        # m, distanza minima tra la punta delle dita e il tavolo
SPAZIO_PALMO = 0.005        # m, distanza minima tra la cima dell'oggetto e il palmo
PRESA_MINIMA = 0.004        # m, metà apertura: sotto, le dita si sono chiuse a vuoto
TENTATIVI_MAX = 3           # per oggetto: poi lo si lascia stare
PARETE = 0.005              # m, spessore delle pareti del contenitore (il fondo è spesso uguale)
SPAZIO_INTORNO = 0.006      # m, spazio libero lasciato tra l'oggetto posato e gli altri oggetti
SPAZIO_PARETE = 0.003       # m, tra l'oggetto posato e le pareti: le pareti sono ferme e misurate entro ~3 mm
PASSO_POSTI = 0.005         # m, passo della griglia dei posti possibili nel contenitore
APERTURA_RILASCIO = 0.008   # m, al rilascio ogni dito si allontana di tanto dall'oggetto, non di più


def altezza_di_presa(oggetto):
    """Quota del punto di presa sopra il tavolo: a metà oggetto, ma
    - non così in basso che le punte tocchino il tavolo (le punte sono DIST_PUNTA_DITA - DIST_PUNTO_PRESA = 23 mm sotto
      il punto di presa);
    - non così in basso che la cima arrivi al palmo (che è DIST_PUNTO_PRESA - DIST_PALMO = 52 mm sopra il punto di
      presa). Esempio: bottiglia di 167 mm -> a metà sarebbe 84 mm, ma la cima finirebbe 83 mm sopra il punto di
      presa, contro il palmo: la prendo a 167 - 52 + 5 = 120 mm."""
    minimo = DIST_PUNTA_DITA - DIST_PUNTO_PRESA + SPAZIO_PUNTE
    sotto_al_palmo = oggetto.altezza - (DIST_PUNTO_PRESA - DIST_PALMO - SPAZIO_PALMO)
    return max(oggetto.altezza / 2, sotto_al_palmo, minimo)


def dentro_al_contenitore(punto, contenitore):
    """Vero se il punto (x, y) cade dentro il quadrato del contenitore."""
    c, s = np.cos(contenitore.angolo), np.sin(contenitore.angolo)
    dx, dy = np.asarray(punto) - contenitore.centro
    locale = np.array([c * dx + s * dy, -s * dx + c * dy])          # punto nel riferimento del contenitore
    return bool(np.all(np.abs(locale) < contenitore.lato / 2))


def posto_nel_contenitore(contenitore, raggio, occupati):
    """Il punto (x, y) dove posare un oggetto di ingombro `raggio`. `occupati` sono gli oggetti già nel contenitore.
    Immagino una griglia di posti possibili tra quelli dove l'oggetto non tocca pareti e altri oggetti, scelgo
    il più lontano dal centro. Così i primi oggetti vanno verso gli angoli e il centro resta libero per gli ultimi.
    Se non c'è un posto libero, si sceglie quello con più spazio intorno."""
    c, s = np.cos(contenitore.angolo), np.sin(contenitore.angolo)
    asse_x, asse_y = np.array([c, s]), np.array([-s, c])
    # Verso le pareti basta un margine piccolo: con 6 mm come tra gli oggetti, in una scatola con 5 oggetti grandi
    # quelli negli angoli restavano troppo verso il centro e per l'ultimo non c'era posto.
    mezzo = max(contenitore.lato / 2 - PARETE - raggio - SPAZIO_PARETE, 0.0)
    passi = np.arange(-mezzo, mezzo + 1e-9, PASSO_POSTI) if mezzo > 0 else np.zeros(1)
    a, b = np.meshgrid(passi, passi)
    posti = np.column_stack([a.ravel(), b.ravel()])                         # nel riferimento del contenitore
    spazio = np.full(len(posti), np.inf)                                    # distanza libera dagli altri oggetti
    for o in occupati:
        d = o.centro - contenitore.centro
        locale = np.array([d @ asse_x, d @ asse_y])
        spazio = np.minimum(spazio, np.linalg.norm(posti - locale, axis=1) - o.raggio - raggio)
    liberi = spazio >= SPAZIO_INTORNO
    if liberi.any():
        scelto = posti[liberi][np.argmax(np.linalg.norm(posti[liberi], axis=1))]
    else:
        scelto = posti[np.argmax(spazio)]
    return contenitore.centro + scelto[0] * asse_x + scelto[1] * asse_y


def scegli_oggetto(oggetti, scartati):
    """Il prossimo oggetto da prendere: il più vicino alla base, così il braccio non passa sopra gli altri.
    `scartati` sono i centri degli oggetti già provati troppe volte."""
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
        # la percezione viene testata dalla posa iniziale del robot quindi torno alla posa iniziale ad ogni osservazione
        self.posa_iniziale = braccio.comando_giunti.copy()

    def quota_di_trasporto(self, oggetto, scena):
        """Quota del punto di presa durante gli spostamenti con l'oggetto in mano: il fondo dell'oggetto deve
        passare sopra le pareti del contenitore e sopra l'oggetto più alto rimasto sul tavolo.
        Esempio: bottiglia di 13 cm presa a metà (6.5 cm), sul tavolo una bottiglia di 15 cm
        -> 6.5 + 15 + 3 = 24.5 cm."""
        piu_alto = max([o.altezza for o in scena.oggetti if o is not oggetto] + [scena.contenitore.altezza])
        return scena.z_tavolo + max(ALTEZZA_SICURA, altezza_di_presa(oggetto) + piu_alto + 0.03)

    def guarda_da_vicino(self, oggetto, z_tavolo):
        """Riguarda l'oggetto con la camera del polso, dall'alto: da lì si vede tutta la cima e il centro è più preciso.
        Alla IK chiedo di portare sulla cima il punto DISTANZA_OSSERVAZIONE davanti alla camera, non il punto di presa:
        la camera è montata di lato e, quando il braccio è inclinato, guarderebbe altrove. La distanza deve superare
        0.2 m, sotto la camera non misura."""
        x, y = oggetto.centro
        davanti_alla_camera = self.braccio.cinematica.punto_davanti_alla_camera(DISTANZA_OSSERVAZIONE)
        if not self.braccio.vai_a([x, y, z_tavolo + oggetto.altezza], oggetto.angolo_dita,
                                  punto=davanti_alla_camera):
            return oggetto
        self.braccio.attendi_arrivo()
        punti, colori = nuvola_di_punti(self.sim, "wrist")
        visti = [o for o in trova_oggetti(punti, colori, z_tavolo)
                 if np.linalg.norm(o.centro - oggetto.centro) < 0.04]
        if not visti:
            log.info("da vicino non vedo l'oggetto: tengo la stima della ricognizione")
            return oggetto
        nuovo = min(visti, key=lambda o: np.linalg.norm(o.centro - oggetto.centro))
        log.info("da vicino: centro spostato di %.0f mm", 1000 * np.linalg.norm(nuovo.centro - oggetto.centro))
        return nuovo

    def prendi(self, oggetto, z_tavolo, z_trasporto):
        """Prende l'oggetto dall'alto. Restituisce (True se dopo la chiusura le dita stringono qualcosa, l'oggetto
        rivisto da vicino): le sue misure servono anche alla posa, quelle della ricognizione sono meno precise."""
        b = self.braccio
        # L'oggetto "rivisto" sostituisce quello della ricognizione
        b.pinza(MEZZA_APERTURA_MAX, secondi=0.1)
        oggetto = self.guarda_da_vicino(oggetto, z_tavolo)
        x, y = oggetto.centro
        z_presa = z_tavolo + altezza_di_presa(oggetto)
        z_sopra = max(z_tavolo + oggetto.altezza + MARGINE_SOPRA, z_presa + 0.04)

        if not b.vai_a([x, y, z_sopra], oggetto.angolo_dita):
            return False, oggetto
        b.attendi_arrivo()
        if not b.linea_retta([x, y, z_presa]):
            return False, oggetto
        b.attendi_arrivo()
        b.pinza(0.0, secondi=0.6)
        presa = b.mezza_apertura > PRESA_MINIMA
        log.info("presa a (%.3f, %.3f): dita aperte di %.0f mm -> %s", x, y, 2000 * b.mezza_apertura,
                 "ok" if presa else "a vuoto")
        b.linea_retta([x, y, z_trasporto])
        return presa and b.mezza_apertura > PRESA_MINIMA, oggetto  # ancora in mano dopo la salita?

    def posa(self, oggetto, scena, z_trasporto):
        """Porta l'oggetto in mano sopra il contenitore, lo abbassa fino a poco sopra il fondo e lo lascia.
        Sul posto porto il fondo dell'oggetto, non il punto di presa: vicino alla base la pinza può essere inclinata
        anche di qualche grado, e il fondo di una bottiglia presa a metà si sposterebbe di qualche mm, 
        abbastanza per finire sulla parete di una scatola stretta. Restituisce il posto scelto."""
        b = self.braccio
        k = scena.contenitore
        dentro = [o for o in scena.oggetti if dentro_al_contenitore(o.centro, k)]
        x, y = posto_nel_contenitore(k, oggetto.raggio, dentro)
        presa = altezza_di_presa(oggetto)                     # dal fondo dell'oggetto al punto di presa
        fondo = PUNTO_PRESA + np.array([0, 0, presa])         # il fondo dell'oggetto in mano, nel frame di link6
        z_fondo = scena.z_tavolo + PARETE + 0.015             # fondo dell'oggetto 15 mm sopra il fondo
        # Dita lungo la diagonale, dal centro verso l'angolo: è la direzione con più spazio prima delle pareti
        dx, dy = np.array([x, y]) - k.centro
        angolo_dita = np.arctan2(dy, dx) if np.hypot(dx, dy) > 0.01 else k.angolo

        if not b.vai_a([x, y, z_trasporto - presa], angolo_dita, punto=fondo):
            fondo = PUNTO_PRESA                                # irraggiungibile: torno al punto di presa
            b.vai_a([x, y, z_trasporto], angolo_dita)
            z_fondo += presa
        b.attendi_arrivo()
        b.linea_retta([x, y, z_fondo], punto=fondo)
        # Apro di poco: in una scatola stretta le dita aperte del tutto (70 mm) toccherebbero le pareti
        b.pinza(min(b.mezza_apertura + APERTURA_RILASCIO, MEZZA_APERTURA_MAX), secondi=0.4)
        # Risalgo dritto da dove sono: tornando sopra il posto, con la pinza inclinata le dita trascinerebbero l'oggetto
        x_ora, y_ora, _ = b.posa()[0]
        b.linea_retta([x_ora, y_ora, z_trasporto])
        self.posati += 1
        return np.array([x, y])

    def esegui(self):
        scartati, tentativi = [], {}
        while True:
            # Ogni osservazione parte dalla posa iniziale. Dopo una posa il braccio è sopra il contenitore e copre
            # alla camera head una parte del tavolo: alcuni oggetti potrebbero non essere visibili correttamente
            self.braccio.muovi_giunti(self.posa_iniziale)
            self.braccio.attendi_arrivo()
            scena = osserva_scena(self.sim, self.braccio)
            if scena.contenitore is None:
                log.error("contenitore non trovato: mi fermo")
                return
            if scena.nastro is not None:
                # livello 3: gli oggetti arrivano dal nastro, si prendono mentre passano
                from .nastro import esegui_sul_nastro
                return esegui_sul_nastro(self, scena)
            fuori = [o for o in scena.oggetti if not dentro_al_contenitore(o.centro, scena.contenitore)]
            oggetto = scegli_oggetto(fuori, scartati)
            if oggetto is None:
                log.info("nessun oggetto da prendere: fine (%d posati, t = %.1f s)", self.posati, self.sim.time)
                return

            chiave = tuple(np.round(oggetto.centro, 2))
            tentativi[chiave] = tentativi.get(chiave, 0) + 1
            log.info("oggetto in (%.3f, %.3f), alto %.0f mm: tentativo %d, t = %.1f s", *oggetto.centro,
                     oggetto.altezza * 1000, tentativi[chiave], self.sim.time)
            z_trasporto = self.quota_di_trasporto(oggetto, scena)
            # Alla posa passo l'oggetto rivisto da vicino: il raggio visto dalla camera head è gonfiato per le
            # tazze (fino a 43 mm invece di 26), e con quel raggio una tazza non sta in un angolo
            presa, rivisto = self.prendi(oggetto, scena.z_tavolo, z_trasporto)
            if presa:
                self.posa(rivisto, scena, z_trasporto)
            else:
                self.braccio.pinza(MEZZA_APERTURA_MAX, secondi=0.2)
                if tentativi[chiave] >= TENTATIVI_MAX:
                    scartati.append(oggetto.centro)
