"""Livello 3: gli oggetti arrivano su un nastro che li porta verso -y; il contenitore è fermo.

Ciclo:  dalla posa iniziale la camera head guarda il nastro -> segue il prossimo oggetto in arrivo per ~1 s e ne
misura la velocità -> il braccio va sopra il punto dove l'oggetto sarà tra poco -> quando arriva, scende e chiude la
pinza muovendosi insieme al nastro -> sale e posa l'oggetto nel contenitore come ai livelli 1 e 2 -> ricomincia,
finché c'è tempo. La velocità del nastro si misura dalle immagini, oggetto per oggetto.
"""
import logging
from dataclasses import replace

import numpy as np

from .modelli import Scena
from .percezione import nuvola_di_punti, trova_oggetti
from .presa import ALTEZZA_SICURA, MARGINE_SOPRA, PRESA_MINIMA, altezza_di_presa
from .robot import MEZZA_APERTURA_MAX

log = logging.getLogger(__name__)

PAUSA_OSSERVAZIONI = 0.2    # s tra due immagini della camera head
OSSERVAZIONI_MIN = 5        # immagini di fila dello stesso oggetto (~0.8 s) prima di misurarne la velocità
Y_AGGANCIO_MAX = 0.25       # m: il braccio aggancia l'oggetto tra queste y, raggiungibili con la pinza verticale
Y_AGGANCIO_MIN = -0.32      # con -0.20 un oggetto passato mentre il braccio posava il precedente era già perso
Y_VISTA_INTERA = 0.30       # m: la camera head vede il nastro fino a y = 0.41; oltre 0.30 un oggetto può essere tagliato
TEMPO_PER_ANDARE = 2.0      # s, stima per andare dalla posa iniziale sopra il nastro e fermarsi
VELOCITA_MAX = 0.10         # m/s, per decidere quali oggetti si fa ancora in tempo a prendere
DISCESA = 0.6               # s, dalla quota sopra l'oggetto alla quota di presa, seguendo il nastro
CHIUSURA = 0.6              # s, la pinza si chiude mentre il braccio continua a seguire il nastro


def oggetti_visti(sim, scena):
    """Una immagine della camera head. Restituisce tutti gli oggetti e quelli sul nastro: per questi l'altezza è
    misurata dalla superficie del nastro, che è più alta del tavolo."""
    punti, colori = nuvola_di_punti(sim, "head")
    tutti = trova_oggetti(punti, colori, scena.z_tavolo)
    n = scena.nastro
    sul_nastro = [replace(o, altezza=o.altezza - n.altezza) for o in tutti
                  if abs(o.centro[0] - n.x) < n.larghezza / 2 + 0.01]
    return tutti, sul_nastro


def segui_il_prossimo(compito, scena):
    """Guarda il nastro finché il prossimo oggetto in arrivo, tra quelli che si fa ancora in tempo a prendere, non è
    stato visto OSSERVAZIONI_MIN volte di fila. Conto solo gli oggetti visti per intero: un oggetto che sta entrando
    nell'immagine ne mostra solo una parte, il suo centro sembra avanzare più piano e la velocità risulta più bassa.
    Restituisce la sua storia [(t, oggetto)] e tutti gli oggetti visti nell'ultima immagine."""
    y_limite = Y_AGGANCIO_MIN + VELOCITA_MAX * TEMPO_PER_ANDARE
    storia = []
    while True:
        tutti, sul_nastro = oggetti_visti(compito.sim, scena)
        in_arrivo = [o for o in sul_nastro if y_limite < o.centro[1] < Y_VISTA_INTERA]
        if in_arrivo:
            o = min(in_arrivo, key=lambda o: o.centro[1])
            if storia:
                precedente = storia[-1][1]
                if abs(o.centro[0] - precedente.centro[0]) > 0.03 or o.centro[1] > precedente.centro[1] + 0.01:
                    storia = []                        # è un altro oggetto: ricomincio
            storia.append((compito.sim.time, o))
            if len(storia) >= OSSERVAZIONI_MIN:
                return storia, tutti
        compito.braccio.aspetta(PAUSA_OSSERVAZIONI)


def esegui_sul_nastro(compito, scena):
    b, sim, n, k = compito.braccio, compito.sim, scena.nastro, scena.contenitore
    velocita = []                                      
    # Dalla posa iniziale il vassoio ricade sul bordo dell'immagine della camera head: gli oggetti posati nella sua
    # metà lontana non si vedono. Ricordo quindi dove li ho posati nel contenitore.
    posati = []
    piu_alto = 0.0
    z_nastro = scena.z_tavolo + n.altezza
    while True:
        b.muovi_giunti(compito.posa_iniziale)           # dalla posa iniziale il braccio non copre il nastro
        b.attendi_arrivo()
        b.pinza(MEZZA_APERTURA_MAX, secondi=0.1)
        storia, tutti = segui_il_prossimo(compito, scena)

        # velocità del nastro: retta y(t) dei centri visti
        tt = np.array([t for t, _ in storia])
        yy = np.array([o.centro[1] for _, o in storia])
        pendenza, intercetta = np.polyfit(tt, yy, 1)
        if -pendenza > 0.005:
            velocita.append(-pendenza)
        if not velocita:
            continue
        v = float(np.median(velocita))
        t0, y0 = tt[-1], pendenza * tt[-1] + intercetta

        def y_al(t):
            return y0 - v * (t - t0)

        oggetto = replace(storia[-1][1],
                          centro=np.array([np.median([o.centro[0] for _, o in storia]), y0]),
                          altezza=float(np.median([o.altezza for _, o in storia])))
        x = oggetto.centro[0]
        piu_alto = max(piu_alto, oggetto.altezza)
        presa = altezza_di_presa(oggetto)
        z_presa = z_nastro + presa
        z_sopra = z_nastro + oggetto.altezza + MARGINE_SOPRA
        # in alto il fondo dell'oggetto passa sopra gli altri oggetti sul nastro e sopra le pareti del contenitore
        z_trasporto = max(scena.z_tavolo + ALTEZZA_SICURA, z_nastro + presa + piu_alto + 0.03,
                          scena.z_tavolo + k.altezza + presa + 0.03)

        y_aggancio = min(y_al(sim.time + TEMPO_PER_ANDARE), Y_AGGANCIO_MAX)
        log.info("oggetto sul nastro in (%.3f, %.3f), alto %.0f mm, nastro a %.0f mm/s: aggancio a y = %.3f, "
                 "t = %.1f s", x, y0, 1000 * oggetto.altezza, 1000 * v, y_aggancio, sim.time)
        if y_aggancio < Y_AGGANCIO_MIN:
            log.info("troppo tardi per questo oggetto")
            continue
        if not b.vai_a([x, y_aggancio, z_sopra], oggetto.angolo_dita):
            log.info("punto di aggancio non raggiungibile")
            continue
        b.attendi_arrivo()
        t_aggancio = t0 + (y0 - y_aggancio) / v
        if t_aggancio > sim.time:
            b.aspetta(t_aggancio - sim.time)
        else:
            log.info("arrivato sopra l'oggetto con %.2f s di ritardo", sim.time - t_aggancio)

        t_inizio = sim.time

        def traiettoria(t):
            s = min(1.0, t / DISCESA)
            s = s * s * (3 - 2 * s)
            return [x, y_al(t_inizio + t), z_sopra + (z_presa - z_sopra) * s]

        if not b.segui(traiettoria, DISCESA + CHIUSURA, oggetto.angolo_dita, chiudi_dopo=DISCESA):
            b.pinza(MEZZA_APERTURA_MAX, secondi=0.2)
            continue
        preso = b.mezza_apertura > PRESA_MINIMA
        log.info("presa sul nastro: dita aperte di %.0f mm -> %s", 2000 * b.mezza_apertura,
                 "ok" if preso else "a vuoto")
        x_ora, y_ora, _ = b.posa()[0]
        b.linea_retta([x_ora, y_ora, z_trasporto])
        if preso and b.mezza_apertura > PRESA_MINIMA:
            posto = compito.posa(oggetto, Scena(z_tavolo=scena.z_tavolo, oggetti=tutti + posati, contenitore=k),
                                 z_trasporto)
            posati.append(replace(oggetto, centro=posto))
        else:
            b.pinza(MEZZA_APERTURA_MAX, secondi=0.2)
