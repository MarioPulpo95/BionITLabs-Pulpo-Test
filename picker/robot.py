"""Cinematica della PiPER (calcolata dal suo stesso modello MuJoCo) e movimenti fluidi tramite sim.data.ctrl.

Qui leggo solo lo stato del robot (angoli dei giunti e modello cinematico), cioè quello che su un robot vero darebbero
gli encoder e l'URDF.
"""
import logging

import mujoco
import numpy as np
from scipy.optimize import minimize

log = logging.getLogger(__name__)

GIUNTI_BRACCIO = [f"joint{i}" for i in range(1, 7)]
DIST_PUNTA_DITA = 0.135     # m, da link6 alla punta delle dita, lungo l'asse z di link6
DIST_PUNTO_PRESA = 0.112    # m, centro dei polpastrelli (vanno da 0.075 a 0.135): il punto che porto sull'oggetto
DIST_PALMO = 0.060          # m, da link6 alla fine del corpo del polso, tra le dita: la cima dell'oggetto non deve arrivarci
MEZZA_APERTURA_MAX = 0.035  # m, metà dell'apertura massima (70 mm / 2): ctrl[6] vuole la metà dell'apertura
PUNTO_PRESA = np.array([0, 0, DIST_PUNTO_PRESA])  # lo stesso punto, nel frame di link6
PASSO_SIM = 0.002           # s, un passo di simulazione
INCLINAZIONE_MAX = 40       # gradi: oltre, la presa dall'alto non ha più senso
PESO_VERTICALE = 20         # nel costo della IK: 10° di inclinazione valgono ~0.3, cioè meno di 1 mm di errore
PESO_DITA = 5               # nel costo della IK: la direzione delle dita conta, ma meno della verticalità


class Cinematica:
    """Cinematica diretta e inversa del braccio."""

    def __init__(self, modello):
        self.modello = modello
        self.dati = mujoco.MjData(modello)
        self.indici_qpos = np.array([modello.joint(g).qposadr[0] for g in GIUNTI_BRACCIO])
        id_giunti = [modello.joint(g).id for g in GIUNTI_BRACCIO]
        self.limite_min = modello.jnt_range[id_giunti, 0]
        self.limite_max = modello.jnt_range[id_giunti, 1]
        self.limiti = list(zip(self.limite_min, self.limite_max))
        self.id_link6 = modello.body("link6").id

    def posa_pinza(self, angoli, punto=PUNTO_PRESA):
        """Cinematica diretta: dagli angoli dei giunti alla posizione nel mondo di `punto` (un punto solidale alla
        pinza, dato nel frame di link6: di solito il punto di presa) e alla rotazione R di link6.
        Colonne di R = assi della pinza nel mondo: z = dove punta, y = dove si chiudono le dita."""
        self.dati.qpos[self.indici_qpos] = angoli
        mujoco.mj_kinematics(self.modello, self.dati)
        R = self.dati.xmat[self.id_link6].reshape(3, 3).copy()
        posizione = self.dati.xpos[self.id_link6] + R @ punto
        return posizione, R

    def punto_davanti_alla_camera(self, distanza):
        """Il punto a `distanza` davanti alla camera del polso, lungo il suo asse ottico, nel frame di link6.
        Portando questo punto sopra un oggetto con la IK, la camera lo guarda da `distanza`, anche quando la
        pinza è inclinata. Posizione e direzione della camera le leggo dal modello (la camera MuJoCo guarda lungo
        il suo -z)."""
        mujoco.mj_kinematics(self.modello, self.dati)
        mujoco.mj_comPos(self.modello, self.dati)
        mujoco.mj_camlight(self.modello, self.dati)                 # posizione e orientamento delle camere
        id_camera = self.modello.camera("wrist_depth").id
        R_link6 = self.dati.xmat[self.id_link6].reshape(3, 3)
        R_camera = self.dati.cam_xmat[id_camera].reshape(3, 3)
        posizione = R_link6.T @ (self.dati.cam_xpos[id_camera] - self.dati.xpos[self.id_link6])
        direzione = R_link6.T @ -R_camera[:, 2]
        return posizione + distanza * direzione

    def ik(self, obiettivo, angolo_dita, partenza, punto=PUNTO_PRESA):
        """Cinematica inversa: cerco gli angoli che minimizzano un costo.

          costo = (errore di posizione in mm)²                 deve diventare ~0: pesa più di tutto
                + PESO_VERTICALE · (1 + R[2,2])                0 se la pinza punta dritta in giù (asse z = (0,0,-1))
                + PESO_DITA · (1 - (asse_y · direzione_dita)²)  0 se le dita sono allineate, anche girate di 180°
                                                               (la pinza è simmetrica, per questo il quadrato)

        La PiPER punta dritta in giù solo vicino al tavolo (limite del polso): più in alto la verticale non si
        raggiunge, e il minimo del costo è la pinza meno inclinata che arriva comunque sull'obiettivo
        """
        direzione_dita = np.array([np.cos(angolo_dita), np.sin(angolo_dita), 0.0])

        def costo(angoli):
            posizione, R = self.posa_pinza(angoli, punto)
            errore_mm = np.linalg.norm(posizione - obiettivo) * 1000
            errore_verticale = 1 + R[2, 2]
            errore_dita = 1 - (R[:, 1] @ direzione_dita) ** 2
            return errore_mm ** 2 + PESO_VERTICALE * errore_verticale + PESO_DITA * errore_dita

        risultato = minimize(costo, partenza, method="L-BFGS-B", bounds=self.limiti)
        angoli = risultato.x
        posizione, R = self.posa_pinza(angoli, punto)
        errore = np.linalg.norm(posizione - obiettivo)
        # inclinazione = angolo tra l'asse della pinza (colonna z di R) e la verticale (0,0,-1): cos = -R[2,2]
        inclinazione = float(np.degrees(np.arccos(np.clip(-R[2, 2], -1, 1))))
        return angoli, errore < 1e-3, inclinazione

    def ik_dall_alto(self, obiettivo, angolo_dita, angoli_attuali, punto=PUNTO_PRESA):
        """Come ik(), ma prova due partenze (la posa attuale e una posa "ragionevole" verso l'obiettivo) e tiene la
        soluzione meno inclinata: l'ottimizzazione trova il minimo vicino alla partenza, non sempre il migliore."""
        migliore = None
        for partenza in (angoli_attuali, self.posa_di_partenza_verso(obiettivo)):
            angoli, riuscita, inclinazione = self.ik(obiettivo, angolo_dita, partenza, punto)
            if riuscita and inclinazione < INCLINAZIONE_MAX and (migliore is None or inclinazione < migliore[1]):
                migliore = (angoli, inclinazione)
        if migliore is None:
            log.warning("obiettivo non raggiungibile dall'alto: %s", np.round(obiettivo, 3))
            return np.array(angoli_attuali, float), False
        log.debug("IK verso %s: inclinazione %.0f gradi", np.round(obiettivo, 3), migliore[1])
        return migliore[0], True

    def posa_di_partenza_verso(self, obiettivo):
        """Una configurazione da cui far partire la IK: base girata verso l'obiettivo, gomito in alto."""
        angolo_base = np.arctan2(obiettivo[1], obiettivo[0])
        return np.clip([angolo_base, 1.4, -1.2, 0.0, 0.9, 0.0], self.limite_min, self.limite_max)


class Braccio:
    """Muove il braccio con comandi di posizione. Ogni movimento fa andare avanti la simulazione.
    Se impostata, `ogni_20ms` viene chiamata ogni 10 step"""

    def __init__(self, sim):
        self.sim = sim
        self.cinematica = Cinematica(sim.model)
        self.comando_giunti = np.array(sim.data.ctrl[:6])
        self.comando_pinza = float(sim.data.ctrl[6])
        self.ogni_20ms = None

    # stato
    @property
    def angoli_giunti(self):
        """Angoli misurati dei 6 giunti."""
        return np.array(self.sim.data.qpos[self.cinematica.indici_qpos])

    @property
    def mezza_apertura(self):
        """Metà dell'apertura attuale della pinza, in metri: ~0 vuol dire chiusa a vuoto."""
        return float(self.sim.data.qpos[self.sim.model.joint("joint7").qposadr[0]])

    def posa(self, punto=PUNTO_PRESA):
        return self.cinematica.posa_pinza(self.angoli_giunti, punto)

    # comandi di basso livello
    def avanza(self, passi=1):
        """Avanza la simulazione scrivendo a ogni passo i comandi correnti in ctrl."""
        for _ in range(passi):
            self.sim.data.ctrl[:6] = self.comando_giunti
            self.sim.data.ctrl[6] = self.comando_pinza
            self.sim.step(1)
            if self.ogni_20ms is not None and int(round(self.sim.time / PASSO_SIM)) % 10 == 0:
                self.ogni_20ms()

    def aspetta(self, secondi):
        self.avanza(max(1, int(round(secondi / PASSO_SIM))))

    def attendi_arrivo(self, tolleranza=0.004, timeout=1.0):
        """Il controllo di posizione ha un piccolo ritardo: aspetto che i giunti siano entro `tolleranza` rad
        dal comando."""
        for _ in range(int(timeout / PASSO_SIM / 5)):
            if np.abs(self.angoli_giunti - self.comando_giunti).max() < tolleranza:
                return True
            self.avanza(5)
        log.debug("il braccio non è arrivato entro %.1f s", timeout)
        return False

    # movimenti
    def muovi_giunti(self, angoli_finali, velocita=1.5, durata_min=0.3):
        """Movimento nello spazio dei giunti con profilo minimum-jerk  s(τ) = 10τ³ - 15τ⁴ + 6τ⁵
        (parte e arriva con velocità e accelerazione nulle). La velocità massima è a metà, s'(0.5) = 1.875,
        quindi per non superare `velocita` (rad/s) la durata è T = 1.875 · Δq_max / velocita."""
        angoli_iniziali = self.comando_giunti.copy()
        durata = max(durata_min, 1.875 * np.abs(angoli_finali - angoli_iniziali).max() / velocita)
        n_passi = max(1, int(durata / PASSO_SIM))
        for i in range(1, n_passi + 1):
            tau = i / n_passi
            s = tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)
            self.comando_giunti = angoli_iniziali + (angoli_finali - angoli_iniziali) * s
            self.avanza(1)

    def vai_a(self, obiettivo, angolo_dita, velocita=1.5, punto=PUNTO_PRESA):
        """Porta `punto` della pinza (di solito il punto di presa) sull'obiettivo, con la pinza più verticale
        possibile e con un movimento nei giunti. Restituisce False, senza muoversi, se non è raggiungibile."""
        angoli, riuscita = self.cinematica.ik_dall_alto(np.asarray(obiettivo, float), angolo_dita, self.comando_giunti,
                                                        punto)
        if riuscita:
            self.muovi_giunti(angoli, velocita)
        return riuscita

    def linea_retta(self, arrivo, velocita=0.15, punto=PUNTO_PRESA):
        """`punto` della pinza (di solito il punto di presa) va in linea retta fino ad `arrivo` a circa `velocita` m/s: 
        serve per scendere sull'oggetto e risalire senza urtare niente.
        La retta è divisa in tratti da 20 ms: per ogni tratto una IK, partendo dagli angoli del tratto precedente. 
        Restituisce False se un punto della retta non è raggiungibile."""
        inizio, R = self.cinematica.posa_pinza(self.comando_giunti, punto)
        angolo_dita = np.arctan2(R[1, 1], R[0, 1])       # direzione attuale delle dita (colonna y di R)
        arrivo = np.asarray(arrivo, float)
        n_tratti = max(2, int(np.linalg.norm(arrivo - inizio) / velocita / 0.02))
        for i in range(1, n_tratti + 1):
            tau = i / n_tratti
            s = tau * tau * (3 - 2 * tau)                 # parte e arriva con velocità nulla
            angoli, riuscita, _ = self.cinematica.ik(inizio + (arrivo - inizio) * s, angolo_dita,
                                                     self.comando_giunti, punto)
            if not riuscita:
                log.warning("linea retta interrotta: %s non raggiungibile", np.round(arrivo, 3))
                return False
            precedenti = self.comando_giunti.copy()
            for k in range(1, 11):                        # 10 passi da 2 ms, interpolando in modo lineare
                self.comando_giunti = precedenti + (angoli - precedenti) * k / 10
                self.avanza(1)
        return True

    def segui(self, traiettoria, durata, angolo_dita, chiudi_dopo=None, punto=PUNTO_PRESA):
        """`punto` della pinza segue `traiettoria(t)` (t in s da adesso) per `durata` s, con una IK ogni 20 ms come
        in linea_retta: serve per prendere un oggetto che si muove. Da `chiudi_dopo` s in poi la pinza si chiude
        mentre il braccio continua a seguire. Restituisce False se un punto non è raggiungibile."""
        for i in range(1, max(1, int(round(durata / 0.02))) + 1):
            t = i * 0.02
            if chiudi_dopo is not None and t >= chiudi_dopo:
                self.comando_pinza = 0.0
            angoli, riuscita, _ = self.cinematica.ik(np.asarray(traiettoria(t), float), angolo_dita,
                                                     self.comando_giunti, punto)
            if not riuscita:
                log.warning("inseguimento interrotto: %s non raggiungibile", np.round(traiettoria(t), 3))
                return False
            precedenti = self.comando_giunti.copy()
            for k in range(1, 11):
                self.comando_giunti = precedenti + (angoli - precedenti) * k / 10
                self.avanza(1)
        return True

    def pinza(self, mezza_apertura, secondi=0.4):
        """Comanda la pinza (0 = chiusa, 0.035 = tutta aperta) e aspetta che si muova."""
        self.comando_pinza = float(np.clip(mezza_apertura, 0.0, MEZZA_APERTURA_MAX))
        self.aspetta(secondi)
