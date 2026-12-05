"""Percezione con le camere: head + wrist

Dalla depth ricavo una nuvola di punti 3D nel frame della base del robot; dalla camera color distinguo:
  - tavolo:      il piano più esteso, beige
  - robot:       grigio/nero -> si scarta
  - contenitore: blu
  - oggetti:     colori accesi, sopra il tavolo
"""
import logging

import numpy as np
from scipy import ndimage

from .modelli import Contenitore, Nastro, Oggetto, Scena

log = logging.getLogger(__name__)

SOGLIA_SOPRA_TAVOLO = 0.006     # m, un punto più alto di così rispetto al tavolo è sopra il tavolo
SATURAZIONE_MIN = 0.35          # sotto questa saturazione il colore è grigio/beige: non è un oggetto
TINTA_CONTENITORE = (200, 250)  # gradi: intervallo di tinta del blu del contenitore
CELLA_GRIGLIA = 0.004           # m, lato delle celle della griglia vista dall'alto per separare gli oggetti
PUNTI_MIN_OGGETTO = 60          # gruppi più piccoli sono rumore
LUMINOSITA_NASTRO = 0.35        # il nastro è grigio scuro: sotto questa luminosità e poco saturo
PUNTI_MIN_NASTRO = 5000         # dalla camera head il nastro dà ~40000 punti


# --- dalla camera ai punti 3D -------------------------------------------------------------------------------------
def nuvola_di_punti(sim, camera="head"):
    """Punti 3D (nel frame della base) e colore di ogni pixel valido che cade anche nell'immagine a
    colori. Restituisce (punti Nx3, colori Nx3 in [0,1])."""
    profondita = sim.depth(camera)                    # 480x848, metri lungo l'asse ottico, 0 = nessuna misura
    colore = sim.color(camera)                        # 480x848x3, campo visivo più stretto della profondità
    K_prof, K_col = sim.intrinsics("depth"), sim.intrinsics("color")
    altezza_img, larghezza_img = profondita.shape

    # coordinate pixel (u = colonna, v = riga) di ogni pixel di profondità
    v, u = np.mgrid[0:altezza_img, 0:larghezza_img]
    f, cx, cy = K_prof[0, 0], K_prof[0, 2], K_prof[1, 2]

    # Le due immagini hanno lo stesso centro ottico e lo stesso orientamento, cambia solo la focale:
    # lo stesso raggio cade nel pixel a colori  u_col = cx + (u - cx) · f_col / f_prof
    scala = K_col[0, 0] / f
    u_col = np.round(cx + (u - cx) * scala).astype(int)
    v_col = np.round(cy + (v - cy) * scala).astype(int)
    validi = (profondita > 0) & (u_col >= 0) & (u_col < larghezza_img) & (v_col >= 0) & (v_col < altezza_img)

    # modello pinhole: dal pixel e dalla profondità d al punto nel frame ottico (x a destra, y in giù, z avanti)
    d = profondita[validi]
    x_ottico = (u[validi] - cx) / f * d
    y_ottico = (v[validi] - cy) / f * d
    punti_camera = np.stack([x_ottico, y_ottico, d], axis=1)

    # dal frame ottico al mondo. La camera MuJoCo ha y in su e z all'indietro: rispetto al frame ottico
    # sono le colonne 1 e 2 cambiate di segno.
    id_camera = sim.model.camera(f"{camera}_depth").id
    R_ottico = sim.data.cam_xmat[id_camera].reshape(3, 3) * np.array([1, -1, -1])
    punti = punti_camera @ R_ottico.T + sim.data.cam_xpos[id_camera]

    colori = colore[v_col[validi], u_col[validi]] / 255.0
    return punti, colori


# --- colore -------------------------------------------------------------------------------------------------------
def saturazione_e_tinta(colori):
    """Saturazione (0..1) e tinta (gradi, 0..360) di ogni colore RGB, come nel modello HSV."""
    massimo, minimo = colori.max(axis=1), colori.min(axis=1)
    delta = np.maximum(massimo - minimo, 1e-6)        # evita la divisione per zero sui grigi puri
    saturazione = delta / np.maximum(massimo, 1e-6)
    r, g, b = colori[:, 0], colori[:, 1], colori[:, 2]
    tinta = np.select([massimo == r, massimo == g],
                      [((g - b) / delta) % 6, (b - r) / delta + 2],
                      (r - g) / delta + 4) * 60
    return saturazione, tinta


def classifica_colori(colori):
    """Per ogni punto dice se il colore è quello di un oggetto o del contenitore.
    Restituisce due maschere booleane (oggetto, contenitore); il resto (tavolo, robot, ombre) è in nessuna delle due."""
    saturazione, tinta = saturazione_e_tinta(colori)
    acceso = saturazione > SATURAZIONE_MIN
    blu = acceso & (tinta > TINTA_CONTENITORE[0]) & (tinta < TINTA_CONTENITORE[1])
    return acceso & ~blu, blu


# --- tavolo -------------------------------------------------------------------------------------------------------
def stima_altezza_tavolo(punti, colori):
    """Il tavolo è la superficie orizzontale più estesa: tra i punti poco saturi (beige), prendo l'altezza più
    frequente (istogramma con classi di 2 mm) e la rifinisco con la mediana dei punti vicini."""
    saturazione, _ = saturazione_e_tinta(colori)
    z = punti[saturazione < SATURAZIONE_MIN, 2]
    z = z[(z > -0.1) & (z < 0.1)]                     # il tavolo varia di ±30 mm attorno a 0
    conteggi, bordi = np.histogram(z, bins=np.arange(-0.1, 0.1, 0.002))
    z_moda = bordi[np.argmax(conteggi)] + 0.001       # centro della classe più numerosa
    return float(np.median(z[np.abs(z - z_moda) < 0.004]))


# --- contenitore --------------------------------------------------------------------------------------------------
def rotazione_2d(angolo):
    c, s = np.cos(angolo), np.sin(angolo)
    return np.array([[c, -s], [s, c]])


def trova_contenitore(punti, colori, z_tavolo):
    """Il contenitore è blu. È un quadrato: cerco la rotazione per cui il rettangolo che racchiude i punti blu
    (visti dall'alto) ha area minima. Da lì ricavo centro, lato e angolo."""
    _, blu = classifica_colori(colori)
    blu &= punti[:, 2] > z_tavolo - 0.01
    if blu.sum() < 200:
        log.warning("contenitore non trovato")
        return None
    xy = punti[blu, :2]
    origine = xy.mean(axis=0)

    migliore = None
    for angolo in np.radians(np.arange(0, 90, 1.0)):
        # ruoto i punti di -angolo: se il contenitore è ruotato di `angolo`, ora ha i lati allineati agli assi
        ruotati = (xy - origine) @ rotazione_2d(angolo)
        basso, alto = np.percentile(ruotati, [1, 99], axis=0)   # percentili invece di min/max: ignorano il rumore
        area = np.prod(alto - basso)
        if migliore is None or area < migliore[0]:
            migliore = (area, angolo, basso, alto)

    _, angolo, basso, alto = migliore
    centro = origine + rotazione_2d(angolo) @ ((basso + alto) / 2)   # centro del rettangolo, riportato nel mondo
    lato = float(np.mean(alto - basso))
    altezza = float(np.percentile(punti[blu, 2], 98) - z_tavolo)
    return Contenitore(centro=centro, lato=lato, angolo=float(angolo), altezza=altezza)


# --- nastro -------------------------------------------------------------------------------------------------------
def trova_nastro(punti, colori, z_tavolo):
    """Il nastro (livello 3) è una striscia grigio scuro lungo y, rialzata di qualche cm sul tavolo. Cerco i punti scuri
    e poco saturi tra 1.5 e 6 cm sopra il tavolo: il centro lungo x è la classe più piena dell'istogramma in x, la
    larghezza la parte centrale dei punti vicini. Restituisce None se non c'è."""
    saturazione, _ = saturazione_e_tinta(colori)
    scuro = (saturazione < SATURAZIONE_MIN) & (colori.max(axis=1) < LUMINOSITA_NASTRO)
    scuro &= (punti[:, 2] > z_tavolo + 0.015) & (punti[:, 2] < z_tavolo + 0.06)
    if scuro.sum() < PUNTI_MIN_NASTRO:
        return None
    p = punti[scuro]
    conteggi, bordi = np.histogram(p[:, 0], bins=np.arange(-0.2, 0.8, 0.01))
    x_moda = bordi[np.argmax(conteggi)] + 0.005
    vicini = p[np.abs(p[:, 0] - x_moda) < 0.12]
    y_basso, y_alto = np.percentile(vicini[:, 1], [1, 99])
    if len(vicini) < PUNTI_MIN_NASTRO or y_alto - y_basso < 0.4:  # una striscia lunga, non una macchia scura
        return None
    x_basso, x_alto = np.percentile(vicini[:, 0], [2, 98])
    return Nastro(x=float((x_basso + x_alto) / 2), larghezza=float(x_alto - x_basso),
                  altezza=float(np.median(vicini[:, 2]) - z_tavolo))


# --- oggetti ------------------------------------------------------------------------------------------------------
def punti_degli_oggetti(punti, colori, z_tavolo):
    """Punti che appartengono a qualche oggetto: colore da oggetto e sopra il tavolo."""
    oggetto, _ = classifica_colori(colori)
    sopra = (punti[:, 2] > z_tavolo + SOGLIA_SOPRA_TAVOLO) & (punti[:, 2] < z_tavolo + 0.3)
    return punti[oggetto & sopra]


def raggruppa_dall_alto(candidati):
    """Separa i punti in gruppi guardandoli dall'alto: li proietto su una griglia di celle da 4 mm e prendo i gruppi
    di celle collegate. Ogni punto della superficie di un oggetto cade dentro la sua impronta sul tavolo, quindi
    oggetti distanti più di ~1 cm restano separati. Restituisce il numero del gruppo di ogni punto (da 1 in su)."""
    celle = np.floor((candidati[:, :2] - candidati[:, :2].min(axis=0)) / CELLA_GRIGLIA).astype(int)
    griglia = np.zeros(celle.max(axis=0) + 1, bool)
    griglia[celle[:, 0], celle[:, 1]] = True
    griglia = ndimage.binary_closing(griglia)                          # chiude i buchi lasciati dal rumore
    etichette, _ = ndimage.label(griglia, structure=np.ones((3, 3)))   # celle connesse, anche in diagonale
    return etichette[celle[:, 0], celle[:, 1]]


def trova_oggetti(punti, colori, z_tavolo):
    """Oggetti = gruppi di punti colorati sopra il tavolo, separati guardandoli dall'alto."""
    candidati = punti_degli_oggetti(punti, colori, z_tavolo)
    if len(candidati) == 0:
        return []
    gruppo = raggruppa_dall_alto(candidati)
    oggetti = []
    for i in range(1, gruppo.max() + 1):
        p = candidati[gruppo == i]
        if len(p) >= PUNTI_MIN_OGGETTO:
            oggetti.append(descrivi_oggetto(p, z_tavolo))
    log.info("trovati %d oggetti", len(oggetti))
    return oggetti


def descrivi_oggetto(p, z_tavolo):
    """Centro, altezza e direzione di presa di un oggetto dai suoi punti.
    La camera vede la cima e il fianco rivolto verso di lei: il centro dei punti del fianco è spostato verso la
    camera. La cima invece è centrata sull'asse (tappo della bottiglia, faccia superiore del blocco, calotta della
    palla), quindi uso i punti dell'ultimo centimetro."""
    z_cima = np.percentile(p[:, 2], 98)                           # 98° percentile: robusto ai punti rumorosi
    cima = p[p[:, 2] > z_cima - 0.01]
    centro = cima[:, :2].mean(axis=0)

    # Direzione delle dita: lungo il lato corto della cima. Con la PCA, l'autovettore della covarianza con
    # l'autovalore più piccolo è la direzione in cui i punti sono meno sparsi, cioè il lato corto.
    _, autovettori = np.linalg.eigh(np.cov((cima[:, :2] - centro).T))
    asse_corto = autovettori[:, 0]                                 # eigh ordina gli autovalori dal più piccolo
    angolo_dita = float(np.arctan2(asse_corto[1], asse_corto[0]))
    larghezza = float(np.ptp(cima[:, :2] @ asse_corto))
    # Ingombro: quanto si allontanano dal centro i punti di tutto l'oggetto, visto dall'alto.
    # Vale per qualsiasi rotazione dell'oggetto: serve a decidere dove c'è posto nel contenitore.
    # 99° percentile: con il 95° si tagliavano gli angoli dei blocchi.
    raggio = float(np.percentile(np.linalg.norm(p[:, :2] - centro, axis=1), 99))
    return Oggetto(centro=centro, altezza=float(z_cima - z_tavolo), angolo_dita=angolo_dita, larghezza=larghezza,
                   n_punti=len(p), raggio=raggio)


# --- ricognizione -------------------------------------------------------------------------------------------------
# Pose della camera del polso che completano la vista della camera head. Sono angoli dei giunti fissi, non punti
# del tavolo: la camera è montata di lato, e la zona che inquadra dipende da come è girato il polso.
#   vista 1: x 0.01..0.68, y 0.24..0.65    la fascia vicina alla camera head, che la sua camera a colori non vede
#   vista 2: x 0.17..0.74, y -0.38..-0.03  davanti a destra, dove il braccio in posa iniziale copre le cime
POSE_RICOGNIZIONE = [np.array([0.89, 1.63, -1.58, 0.08, 1.22, -0.65]),
                     np.array([-0.43, 1.50, -1.45, -0.06, 1.22, -2.03])]


def ricognizione(sim, braccio, dopo_ogni_vista=None):
    """Camera head dalla posa attuale del braccio, poi camera del polso dalle POSE_RICOGNIZIONE. Le nuvole di punti
    si sommano: il robot è grigio e viene scartato in ogni vista."""
    viste = []

    def guarda(camera):
        viste.append(nuvola_di_punti(sim, camera))
        if dopo_ogni_vista is not None:
            dopo_ogni_vista(camera)

    guarda("head")
    for angoli in POSE_RICOGNIZIONE:
        braccio.muovi_giunti(angoli)
        braccio.attendi_arrivo()
        guarda("wrist")

    punti = np.concatenate([p for p, _ in viste])
    colori = np.concatenate([c for _, c in viste])
    return punti, colori


def osserva_scena(sim, braccio):
    """Ricognizione del tavolo e analisi della nuvola di punti: tavolo, contenitore, oggetti."""
    punti, colori = ricognizione(sim, braccio)
    z_tavolo = stima_altezza_tavolo(punti, colori)
    contenitore = trova_contenitore(punti, colori, z_tavolo)
    oggetti = trova_oggetti(punti, colori, z_tavolo)
    nastro = trova_nastro(punti, colori, z_tavolo)
    log.info("tavolo a z = %.3f m, %d oggetti, contenitore %s%s", z_tavolo, len(oggetti),
             "trovato" if contenitore else "non trovato",
             f", nastro a x = {nastro.x:.3f} m largo {1000 * nastro.larghezza:.0f} mm" if nastro else "")
    return Scena(z_tavolo=z_tavolo, oggetti=oggetti, contenitore=contenitore, nastro=nastro)
