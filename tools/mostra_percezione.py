"""Salva in out/ le immagini di ogni passo della percezione per una scena, per vedere cosa succede dentro.
Uso: python tools/mostra_percezione.py [livello] [scena]

  1_head_colore.png         cosa vede la camera head (colore)
  2_head_profondita.png     la sua profondità: più chiaro = più vicino, nero = nessuna misura
  3_head_classi.png         il filtro sul colore: oggetti in verde, contenitore in blu, il resto scurito
  4_polso_vista1.png        cosa vede la camera del polso nelle due pose di ricognizione
  5_polso_vista2.png
  6_vista_dall_alto.png     tutti i punti visti dall'alto (1 pixel = 2 mm): tavolo grigio, contenitore blu,
                            ogni oggetto trovato con un colore diverso; croce = centro trovato,
                            segmento = direzione in cui si chiuderanno le dita, cerchio bianco = posizione vera
"""
import logging
import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
CARTELLA_PROGETTO = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(CARTELLA_PROGETTO))
logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")

import numpy as np
from PIL import Image, ImageDraw

from env import Sim, load_scenes
from picker import percezione as P
from picker.robot import Braccio

USCITA = CARTELLA_PROGETTO / "out"
MM_PER_PIXEL = 2
X_MIN, X_MAX, Y_MIN, Y_MAX = -0.15, 0.75, -0.55, 0.70     # m, zona del tavolo disegnata dall'alto


def classi_colore(immagine):
    """Il filtro sul colore applicato direttamente all'immagine: verde = oggetto, blu = contenitore."""
    colori = immagine.reshape(-1, 3) / 255.0
    oggetto, blu = P.classifica_colori(colori)
    uscita = (colori * 0.35 * 255).astype(np.uint8)           # tutto scurito...
    uscita[oggetto] = [40, 220, 40]                            # tutti gli oggetti
    uscita[blu] = [40, 90, 255]                                # il contenitore
    return uscita.reshape(immagine.shape)


def in_pixel(x, y):
    """Dal punto sul tavolo (m) al pixel dell'immagine vista dall'alto: x verso l'alto, y verso sinistra
    (come guardare il tavolo stando dietro al robot)."""
    colonna = (Y_MAX - y) * 1000 / MM_PER_PIXEL
    riga = (X_MAX - x) * 1000 / MM_PER_PIXEL
    return colonna, riga


def vista_dall_alto(punti, colori, scena_vista, scena_vera):
    larghezza = int((Y_MAX - Y_MIN) * 1000 / MM_PER_PIXEL)
    altezza = int((X_MAX - X_MIN) * 1000 / MM_PER_PIXEL)
    immagine = np.full((altezza, larghezza, 3), 30, np.uint8)

    def disegna_punti(p, colore):
        colonna, riga = in_pixel(p[:, 0], p[:, 1])
        dentro = (colonna >= 0) & (colonna < larghezza) & (riga >= 0) & (riga < altezza)
        immagine[riga[dentro].astype(int), colonna[dentro].astype(int)] = colore

    z_tavolo = scena_vista.z_tavolo
    saturazione, _ = P.saturazione_e_tinta(colori)
    vicino_al_tavolo = np.abs(punti[:, 2] - z_tavolo) < 0.004
    disegna_punti(punti[vicino_al_tavolo & (saturazione < P.SATURAZIONE_MIN)], [110, 110, 110])
    _, blu = P.classifica_colori(colori)
    disegna_punti(punti[blu], [40, 90, 255])

    # ogni gruppo di punti (oggetto) con un colore diverso
    candidati = P.punti_degli_oggetti(punti, colori, z_tavolo)
    if len(candidati):
        gruppo = P.raggruppa_dall_alto(candidati)
        tavolozza = np.random.default_rng(1).integers(90, 255, (gruppo.max() + 1, 3))
        for i in range(1, gruppo.max() + 1):
            disegna_punti(candidati[gruppo == i], tavolozza[i])

    disegno = Image.fromarray(immagine)
    penna = ImageDraw.Draw(disegno)
    for o in scena_vera["objects"]:                                     # posizione vera: cerchio bianco
        c, r = in_pixel(o["x"], o["y"])
        raggio = o["R"] * 1000 / MM_PER_PIXEL
        penna.ellipse([c - raggio, r - raggio, c + raggio, r + raggio], outline=(255, 255, 255))
    for o in scena_vista.oggetti:                                       # centro trovato e direzione delle dita
        c, r = in_pixel(*o.centro)
        penna.line([c - 6, r, c + 6, r], fill=(255, 0, 0), width=2)
        penna.line([c, r - 6, c, r + 6], fill=(255, 0, 0), width=2)
        dx, dy = np.cos(o.angolo_dita) * 0.035, np.sin(o.angolo_dita) * 0.035
        c1, r1 = in_pixel(o.centro[0] - dx, o.centro[1] - dy)
        c2, r2 = in_pixel(o.centro[0] + dx, o.centro[1] + dy)
        penna.line([c1, r1, c2, r2], fill=(255, 255, 0), width=2)
    k = scena_vista.contenitore                                         # quadrato del contenitore trovato
    if k is not None:
        mezzo = k.lato / 2
        angoli = [(-mezzo, -mezzo), (mezzo, -mezzo), (mezzo, mezzo), (-mezzo, mezzo), (-mezzo, -mezzo)]
        cs, sn = np.cos(k.angolo), np.sin(k.angolo)
        vertici = [in_pixel(k.centro[0] + a * cs - b * sn, k.centro[1] + a * sn + b * cs) for a, b in angoli]
        penna.line(vertici, fill=(255, 0, 255), width=2)
    c, r = in_pixel(0, 0)                                               # base del robot
    penna.ellipse([c - 8, r - 8, c + 8, r + 8], outline=(255, 128, 0), width=2)
    return disegno


def main():
    livello = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    numero = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    scena_vera = load_scenes(livello)[numero]
    sim = Sim(scena_vera)
    braccio = Braccio(sim)
    USCITA.mkdir(exist_ok=True)

    # immagini della camera head, prima che il braccio si muova
    colore = sim.color("head")
    Image.fromarray(colore).save(USCITA / "1_head_colore.png")
    profondita = sim.depth("head")
    grigio = np.where(profondita > 0, 255 - np.clip((profondita - 0.3) / 1.0 * 255, 0, 230), 0)
    Image.fromarray(grigio.astype(np.uint8)).save(USCITA / "2_head_profondita.png")
    Image.fromarray(classi_colore(colore)).save(USCITA / "3_head_classi.png")

    viste_polso = []

    def salva_vista(camera):
        if camera == "wrist":
            viste_polso.append(sim.color("wrist"))

    # la stessa ricognizione della soluzione, salvando le immagini del polso
    punti, colori = P.ricognizione(sim, braccio, dopo_ogni_vista=salva_vista)
    for i, immagine in enumerate(viste_polso, start=1):
        Image.fromarray(immagine).save(USCITA / f"{3 + i}_polso_vista{i}.png")

    z_tavolo = P.stima_altezza_tavolo(punti, colori)
    from picker.modelli import Scena
    scena_vista = Scena(z_tavolo=z_tavolo, oggetti=P.trova_oggetti(punti, colori, z_tavolo),
                        contenitore=P.trova_contenitore(punti, colori, z_tavolo))
    vista_dall_alto(punti, colori, scena_vista, scena_vera).save(USCITA / "6_vista_dall_alto.png")

    print(f"\nscena {scena_vera['id']}: tavolo a z = {z_tavolo:.3f} m (vero {scena_vera['table_z']:.3f})")
    for o in scena_vista.oggetti:
        print(f"  oggetto in ({o.centro[0]:.3f}, {o.centro[1]:.3f}), alto {o.altezza * 100:.1f} cm, "
              f"dita a {np.degrees(o.angolo_dita):.0f}°, {o.n_punti} punti")
    print(f"immagini salvate in {USCITA}")


if __name__ == "__main__":
    main()
