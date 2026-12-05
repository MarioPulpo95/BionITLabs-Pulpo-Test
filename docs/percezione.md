# Percezione

Note sul modulo `picker/percezione.py`: come si passa dalle immagini delle camere a "dove sono il tavolo, gli oggetti
e il contenitore". È visione artificiale classica, senza OpenCV: solo numpy e qualche funzione di scipy. I numeri
vengono dalle scene del livello 1.

## Le due camere

Il robot ha due RealSense D435, ognuna con un flusso di profondità e uno a colori: nel simulatore sono 4 immagini,
`sim.depth("head")`, `sim.color("head")`, `sim.depth("wrist")`, `sim.color("wrist")`. Le posizioni vengono da
`env/cameras.json`.

**Camera head, fissa.** Nel frame della base sta in (0, 0.25, 0.60): 25 cm a sinistra della base e 60 cm sopra.
Guarda il punto (0.26, −0.02, 0) del tavolo, a 0.71 m: è inclinata di **58° verso il basso** e girata di **46° verso
destra** rispetto all'asse x. Vede il tavolo dall'alto a sinistra, quasi tutto: è la vista principale. Il braccio però
le passa sempre davanti, perché la camera sta sopra la base.

**Camera del polso, mobile.** È montata su link6, l'ultimo segmento prima della pinza, in (0.075, 0, 0.025): 7.5 cm di
lato rispetto all'asse della pinza. Guarda in avanti, quasi parallela alle dita, ma inclinata di **10° verso l'asse**:
il suo asse ottico incrocia quello della pinza a 0.45 m da link6. Ne seguono tre cose:

- nell'immagine del polso le dita compaiono in basso;
- quello che vede dipende da come è girato il polso: con la pinza ruotata di 180° la camera finisce dall'altra parte.
  Per questo le pose di ricognizione sono angoli dei giunti fissi;
- se il braccio è inclinato la camera guarda altrove: per riguardare un oggetto da vicino si punta la camera, non la
  pinza (vedi `docs/presa.md`).

## La depth camera

Una camera normale dà per ogni pixel un colore; una depth camera dà per ogni pixel una **distanza**. La RealSense
D435 la misura come i nostri occhi: ha due obiettivi a 5 cm l'uno dall'altro, e tra le due immagini un oggetto vicino
si sposta più di uno lontano. Ne seguono due cose che il codice deve gestire:

- la misura è **rumorosa**, qualche millimetro, e peggiora con la distanza → uso percentili e mediane, non min/max;
- sui **bordi** degli oggetti a volte manca → nel simulatore quei pixel valgono `0`, e li scarto.

**Quanto è precisa.** L'errore cresce con il quadrato della distanza (σ ≈ z² / (f · b) · 0.08, con b = 5 cm tra i
due obiettivi):

| distanza   | 0.2 m   | 0.3 m   | 0.5 m  | 0.7 m  | 1.0 m  |
|------------|---------|---------|--------|--------|--------|
| rumore σ   | 0.15 mm | 0.33 mm | 0.9 mm | 1.8 mm | 3.7 mm |

**Sotto 0.195 m la profondità manca**: la camera è troppo vicina. Per questo la camera del polso non può guardare
l'oggetto mentre le dita lo prendono, ma solo da più in alto.

Ogni camera ha due flussi da 848×480 pixel con lo stesso centro ottico ma un campo visivo diverso:

| flusso      | campo visivo verticale | focale f (pixel) | centro (cx, cy) |
|-------------|------------------------|------------------|-----------------|
| profondità  | 58°                    | 433              | (423.5, 239.5)  |
| colore      | 42°                    | 625              | (423.5, 239.5)  |

Il colore vede quindi **meno** della profondità: questo crea la "zona cieca" descritta più sotto.

## Dal pixel al punto 3D: il modello pinhole

Ogni pixel corrisponde a un raggio che parte dalla camera; la profondità `d` dice a che distanza lungo il raggio sta
la superficie. Nel frame ottico della camera (x a destra, y in giù, z in avanti):

```
x = (u - cx) / f · d
y = (v - cy) / f · d
z = d
```

`u` è la colonna del pixel, `v` la riga. Esempio: il pixel (u = 600, v = 300) con d = 0.80 m dà

```
x = (600 - 423.5) / 433 · 0.80 = 0.326 m     a destra del centro
y = (300 - 239.5) / 433 · 0.80 = 0.112 m     sotto il centro
z = 0.80 m                                    davanti
```

Un pixel al centro dell'immagine dà x = y = 0: il punto è dritto davanti alla camera. Lo spostamento laterale cresce
con `d`: è la prospettiva.

Poi il punto passa nel frame della base del robot con la posa della camera: `punto = R · punto_camera + posizione`,
come per la cinematica. MuJoCo descrive la camera con y in su e z all'indietro: rispetto al frame ottico sono le
colonne 1 e 2 di `R` cambiate di segno.

**Abbinare colore e profondità.** Le due immagini hanno lo stesso centro ottico e cambia solo la focale, quindi lo
stesso raggio cade nel pixel a colori

```
u_col = cx + (u - cx) · f_col / f_prof          (lo stesso per v)
```

Così ogni punto 3D ha anche il suo colore. I pixel di profondità fuori dall'immagine a colori li scarto.

## Il colore in HSV

RGB è scomodo per dire "è un colore acceso?". HSV separa:

- **tinta H**: quale colore, un angolo 0–360° (rosso 0°, verde 120°, blu 240°)
- **saturazione S**: quanto è acceso, da 0 (grigio) a 1 (colore pieno)

Con `S = (max - min) / max` sui tre canali RGB, i colori della scena danno:

| cosa                  | RGB              | S    | H    |
|-----------------------|------------------|------|------|
| tavolo                | (0.80, 0.75, 0.70) | 0.13 | —    |
| robot, nastro, ombre  | grigi            | ~0   | —    |
| contenitore           | (0.25, 0.35, 0.60) | 0.58 | 223° |
| oggetto rosso         | (0.80, 0.20, 0.20) | 0.75 | 0°   |
| oggetto arancione     | (0.90, 0.50, 0.20) | 0.78 | 26°  |
| oggetto giallo        | (0.90, 0.70, 0.10) | 0.89 | 45°  |
| oggetto verde         | (0.20, 0.60, 0.30) | 0.67 | 135° |
| oggetto azzurro       | (0.10, 0.60, 0.70) | 0.86 | 190° |
| oggetto viola         | (0.50, 0.30, 0.70) | 0.57 | 270° |

Da qui le due soglie del codice:

- `S < 0.35` → tavolo, robot, ombre: si scartano. **Il robot si elimina senza sapere dove sia.**
- tinta tra 200° e 250° → contenitore; il resto saturo → oggetti

L'azzurro (190°) è il colore più vicino al blu del contenitore: 10° di margine.

## Il tavolo: un istogramma

Prendo le altezze dei punti poco saturi e le conto a classi di 2 mm. Il tavolo è la superficie più estesa, quindi la
classe più numerosa è la sua altezza; la rifinisco con la mediana dei punti entro 4 mm. È una votazione: vince il
valore più frequente, e oggetti o rumore non la spostano.

Errore sulle 10 scene: ~0 mm (il tavolo cambia di ±30 mm tra le scene).

## Separare gli oggetti: componenti connesse

Prendo i punti saturi, non blu, più alti di 6 mm rispetto al tavolo, e li guardo **dall'alto** su una griglia di
celle da 4 mm: una cella è "piena" se contiene almeno un punto. `ndimage.label` raggruppa le celle piene che si
toccano (anche in diagonale): ogni gruppo è un oggetto. È lo stesso principio del "secchiello" di Paint.

Funziona perché ogni punto della superficie di un oggetto cade dentro la sua impronta sul tavolo: guardati dall'alto,
due oggetti distanti più di ~1 cm restano separati. Prima di raggruppare, una chiusura morfologica
(`binary_closing`) riempie i buchi lasciati dal rumore. I gruppi con meno di 60 punti sono scartati come rumore.

## Il centro: solo la cima

La camera head vede la cima e il fianco rivolto verso di lei: la media di tutti i punti sarebbe spostata verso la
camera. La cima invece è centrata sull'asse dell'oggetto (tappo della bottiglia, faccia superiore del blocco, calotta
della palla, bordo della tazza), quindi:

```
z_cima = 98° percentile delle altezze      (non il massimo: un punto rumoroso lo sposterebbe)
centro = media (x, y) dei punti con z > z_cima - 1 cm
altezza oggetto = z_cima - z_tavolo
```

## La direzione delle dita: PCA

Per un blocco le dita vanno chiuse sul lato corto. La PCA trova gli assi principali dei punti della cima: si calcola
la matrice di covarianza 2×2 delle loro coordinate (x, y) e i suoi autovettori. L'autovettore con l'autovalore più
piccolo è la direzione in cui i punti sono meno sparsi, cioè il **lato corto**: è la direzione in cui chiudere le
dita. Per oggetti rotondi la direzione è indifferente, e la PCA ne restituisce una qualsiasi.

## Il contenitore: il rettangolo di area minima

Il contenitore è un quadrato. Ruoto i punti blu (visti dall'alto) di 0°, 1°, …, 89° e ogni volta misuro il
rettangolo che li contiene, con i percentili 1 e 99 invece di min e max per ignorare i punti rumorosi. Quando il
quadrato è allineato agli assi il rettangolo è il più piccolo: da lì leggo angolo, centro e lato. Basta cercare fino a
90° perché un quadrato è uguale ogni 90°. L'altezza delle pareti è il 98° percentile delle quote dei punti blu.

## Due problemi trovati con il test, e la ricognizione

La prima versione usava solo la camera head e su 10 scene trovava 38 oggetti su 40; in una scena sbagliava il
vassoio di 69 mm. Le cause erano due.

**Zona cieca della camera a colori.** Calcolando dove cadono sul tavolo gli angoli delle immagini, il bordo inferiore
della profondità va da (−0.35, −0.13) a (0.39, 0.58), quello del colore da (−0.20, −0.10) a (0.36, 0.43). Nella
fascia vicina alla camera head (y > ~0.3) c'è profondità ma non colore, e proprio lì stavano gli oggetti e il vassoio
mancanti.

**Il braccio copre il tavolo.** In posa iniziale la pinza nasconde alla camera head la cima di una bottiglia: il suo
centro risultava sbagliato di 20 mm. Non si può "parcheggiare" il braccio fuori dalla vista: la camera head sta
sopra la base, e la parte alta del braccio le passa sempre davanti.

**Soluzione: la ricognizione.** Alla camera head aggiungo due viste della camera del polso e sommo le nuvole di
punti. Il robot è grigio e viene scartato in ogni vista, quindi unire le viste non crea confusione.

| vista               | impronta della camera a colori sul tavolo | a cosa serve                              |
|---------------------|-------------------------------------------|-------------------------------------------|
| head, posa iniziale | quasi tutto il tavolo                     | la vista principale                       |
| polso, vista 1      | x 0.01…0.68, y 0.24…0.65                  | la zona cieca vicino alla camera head     |
| polso, vista 2      | x 0.17…0.74, y −0.38…−0.03                | davanti a destra, coperta dal braccio     |

Le pose del polso sono angoli dei giunti fissi, non punti per la IK: la camera del polso è montata di lato e guarda in
avanti, quindi la sua impronta è spostata di ~15 cm rispetto alla pinza e dipende da come è girato il polso, mentre la
IK tratta le due rotazioni della pinza come uguali. La ricognizione costa circa 3 s di tempo simulato.

## Risultati

![Scena 0 vista dall'alto: punti delle camere, oggetti e contenitore trovati, posizioni vere](img/percezione_dall_alto.png)

L'immagine si rigenera con `python tools/mostra_percezione.py 1 0` (file `out/6_vista_dall_alto.png`).

`tests/test_percezione.py` confronta con la verità scritta nei file delle scene, usata solo nel test.

| misura                        | risultato sulle 10 scene del livello 1 |
|-------------------------------|----------------------------------------|
| oggetti trovati               | 40 / 40                                |
| errore sul centro             | medio 4.4 mm, massimo 13 mm            |
| errore sull'altezza           | 0–3 mm                                 |
| altezza del tavolo            | ~0 mm                                  |
| centro del vassoio            | 1–10 mm                                |
| angolo del vassoio            | < 1°, un caso 7.6°                     |

Per prendere gli oggetti basta: le dita si aprono a 70 mm e al livello 1 gli oggetti sono larghi al massimo ~56 mm.
Gli errori più grandi si correggono comunque riguardando l'oggetto da vicino con la camera del polso (`docs/presa.md`).

## Limiti

- **Dipende dai colori.** Funziona perché gli oggetti sono colorati e il resto è grigio o beige. Un oggetto grigio
  verrebbe scartato, uno blu scambiato per il contenitore. In un caso reale segmenterei con la geometria (tutto ciò
  che sporge dal piano del tavolo) o con un modello appreso.
- **Oggetti a contatto** finiscono nello stesso gruppo. Si potrebbero separare anche per tinta.
- **Le pose di ricognizione** sono calibrate su questo banco: se cambiassero le camere andrebbero ricalcolate.
- **Il centro dalla cima** è meno preciso per gli oggetti di cui la camera vede male la cima: da qui vengono gli
  errori più grandi (10–13 mm). Per questo, prima della presa, l'oggetto si ricontrolla da vicino con la camera del
  polso.

## Parole chiave per approfondire

pinhole camera model e matrice degli intrinseci (K); stereo depth; spazio colore HSV; connected components labeling;
operazioni morfologiche (closing); PCA; minimum area bounding rectangle.
