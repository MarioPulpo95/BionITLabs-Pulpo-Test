# Cinematica del braccio

Note sul modulo `picker/robot.py`: come si calcola la posizione della pinza e come si trovano gli angoli dei giunti
che la portano su un punto dato. I numeri vengono dalla scena 0 del livello 1.

## Cinematica diretta

Dati i 6 angoli dei giunti, MuJoCo calcola posizione e rotazione di ogni corpo (`mj_kinematics`). Il calcolo avviene
su una copia privata dei dati (`MjData`), così la simulazione vera non viene toccata.

La rotazione di link6 è una matrice `R` 3×3: **ogni colonna è un asse della pinza nelle coordinate del mondo**.

- colonna z, `R[:, 2]`: dove punta la pinza
- colonna y, `R[:, 1]`: la direzione in cui si chiudono le dita

Posa iniziale del robot, angoli dei giunti `[0, 1.2, -1.3, 0, 1.0, 0]`:

```
R = [[-0.73  0.00  0.69]
     [ 0.00  1.00  0.00]
     [-0.69  0.00 -0.73]]
```

L'asse z è (0.69, 0, −0.73): la pinza punta in avanti e in giù, inclinata di circa 45°. L'asse y è (0, 1, 0): le dita
si chiudono lungo y.

Il punto di presa è il centro dei polpastrelli, sull'asse z, a 0.112 m da link6:

```
punto = posizione_link6 + R[:, 2] · 0.112
```

I polpastrelli vanno da 0.075 a 0.135 m da link6: lo si ricava proiettando sull'asse z le geometrie di collisione
delle dita.

## Cinematica inversa come ottimizzazione

Non c'è una formula diretta che dalla posizione voluta della pinza dia gli angoli dei giunti. La IK cerca quindi gli
angoli che rendono minimo un costo:

```
costo = (errore di posizione in mm)²
      + PESO_VERTICALE · (1 + R[2,2])
      + PESO_DITA  · (1 − (asse_y · direzione_dita)²)
```

**Posizione.** In millimetri e al quadrato: è il termine che pesa di più.

**Verticalità.** `R[2,2]` è la componente verticale dell'asse della pinza:

| pinza          | asse z     | R[2,2] | 1 + R[2,2] |
|----------------|------------|--------|------------|
| dritta in giù  | (0, 0, −1) | −1     | 0          |
| orizzontale    | (1, 0, 0)  | 0      | 1          |
| verso l'alto   | (0, 0, 1)  | +1     | 2          |

Per inclinazioni piccole vale circa θ²/2: 10° danno 0.015, cioè 0.3 con il peso 20 (`PESO_VERTICALE`).

**Direzione delle dita.** Il prodotto scalare `asse_y · direzione_dita` è il coseno dell'angolo tra le due direzioni.
Elevato al quadrato, fa contare come allineate anche le dita girate di 180° (coseno −1): le due dita sono uguali, e la
presa è la stessa. Il peso è 5 (`PESO_DITA`): la direzione delle dita conta meno della verticalità.

**Pesi.** 10° di inclinazione costano ~0.3, meno di 1 mm di errore: l'ottimizzatore non sposta la pinza per
raddrizzarla, la raddrizza solo con i movimenti che lasciano fermo il punto. Con peso 0 la pinza arriverebbe in
posizione ma storta; con un peso molto alto (per esempio 2000) comincerebbe a sbagliare la posizione pur di stare dritta.

**Solver.** `scipy.optimize.minimize` con L-BFGS-B: discesa del gradiente che stima la curvatura dagli ultimi passi e
rispetta i limiti dei giunti passati come `bounds`.

## Due esempi

Partenza dalla posa iniziale, dita richieste lungo y.

**Punto basso (0.30, 0, 0.05).** Alla partenza l'errore è 269 mm e il costo 72174 + 5.5 + 0.

```
angoli        [0, 1.79, -1.03, 0, 0.89, 0]
errore        0.00 mm
costo         0 + 0 + 0
asse z pinza  (0, 0, -1)    dritta in giù
asse y dita   (0, 1, 0)
```

**Punto alto (0.30, 0, 0.20).**

```
angoli        [-0.01, 1.48, -1.27, 0, 1.22, -0.01]
errore        0.01 mm
costo         0 + 0.497 + 0
asse z pinza  (0.22, 0, -0.975)    inclinata di 12.8°
```

Il quinto angolo è 1.22 rad, il limite di joint5 (il polso). A 20 cm di altezza il polso non si piega abbastanza per
puntare dritto in giù: la posizione resta esatta e l'inclinazione è la minima possibile.

## Raggiungibilità

Dove arriva il braccio, e quanto deve inclinare la pinza per arrivarci. Su una griglia di punti sopra il tavolo
ho lanciato la IK con la pinza richiesta verticale, a due quote: z = 0.05 m, la quota di una presa sul tavolo, e
z = 0.20 m, circa la quota di trasporto.

Come si leggono le mappe:

- **righe**: la x, cioè la distanza davanti alla base, da 0 a 0.50 m ogni 10 cm;
- **colonne**: la y, da −0.50 m (prima colonna) a +0.50 m (ultima) ogni 5 cm; la colonna centrale è y = 0, davanti
  alla base;
- **cifra**: l'inclinazione minima della pinza rispetto alla verticale, in decine di gradi: `0` = verticale (sotto
  i 10°), `1` = circa 10°, `2` = circa 20°, e così via;
- **`.`**: non raggiungibile, la IK non porta la pinza entro 1 mm dal punto.

```
z = 0.05 m                       z = 0.20 m
x0.00 0000000000.0000000000       x0.00 2211111......21111112
x0.10 000000000...000000000       x0.10 211111112343211111112
x0.20 100000000000000000001       x0.20 221111111111111111122
x0.30 110000000000000000011       x0.30 322211111111111112223
x0.40 321100000000000001123       x0.40 433222111111111222334
x0.50 543211100000001112345       x0.50 754433222222222333457
```

Cosa dicono:

- **A 5 cm la pinza sta verticale quasi ovunque.** Si inclina solo agli angoli lontani (x = 0.50 m, y = ±0.50 m),
  fino a 50°. Per questo la presa dall'alto, con la pinza verticale, si può usare quasi ovunque sul tavolo.
- **A 20 cm la pinza non riesce più a stare dritta: 10–20° quasi ovunque.** È il limite di joint5 visto nel punto
  alto qui sopra. Per questo durante il trasporto la pinza è un po' inclinata: non è un errore.
- **I `.` al centro della prima riga sono la base del robot**: punti sopra la base o troppo vicini, che il braccio
  non raggiunge ripiegandosi su sé stesso.

Le mappe mostrano l'inclinazione minima senza filtri. Nell'uso, `ik_dall_alto` scarta le soluzioni sopra 40°
(paragrafo seguente): le celle da `4` in su valgono come non raggiungibili per una presa.

## Due partenze

L'ottimizzatore scende nel minimo più vicino alla partenza, e i minimi possono essere più di uno (gomito in alto o in
basso, base girata). `ik_dall_alto` prova quindi due partenze, gli angoli attuali e una posa con la base girata verso
il punto, e tiene la soluzione meno inclinata, scartando quelle sopra 40° (`INCLINAZIONE_MAX`).
