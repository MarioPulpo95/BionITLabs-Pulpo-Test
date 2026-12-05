# Cinematica del braccio

Note sul modulo `picker/robot.py`: come si calcola posizione della pinza e come si trovano gli angoli per portarla in posizione target. 
I numeri vengono dalla scena 0 del livello 1.

## Cinematica diretta

Dati i 6 angoli dei giunti, MuJoCo calcola posizione e rotazione di ogni corpo (`mj_kinematics`). 
Calcolo su una copia privata dei dati (`MjData`), così la simulazione vera non viene toccata.

La rotazione di link6 è una matrice `R` 3×3: **ogni colonna è un asse della pinza nelle coordinate del mondo**.

- colonna z, `R[:, 2]`: dove punta la pinza
- colonna y, `R[:, 1]`: la direzione in cui si chiudono le dita

Posa iniziale del robot, angoli dei giunti `[0, 1.2, -1.3, 0, 1.0, 0]`:

```
R = [[-0.73  0.00  0.69]
     [ 0.00  1.00  0.00]
     [-0.69  0.00 -0.73]]
```

L'asse z è (0.69, 0, −0.73), cioè la pinza punta avanti e in giù, inclinata di circa 45°.
L'asse y è (0, 1, 0), quindi le dita si chiudono lungo y.

Il punto di presa è il centro dei polpastrelli, sull'asse z a 0.112 m da link6:

```
punto = posizione_link6 + R[:, 2] · 0.112
```

I polpastrelli vanno da 0.075 a 0.135 m da link6; proiettando le geometrie di collisione delle dita sull'asse z.

## Cinematica inversa come ottimizzazione

Non esiste una formula diretta per passare dalla posizione target della pinza agli angoli dei giunti del braccio. 
La IK cerca quindi gli angoli che rendono minimo un costo:

```
costo = (errore di posizione in mm)²
      + PESO_VERTICALE · (1 + R[2,2])
      + PESO_DITA  · (1 − (asse_y · direzione_dita)²)
```

**Posizione.** In millimetri e al quadrato: È il termine che pesa di più.

**Verticalità.** `R[2,2]` è la componente verticale dell'asse della pinza:

| pinza          | asse z     | R[2,2] | 1 + R[2,2] |
|----------------|------------|--------|------------|
| dritta in giù  | (0, 0, −1) | −1     | 0          |
| orizzontale    | (1, 0, 0)  | 0      | 1          |
| verso l'alto   | (0, 0, 1)  | +1     | 2          |

Per inclinazioni piccole vale circa θ²/2: con 10° fa 0.015, quindi 0.3 dopo il peso 20.

**Dita della pinz.** Il prodotto scalare `asse_y · direzione_dita` è il coseno dell'angolo tra le due direzioni. Al quadrato,
dita girate di 180° (coseno −1) contano come allineate: le due dita sono uguali, quindi la presa è la stessa.

**Pesi.** 10° di inclinazione costano ~0.3, cioè meno di 1 mm di errore: l'ottimizzatore non sposta la pinza per
raddrizzarla, la raddrizza solo con i movimenti che lasciano il punto fermo. Con peso 0 la pinza arriverebbe in posizione storta;
con un peso molto alto (es. 2000) inizierebbe a sbagliare la posizione pur di stare dritta.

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

Il quinto angolo è 1.22 rad, il limite di joint5 (il polso). A 20 cm d'altezza il polso non si piega abbastanza per
puntare dritto in giù: la posizione resta esatta e l'inclinazione scende al minimo possibile.

## Raggiungibilità

Inclinazione minima (in decine di gradi) su una griglia del tavolo; `.` = non raggiungibile. 
Le righe sono x, da 0 a 0.50 m; le colonne y, da −0.50 a +0.50 m.

```
z = 0.05 m                       z = 0.20 m
x0.00 0000000000.0000000000       x0.00 2211111......21111112
x0.10 000000000...000000000       x0.10 211111112343211111112
x0.20 100000000000000000001       x0.20 221111111111111111122
x0.30 110000000000000000011       x0.30 322211111111111112223
x0.40 321100000000000001123       x0.40 433222111111111222334
x0.50 543211100000001112345       x0.50 754433222222222333457
```

Vicino al tavolo la pinza sta verticale quasi ovunque; a 20 cm si inclina di 10–20°. Il buco al centro è la base del
robot.

## Due partenze

L'ottimizzatore scende nel minimo più vicino alla partenza, e possono esserci più minimi (gomito in alto o in basso,
base girata). `ik_dall_alto` prova quindi due partenze, gli angoli attuali e una posa con la base girata verso il
punto, e tiene la soluzione meno inclinata, scartando quelle sopra 40°.

## Prima versione

La prima IK era differenziale: passi `Δq = Jᵀ(JJᵀ + λI)⁻¹e`, con la posizione come compito principale e la
verticalità risolta nello spazio nullo (`N = I − J⁺J`). Dava gli stessi risultati, ma serviva anche una gestione a
mano dei limiti dei giunti: joint5 si bloccava al limite. L'ottimizzazione vincolata è più corta e i limiti li gestisce
il solver; costa ~40 ms per IK invece di ~16 ms, tempo di calcolo e non simulato.
