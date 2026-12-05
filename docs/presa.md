# Presa e posa

Note sul modulo `picker/presa.py`: come, a partire da quello che vedono le camere, il braccio prende un oggetto alla
volta e lo posa nel contenitore. Usa `picker/percezione.py` per vedere e `picker/robot.py` per muoversi; qui si decide
solo **cosa fare e in che ordine**. I numeri vengono dalle 10 scene del livello 1 (`python tools/valuta.py 1`).

## Il ciclo

```
ripeti:
    torna in posa iniziale       da qui la camera head vede tutto il tavolo
    osserva la scena             ricognizione: camera head + 2 viste della camera del polso (~3 s)
    oggetti fuori dal contenitore
    scegli il più vicino alla base
    riguardalo da vicino         camera del polso, da 28 cm
    prendilo                     sopra -> giù in linea retta -> chiudi -> controlla -> su
    posalo                       sopra il contenitore -> giù -> apri -> su
fine quando non resta niente fuori dal contenitore
```

Dopo ogni oggetto la scena si **riosserva da capo**. Costa ~3 s a giro, ma se un oggetto è stato urtato o spostato, o
è caduto fuori dal vassoio, al giro dopo si usa la sua posizione nuova: il ciclo si chiude sulla percezione, non su un
piano fatto all'inizio.

Prima di ogni osservazione il braccio torna nella **posa iniziale**: è la condizione in cui la percezione è stata
testata (40/40). Dopo una posa il braccio è sopra il contenitore e copre alla camera head una parte del tavolo (vedi
"Come ci sono arrivato", v2 → v3).

Gli oggetti già nel vassoio si riconoscono perché il loro centro cade dentro il quadrato del contenitore: si porta il
punto nel riferimento del contenitore (si sottrae il centro e si ruota di −θ) e si controlla `|x|, |y| < lato/2`.

Si sceglie l'oggetto **più vicino alla base**: così il braccio non si allunga sopra gli altri per raggiungerne uno
lontano.

## Le quote

Le dita sono lunghe: dal centro dei polpastrelli (il "punto di presa", che è quello portato sull'oggetto) alle punte ci
sono 135 − 112 = **23 mm**.

Quote sopra il tavolo; nell'esempio una bottiglia di 13 cm, con una bottiglia di 15 cm ancora sul tavolo.

| fase            | quota del punto di presa                                     | esempio  |
|-----------------|--------------------------------------------------------------|----------|
| presa           | metà oggetto, con due minimi (sotto)                         | 8.3 cm   |
| sopra l'oggetto | cima + 6 cm                                                  | 19 cm    |
| trasporto       | fondo dell'oggetto 3 cm sopra l'oggetto più alto (sotto)     | 26.3 cm  |
| rilascio        | fondo dell'oggetto 15 mm sopra il fondo del contenitore      | 10.3 cm  |

- **Presa a metà oggetto**: è la presa più stabile, con due minimi.
  - Le punte restano 4 mm sopra il tavolo: il punto di presa sta almeno a 23 + 4 = **27 mm**. Per una palla di 5 cm la
    metà sarebbe 2.5 cm: si stringe a 2.7 cm.
  - La cima resta 5 mm sotto il palmo, che è 52 mm sopra il punto di presa (livello 2): il punto di presa sta almeno
    47 mm sotto la cima. Per la bottiglia di 13 cm la metà sarebbe 6.5 cm, ma la cima toccherebbe il palmo: si stringe
    a 13 − 4.7 = **8.3 cm**.
- **Discesa in linea retta**: da 6 cm sopra la cima in giù il punto di presa scende in verticale (`linea_retta`, una
  IK ogni 20 ms), così le dita non urtano l'oggetto di lato. Gli spostamenti in alto invece sono nello spazio dei
  giunti (`vai_a`), più veloci ma senza traiettoria dritta.
- **Rilascio a 15 mm dal fondo**: l'oggetto cade di poco e non si ribalta, e un piccolo errore di quota non lo schiaccia
  contro il fondo. Il fondo del contenitore è a 5 mm (lo spessore), il fondo dell'oggetto va a 5 + 15 = 20 mm, il
  punto di presa 8.3 cm più su: 2 + 8.3 = 10.3 cm.
- **Posti nel contenitore**: al livello 1 erano 5 posti fissi, il centro e (±6.5, ±6.5) cm. Nella scatola del livello 2
  finivano sulle pareti: ora il posto si calcola da lato del contenitore e raggio degli oggetti, e la IK ci porta il
  fondo dell'oggetto invece del punto di presa (vedi `docs/livello2.md`).

### La quota di trasporto

Con l'oggetto in mano, il suo **fondo** deve passare sopra le pareti del contenitore e sopra l'oggetto più alto rimasto
sul tavolo, con 3 cm di margine:

```
quota = tavolo + max(20 cm,  quota di presa + oggetto più alto + 3 cm)
```

Esempio: bottiglia di 13 cm presa a 8.3 cm, sul tavolo una bottiglia di 15 cm → 8.3 + 15 + 3 = **26.3 cm**.

## Il controllo della presa

Dopo la chiusura si legge l'apertura delle dita (l'"encoder" della pinza, `joint7`): chiuse a vuoto arrivano a ~0,
su un oggetto si fermano alla sua larghezza (nei log tra 13 e 74 mm). Sotto 8 mm in tutto la presa è fallita. Il
controllo si rifà dopo la salita: se l'oggetto è scivolato, conta come fallita. Una presa fallita si riprova al giro
dopo, con una nuova osservazione; dopo 3 tentativi l'oggetto si lascia stare.

## Il controllo da vicino con la camera del polso

La ricognizione sbaglia il centro di qualche millimetro, fino a 10 mm. Con le dita aperte a 70 mm e oggetti larghi
fino a ~56 mm restano ~7 mm per lato: con un errore più grande un dito scende **dentro** una tazza, o urta l'oggetto e
lo spinge (vedi "Come ci sono arrivato").

Prima di scendere, quindi, la camera del polso riguarda l'oggetto dall'alto, dove vede tutta la cima. Due vincoli:

- la camera dev'essere a **più di 0.2 m** dalla cima: sotto, la D435 non misura la profondità. Uso 28 cm;
- la camera è montata **di lato** (7.5 cm dall'asse della pinza, inclinata di 10°). A quella quota il braccio è
  inclinato di 10–20° e, portando il punto di presa sopra l'oggetto, la camera guarda altrove: l'oggetto finisce sul
  bordo dell'immagine, tagliato.

Soluzione: alla IK si chiede di portare sulla cima dell'oggetto **il punto 28 cm davanti alla camera**, lungo il suo
asse ottico, invece del punto di presa. `Cinematica.punto_davanti_alla_camera(d)` lo calcola nel frame di link6 dalla
posa della camera nel modello; `ik` e `vai_a` accettano un punto qualsiasi solidale alla pinza. La camera guarda
l'oggetto in pieno qualunque sia l'inclinazione del braccio.

Sull'immagine del polso si rifà la stessa percezione (`trova_oggetti`) e si tiene l'oggetto più vicino alla stima,
entro 4 cm. Se non si vede niente, o se il punto non è raggiungibile (succede per gli oggetti più alti: la camera
dovrebbe stare a 28 cm sopra una cima di 17 cm), si usa la stima della ricognizione.

## Come ci sono arrivato

Il livello 1 è stato sviluppato in cinque versioni, una per commit. Ogni versione è stata misurata sulle 10 scene,
contando gli oggetti finiti nel contenitore e quante volte un oggetto si è **ribaltato** durante la scena (inclinato
di più di 30°). Il secondo numero serve perché un oggetto caduto spesso viene ripreso da terra e la scena finisce
completa lo stesso, ma per fortuna.

| versione | cosa aggiunge                                     | nel contenitore | ribaltati |
|----------|---------------------------------------------------|-----------------|-----------|
| v1       | prima versione completa: osserva, prendi, posa     | 37/40           | 9         |
| v2       | quota di trasporto dall'oggetto più alto          | 39/40           | 9         |
| v3       | ogni osservazione parte dalla posa iniziale       | 40/40           | 4         |
| v4       | controllo da vicino con la camera del polso       | 40/40           | 3         |
| v5       | la IK punta la camera, non la pinza               | 40/40           | 1         |

**v1 → v2: oggetti urtati durante il trasporto.** Scene 0, 2 e 6 con un oggetto in meno. Nei fotogrammi della
scena 0 la bottiglia gialla (13 cm, presa a 6.5 cm) viaggiava con il punto di presa a 20 cm, cioè con il fondo a
13.5 cm, e ha buttato giù la bottiglia azzurra alta 15 cm. Da qui la quota di trasporto calcolata dall'oggetto più
alto. Le scene 0 e 6 tornano complete, ma i ribaltamenti restano 9: la bottiglia azzurra cade ancora, e viene ripresa
da terra.

**v2 → v3: il braccio copre la camera head.** Stampando la quota di trasporto a ogni giro: nella prima osservazione la
bottiglia azzurra risultava alta 15.2 cm, nella seconda **12.0 cm**, e la quota scendeva da 24.6 a 21.4 cm. Nella
stessa osservazione una tazza **spariva del tutto**, e in una prova la soluzione si è fermata convinta di aver finito.
Dalla seconda osservazione in poi il braccio partiva da sopra il contenitore, dove aveva appena posato un oggetto, e
copriva alla camera head una parte del tavolo. Le viste del polso non arrivano in quella zona (la vista 2 parte da
x = 0.17). Riportare il braccio in posa iniziale prima di ogni osservazione rende ogni ricognizione uguale a quella
testata: 40/40, ribaltamenti da 9 a 4.

![Trasporto della bottiglia gialla nella scena 0: v1 a sinistra (urta la bottiglia azzurra), v3 a destra](img/trasporto_v1_v3.png)

**v3 → v4: il margine per le dita è stretto.** Con le dita aperte a 70 mm e oggetti larghi fino a ~56 mm restano
~7 mm per lato, e la ricognizione sbaglia il centro fino a 10 mm (il blocco della scena 2). Con la v2 era andata
peggio: nella scena 2 il centro di una tazza era sbagliato di 25 mm, perché il braccio copriva la camera head; il log
diceva `dita aperte di 97 mm`, più dell'apertura massima di 70, perché un dito era entrato nella tazza e la stringeva
per la parete, e al rilascio la tazza è rimasta infilata sul dito. Con la v3 nella stessa scena la palla viene
inclinata dalle dita che scendono. Da qui il controllo da vicino con la camera del polso: palla da 6 a 3 mm, blocco da
10 a 2 mm, nessun oggetto ribaltato nella scena 2.

**v4 → v5: la camera guarda storta.** La v4 però **peggiora le tazze**: da 6 a 10 mm e da 3 a 8 mm. L'immagine del
polso mostra il perché: la tazza è tagliata sul bordo dell'immagine. A quella quota il braccio è inclinato e la camera,
montata di lato, guarda più avanti; di una tazza tagliata si vede solo una parte del bordo, e la media dei punti è
spostata. Puntando la camera con la IK, tutti gli oggetti della scena 2 scendono tra 2 e 5 mm, e i ribaltamenti sulle
10 scene da 3 a 1.

![La camera del polso al controllo da vicino della tazza: v4 a sinistra, v5 a destra](img/polso_v4_v5.png)

Errore sul centro nella scena 2, misurato contro la posizione vera, con le versioni committate:

| oggetto                  | ricognizione | v4, da vicino | v5, da vicino |
|--------------------------|--------------|---------------|---------------|
| palla                    | 6 mm         | 3 mm          | 4 mm          |
| blocco                   | 10 mm        | 2 mm          | 3 mm          |
| tazza vicino alla base   | 6 mm         | 10 mm         | 5 mm          |
| tazza                    | 3 mm         | 8 mm          | 2 mm          |

## Risultati

| misura                        | livello 1, 10 scene               |
|-------------------------------|-----------------------------------|
| oggetti nel contenitore       | 40 / 40                           |
| oggetti ribaltati             | 1 (scena 6)                       |
| tempo simulato per scena      | 43–87 s (limite 150 s)            |
| tempo reale per scena         | ~12–25 s (Windows, rendering glfw) |

Sulla macchina della parte 1 (Linux, rendering EGL) la scena 1 dava 39/40. `tools/controlla_pose.py 1 1` ha mostrato
perché: la palla era nel vassoio ma, rotolando, si era girata di 136°, e l'origine del suo corpo (il punto più basso solo
finché non rotola) era finita a 51 mm di quota, sopra il bordo. `valuta.py` ora conta un oggetto dentro se il suo centro
di massa è nel quadrato e il suo **punto più basso** è sotto il bordo: con questa regola la VM dà 40/40. La soluzione
non è cambiata: è cambiato solo il modo di contare.

## Limiti noti

- **Conteggio dei tentativi**: la "chiave" di un oggetto è il suo centro arrotondato al centimetro. Se il centro
  stimato cambia attraversando un arrotondamento, il contatore riparte; nel caso peggiore si riprova lo stesso oggetto
  fino a fine tempo, senza danni agli altri.
- **La posa controlla la IK solo in parte**: se il fondo dell'oggetto non si può portare sul posto, si riprova con il
  punto di presa; se non è raggiungibile nemmeno quello, l'oggetto viene lasciato dov'è il braccio. Sulle scene di
  esempio non succede, e al giro dopo l'oggetto verrebbe comunque rivisto fuori e ripreso.
- **I vicini non sono considerati**: la direzione delle dita dipende solo dalla forma dell'oggetto. Due oggetti molto
  vicini potrebbero far urtare un dito contro quello accanto; si potrebbe scegliere, per gli oggetti rotondi, la
  direzione più lontana dai vicini.
- **Ricognizione a ogni giro**: 3 s per oggetto. Con 5 oggetti sono ~15 s su 150: va bene qui, ma si potrebbe
  riosservare solo la zona toccata.
- ~~Posti fissi nel contenitore~~: risolto al livello 2, il posto si calcola dalla misura del contenitore (vedi
  `docs/livello2.md`).

## Strumenti

| comando                                         | cosa fa                                                        |
|-------------------------------------------------|----------------------------------------------------------------|
| `python tools/valuta.py 1`                      | esegue tutte le scene e conta gli oggetti nel contenitore      |
| `python tools/valuta.py 1 2 2`                  | solo la scena 2                                                |
| `python tools/guarda_soluzione.py 1 2 2`        | scena 2 in una finestra MuJoCo, a velocità doppia              |
| `python tools/controlla_pose.py 1 1`            | dopo ogni posa, dove sono davvero gli oggetti (scena 1)        |

`tools/valuta.py` e `tools/controlla_pose.py` leggono le posizioni vere degli oggetti dalla simulazione, solo per
contarli e capire cosa è andato storto: non fanno parte della soluzione, che usa soltanto le camere.
