# Livello 3: gli oggetti sul nastro

Note su `picker/nastro.py` e su cosa è cambiato in `percezione.py`, `robot.py` e `presa.py` per il livello 3, e su
come ci sono arrivato. La posa nel vassoio è quella dei livelli 1 e 2 (vedi `docs/presa.md` e `docs/livello2.md`):
cambia **come si prende** un oggetto che si muove.
I numeri vengono dalle 10 scene del livello 3 (`python tools/valuta.py 3`).

## Cosa cambia rispetto ai livelli 1 e 2

|                     | livelli 1 e 2                  | livello 3                                         |
|---------------------|--------------------------------|---------------------------------------------------|
| oggetti             | fermi sul tavolo, visti subito | arrivano sul nastro a intervalli irregolari       |
| nastro              | —                              | lungo y verso −y, a x ≈ 0.35 m, alto 3 cm, largo 15 cm |
| velocità del nastro | —                              | 23–74 mm/s, costante nella scena                  |
| contenitore         | vassoio o scatola              | vassoio da 26 cm, fermo, dietro al nastro         |
| fine della scena    | quando non resta niente fuori  | a 150 s: non si sa quanti oggetti arriveranno     |

Un oggetto che arriva in fondo al nastro (y = −0.72 m) è perso. Nelle scene di esempio il primo oggetto arriva
davanti al robot dopo 4–8 s: alla prima osservazione, spesso, sul nastro non si vede niente.

## Riconoscere il nastro

`trova_nastro(punti, colori, z_tavolo)` in `percezione.py` cerca i punti **scuri e poco saturi** (il nastro è grigio
quasi nero) tra **1.5 e 6 cm sopra il tavolo**. Il centro lungo x è la classe più piena dell'istogramma in x; si
accetta solo se i punti vicini formano una **striscia lunga almeno 40 cm** lungo y, così una macchia scura non basta.

| scene                | nastro trovato | x misurato vs vero | larghezza     | quota     |
|----------------------|----------------|--------------------|---------------|-----------|
| livelli 1 e 2 (20)   | in nessuna     | —                  | —             | —         |
| livello 3 (10)       | in tutte       | 7–19 mm più vicino alla base | 134–156 mm | 30 mm |

L'errore su x non conta: la x di ogni oggetto si misura direttamente. Il nastro serve a sapere che c'è, e a quale
quota sta la sua superficie: l'altezza di un oggetto sul nastro si misura da lì, non dal tavolo.

Se c'è il nastro, `Compito.esegui` passa a `esegui_sul_nastro`; altrimenti il codice dei livelli 1 e 2 non cambia.

## Il ciclo sul nastro

```
ripeti fino a fine tempo:
    torna in posa iniziale        da qui la camera head vede il nastro senza il braccio davanti
    segui il prossimo oggetto     un'immagine ogni 0.2 s, 5 di fila dello stesso oggetto (~0.8 s)
    velocità del nastro           pendenza della retta y(t) dei centri visti, mediana su tutti gli oggetti
    vai al punto di aggancio      dove sarà l'oggetto tra ~2 s, 6 cm sopra la sua cima, dita già girate
    aspetta che arrivi sotto
    scendi e chiudi seguendo il nastro     0.6 s di discesa + 0.6 s di chiusura
    sali e posa nel vassoio       come ai livelli 1 e 2
```

**La velocità del nastro.** Per ogni oggetto seguito si calcola la pendenza della retta y(t) dei suoi centri; la
velocità usata è la mediana di tutte le misure fatte fino a quel momento, così una misura rumorosa non sposta la stima.

**Seguire il nastro durante la presa.** La pinza impiega ~0.6 s a chiudersi: se restasse ferma, nel frattempo il
nastro più veloce porterebbe via l'oggetto di 4.4 cm. `Braccio.segui(traiettoria, durata, angolo_dita, chiudi_dopo)`
in `robot.py` fa una IK ogni 20 ms su un punto che si muove, come `linea_retta` ma con un obiettivo che cambia nel
tempo, e chiude la pinza mentre il braccio continua a seguire. Vista dall'oggetto, la pinza scende dritta come su un
oggetto fermo. Nel momento dell'aggancio l'errore tra pinza e oggetto, misurato contro le posizioni vere, è **entro
4 mm**.

Il grafico mostra la prima presa della scena 0, registrata con `tools/grafico_inseguimento.py`. In alto la y: la
pinza va al punto di aggancio e si ferma; l'oggetto arriva, e da lì le due curve restano sovrapposte per tutta la
discesa e la chiusura (scarto medio 2.7 mm, massimo 4.6 mm). In basso le quote: la pinza scende fino alla quota di
presa, le dita si chiudono da 70 a 27 mm, cioè sull'oggetto, e nella salita la base dell'oggetto lascia il nastro
(30 mm) e sale insieme alla pinza.

![Prima presa nella scena 0: y e quote della pinza e dell'oggetto, apertura delle dita](img/l3_inseguimento.png)

**Perché dall'alto.** L'alternativa più semplice era aspettare con le dita aperte di traverso sul nastro e lasciarci
entrare l'oggetto. Ma le dita aperte sono larghe 70 mm e alcuni blocchi fino a 67 mm: girati, non passano. Scendendo
dall'alto le dita si girano sul lato corto dell'oggetto, come ai livelli 1 e 2.

**Quali oggetti.** Si segue il prossimo oggetto in arrivo tra quelli che si fa ancora in tempo a prendere:

- lo si misura solo sotto y = 0.30 m, dove la camera head lo vede per intero;
- lo si segue solo sopra y = −0.12 m: il limite di aggancio, −0.32 m, più i 2 s che servono al braccio per arrivare,
  calcolati con il nastro più veloce previsto (10 cm/s);
- il punto di aggancio è dove l'oggetto sarà tra 2 s, ma non oltre y = +0.25 m: se l'oggetto è ancora lontano, il
  braccio lo aspetta lì. Se il punto cade sotto −0.32 m, l'oggetto si lascia passare.

## Come ci sono arrivato

Ogni passo è un commit sul branch `features/livello3`.

| versione | livello 3 (`valuta.py`)                     |
|----------|---------------------------------------------|
| partenza: codice dei livelli 1 e 2 | 0 / 16 (scene 0–3) |
| passo 1  | 0 / 5 sulla scena 0                         |
| passo 2  | 35 / 46                                     |
| passo 3  | 45 / 46                                     |
| passo 4  | **46 / 46**                                 |

I livelli 1 e 2 sono rimasti 40/40 e 36/36.

**Partenza: il tavolo sembra vuoto.** Alla prima osservazione nessun oggetto è ancora nell'immagine. Sulla scena 0
la soluzione dice `nessun oggetto da prendere` e si ferma dopo 3 s. Sulle scene 1–3, dove un oggetto è già visibile,
il braccio va dove l'oggetto **era**: nei ~10 s della presa il nastro l'ha portato via, e le dita si chiudono a vuoto.

**Passo 1: nastro e inseguimento, ma prese a vuoto.** Con il ciclo nuovo il braccio aspetta, segue e prova a prendere,
ma sulla scena 0 tutte le prese vanno a vuoto. Il log dice `nastro a 45 mm/s`, mentre il nastro va a 58. Il primo
oggetto veniva seguito appena entrava nell'immagine (y ≈ 0.37 m): di un oggetto che entra se ne vede solo una parte,
sempre di più, e il suo centro sembra avanzare più piano. Anche le altezze erano sbagliate: una bottiglia di 126 mm
risultava di 96.

**Passo 2: solo oggetti visti per intero.** Seguendo gli oggetti solo sotto y = 0.30 m la velocità diventa esatta
(58 mm/s) e tutte le prese riescono: 35/46. Ma `controlla_pose.py 3 0` mostra che dopo la posa 2 la bottiglia è
coricata fuori dal vassoio e la tazza ha la base a 40 mm, cioè appoggiata su un altro oggetto. Al rilascio la
bottiglia era nello stesso punto del blocco posato prima, a 65 mm di quota: il posto veniva scelto sopra di lui.

**Passo 3: la camera head vede solo metà del vassoio.** Il posto si sceglie dagli oggetti visti dentro il
contenitore. Dalla posa iniziale, però, il vassoio del livello 3 cade sul bordo dell'immagine: la metà dove finiscono
gli oggetti non si vede, e per la soluzione il vassoio era sempre vuoto. Ora `posa` restituisce il posto scelto e la
soluzione ricorda dove ha posato ogni oggetto: il vassoio è fermo. Ogni oggetto va in un angolo diverso: 45/46.

![La camera head dalla posa iniziale: il vassoio è tagliato dal bordo destro dell'immagine](img/l3_vassoio_dalla_head.png)

**Passo 4: l'oggetto passato durante la posa.** Manca un oggetto nella scena 3, il nastro più veloce (74 mm/s): il
log mostra due tentativi su tre oggetti. Il secondo oggetto passava davanti al robot mentre il braccio posava il
primo; quando il braccio tornava libero era già sotto y = 0, il limite oltre cui la soluzione non seguiva più un
oggetto (`Y_AGGANCIO_MIN = −0.20`, più 2 s a 10 cm/s). Con l'aggancio fino a y = −0.32 m viene preso a y = −0.16: 46/46.

## Risultati

| misura                                | livello 3, 10 scene                         |
|---------------------------------------|---------------------------------------------|
| oggetti nel contenitore               | 46 / 46                                     |
| sulla VM della parte 1 (Linux, EGL)   | 46 / 46 (livello 1 40 / 40, livello 2 36 / 36) |
| errore all'aggancio                   | entro 4 mm                                  |
| tempo simulato per scena              | 150 s: la soluzione aspetta altri oggetti fino alla fine |
| tempo reale per scena                 | ~90–105 s (Windows), ~100–130 s (VM)        |

## Limiti noti

- **Il ritmo.** Un ciclo presa + posa dura ~12–14 s. Due oggetti vicini su un nastro veloce: il secondo può passare
  oltre y = −0.32 mentre il braccio posa il primo.
- **Si guarda solo dalla posa iniziale.** Durante la posa nessuno guarda il nastro: un oggetto può passare senza
  essere mai visto per intero e misurato.
- **Soglie legate alla cella.** La zona di aggancio e il bordo y = 0.30 m sono misurati per questa camera head e
  questo nastro, sempre lungo y nelle scene di esempio.
- **La memoria dei posti** non si accorge se un oggetto posato cade o viene spostato.
- **Fine della scena.** La soluzione non sa quanti oggetti arriveranno, e aspetta fino a 150 s.

## Strumenti

| comando                                    | cosa fa                                                        |
|--------------------------------------------|----------------------------------------------------------------|
| `python tools/valuta.py 3`                 | esegue tutte le scene del livello 3 e conta gli oggetti dentro |
| `python tools/valuta.py 3 3 3`             | solo la scena 3                                                |
| `python tools/controlla_pose.py 3 0`       | dopo ogni posa, dove sono davvero gli oggetti (scena 0)        |
| `python tools/guarda_soluzione.py 3 3 1`   | scena 3 in una finestra MuJoCo, a velocità normale             |
