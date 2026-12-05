# Pick and place con la PiPER: relazione

**Summary: tutti e tre i livelli sono completi.** Sulle scene di esempio la soluzione mette nel
contenitore 40/40 oggetti al livello 1, 36/36 al livello 2 e 46/46 al livello 3, con lo stesso `run(sim)`, in locale
e sulla VM (Linux, rendering EGL). Il comando unico è `./run.sh`; i dettagli, con le misure di ogni step, sono
in `docs/`.

## Approccio

- **Kinematics** (`picker/robot.py`). FK calcolata da MuJoCo su una copia privata del modello
  (`mj_kinematics`): nessun modello cinematico scritto a mano. IK come ottimizzazione
  (L-BFGS-B) su una cost function con tre termini: errore di posizione, gripper verticale, direzione delle dita. Si
  può portare sul target **qualsiasi punto del gripper**: il grasp point, il fondo dell'oggetto già in presa, il punto
  che la wrist camera sta guardando. I movimenti hanno profilo minimum-jerk nello spazio dei giunti, oppure sono
  traiettorie cartesiane in linea retta con IK ogni 20 ms, per scendere e salire senza urtare niente. Rispetto a
  un solver IK analitico, la stessa funzione vale per ogni punto del gripper, e dove il polso non permette al gripper di
  stare verticale l'ottimizzazione restituisce comunque una posa che raggiunge il target, con l'inclinazione minima.
- **Perception** (`picker/percezione.py`). Computer vision classica: dalla depth una point cloud nel frame della
  base, dal colore le classi (tavolo beige, robot grigio, contenitore blu, oggetti saturi). L'altezza del tavolo è il
  picco dell'istogramma delle altezze dei punti beige; il contenitore è il bounding box di area minima attorno ai punti blu; gli oggetti sono
  cluster di punti colorati, separati guardandoli dall'alto su una griglia di 4 mm. Di ogni oggetto misuro centro,
  altezza, footprint e la direzione in cui chiudere le dita. Il tavolo si rimisura a ogni osservazione, quindi la sua
  altezza variabile (±30 mm) non conta.
- **Grasp e placement** (`picker/presa.py`). Un closed loop sulla perception: home pose → ricognizione (head camera e
  wrist camera) → oggetto più vicino fuori dal contenitore → lo riguardo da vicino con la wrist camera → grasp
  dall'alto e controllo dell'apertura delle dita → placement → nuova osservazione da capo. Se un oggetto viene
  urtato, al giro dopo uso la nuova posizione. Un grasp è riuscito se, dopo la chiusura e dopo la salita, le dita
  restano aperte più di 8 mm: sotto si sono chiuse a vuoto, e si riprova (al massimo 3 volte per oggetto). Al release
  il fondo dell'oggetto è a 15 mm dal fondo del contenitore e ogni dito si allontana di soli 8 mm: l'oggetto è
  posato, non lanciato, come chiede la traccia del task.
- **Livello 3, conveyor** (`picker/nastro.py`). Se la ricognizione iniziale trova il nastro, una striscia grigio scuro
  e lunga rialzata sul tavolo, il ciclo cambia: la head camera fa il tracking del prossimo oggetto per circa 1 s, la
  velocità del nastro è la pendenza del fit lineare y(t) dei centri visti, il braccio aspetta sopra il punto dove
  l'oggetto passerà, poi **scende e chiude il gripper muovendosi insieme al nastro**. Il gripper impiega
  0.6 s a chiudersi: se restasse fermo, il nastro più veloce (74 mm/s) sposterebbe l'oggetto di 4.4 cm, abbastanza da
  farlo uscire dalle dita; seguendo il nastro anche durante la chiusura, l'oggetto resta fermo rispetto alle dita.
  Scendendo dall'alto, poi, le dita si orientano sul lato corto dell'oggetto come ai livelli 1 e 2, quindi il grasp
  funziona con ogni forma; aspettare con le dita aperte di traverso sul nastro non basterebbe per i blocchi più larghi
  (fino a 67 mm, con 70 mm di apertura). Una volta in mano, il placement è lo stesso dei livelli 1 e 2. La velocità
  del nastro non si legge dalla scena: per ogni oggetto seguito si fa un fit, e si usa la mediana di tutte le misure,
  così una misura rumorosa non sposta la stima.
  Così un solo `run(sim)` risolve tutti i livelli: senza nastro il ciclo è quello dei livelli 1 e 2, invariato.

La soluzione legge solo camere e angoli dei giunti, come su un robot vero; la ground truth la leggono solo gli
strumenti di misura (`tools/valuta.py`, `tools/controlla_pose.py`).

**Metodo:** ogni passo è un commit con un problema osservato, una misura e un fix: prima di correggere qualcosa l'ho
misurato (ground truth, immagini delle camere, frame della simulazione).

## Risultati

| livello | baseline → passi                                                  | finale | tempo simulato per scena |
|---------|-------------------------------------------------------------------|--------|--------------------------|
| 1       | 37/40 → 39 → 40, oggetti ribaltati durante la scena da 9 a 1      | 40/40  | 42–79 s                  |
| 2       | 34/36 col codice del livello 1 → 36/36, 0 oggetti non dritti      | 36/36  | 43–73 s                  |
| 3       | 0/16 col codice dei livelli 1–2 → 0/5 → 35/46 → 45/46 → 46/46     | 46/46  | 150 s (aspetta fino alla fine) |

Tempi della VM (`docs/risultati_vm.txt`): `./run.sh` completo richiede circa 25 minuti, di cui 19 per il livello 3 e
circa 2 per ciascuno dei livelli 1 e 2.

<div style="page-break-before: always"></div>

**Cosa ha fatto la differenza, livello per livello:**

- **Livello 1.** Altezza di trasporto calcolata dall'oggetto più alto rimasto (una bottiglia ne buttava giù un'altra).
  Ogni osservazione parte dalla home pose: il braccio fermo sopra il vassoio creava un'occlusione su metà del tavolo
  per la head camera, e una tazza spariva. Controllo da vicino con la wrist camera, puntando con IK la camera e
  non il gripper: errore sul centro da 10 a 2–5 mm.
- **Livello 2.** Il posto nella scatola si calcola dal lato misurato e dal footprint dell'oggetto, misurato dalla
  wrist camera perché la head camera allarga le tazze fino a 17 mm. Al release porto sul posto il **fondo**
  dell'oggetto, non il grasp point. Il grasp si fa abbastanza in basso da non toccare il palmo. Margini separati per
  le pareti (3 mm, misurate bene) e per gli altri oggetti (6 mm).
- **Livello 3.** La velocità si misura solo sugli oggetti visti per intero: quelli che entravano nell'immagine
  sembravano più lenti, 45 mm/s invece di 58, e i grasp andavano a vuoto. La soluzione ricorda dove ha posato gli
  oggetti, perché dalla home pose la head camera vede solo metà del vassoio, e senza memoria gli oggetti finivano uno
  sopra l'altro. L'aggancio è possibile fino a y = −0.32 m: con il nastro più veloce un oggetto passava mentre il
  braccio posava il precedente. All'aggancio l'errore misurato tra gripper e oggetto è entro 4 mm.

**Metrica.** `valuta.py` conta un oggetto se il suo centro di massa è dentro il contenitore e il suo punto più basso
è sotto il bordo: sulla VM una palla rotolata nel vassoio, con l'origine del corpo salita a 51 mm, risultava fuori.

## Cosa non funziona, e perché

- **Livelli 1 e 2, sensibilità ai tempi.** Durante lo sviluppo, nelle scene con molti oggetti, piccole differenze
  (1 s di attesa in più, il rumore della depth con un altro renderer) cambiavano l'esito di qualche grasp: 10 scene
  per livello sono poche per stimare il success rate su scene nuove. Inoltre oggetti a contatto finiscono nello
  stesso cluster.
- **Livello 2, scatole con molti oggetti.** Il posto si sceglie un oggetto alla volta, prima gli angoli poi il
  centro: con cinque oggetti tutti grandi non ci sarebbe posto per il quinto senza toccare i vicini.
- **Livello 3, un oggetto alla volta.** Il gripper tiene un oggetto, e un ciclo grasp + placement dura
  12–14 s, durante i quali nessuno guarda il nastro. Se due oggetti arrivano vicini su un nastro veloce, il secondo
  può passare mentre il braccio posa il primo. Il tracking segue sempre l'oggetto più avanti: due oggetti affiancati
  potrebbero scambiarsi di posto tra un'immagine e l'altra per il rumore, e la stima della velocità ripartirebbe da
  capo ogni volta. Nelle scene di esempio gli oggetti arrivano distanziati e non succede, nelle scene nuove potrebbe.
- **Livello 3, attesa fino alla fine della scena.** Gli oggetti arrivano a intervalli irregolari e il loro numero
  non è noto: nessuna regola per fermarsi prima, che rischierebbe di perderne uno in arrivo.
- **Livello 3, soglie legate alla geometria della cella.** La zona di aggancio (y tra +0.25 e −0.32 m) e il bordo
  dell'immagine oltre cui un oggetto può essere tagliato (y = 0.30 m) sono misurati per questa head camera e per
  questo nastro, che nelle scene di esempio è sempre lungo y: il codice lo dà per scontato.
- **Livello 3, memoria dei posti.** Presuppone che il vassoio sia fermo e che un oggetto posato resti dov'è: se
  cadesse, la soluzione non se ne accorgerebbe.

## Cosa farei dopo

1. **Più scene.** Uno scene generator dello stesso tipo, per misurare il success rate su centinaia di casi invece che
   su 10, e trovare gli edge case prima di correggerli.
2. **Multi-object tracking e scheduling al livello 3.** Seguire tutti gli oggetti visti, ognuno con il suo fit y(t),
   invece del solo più avanti: risolve il caso degli oggetti affiancati e permette di scegliere l'ordine dei grasp,
   per esempio lasciare un oggetto che non si fa in tempo a posare e prendere quello dopo. Osservare il nastro anche
   durante il placement, rendere la zona di aggancio relativa al nastro misurato, fermarsi quando il tempo restante
   non basta per un ciclo completo.
3. **Verifica dopo il placement.** Riguardare il contenitore con la wrist camera dopo ogni release: si saprebbe se un
   oggetto è caduto, e la memoria dei posti diventerebbe una misura.
4. **Grasp più sicuri.** Scegliere la direzione delle dita anche in base ai vicini, e verificare il grasp con la
   wrist camera oltre che con l'apertura delle dita.

**Uso dell'AI.** Come permesso dalla traccia, ho usato un assistente AI per scrivere codice, strumenti
di misura, analisi dei log e documenti. Il lavoro l'ho guidato io: ho verificato ogni passo sulle scene e sulla VM,
deciso cosa tenere e cosa scartare, rivisto docs e relazione, costruito la storia dei commit.
