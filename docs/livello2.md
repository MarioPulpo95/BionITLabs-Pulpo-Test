# Livello 2: la scatola stretta e profonda

Note su cosa è cambiato in `picker/presa.py`, in `percezione.py` e `robot.py` per il livello 2, e su come
ci sono arrivato. Il ciclo è lo stesso del livello 1 (vedi `docs/presa.md`): cambia **dove** e **come** si posa.
I numeri vengono dalle 10 scene del livello 2 (`python tools/valuta.py 2`).

## Cosa cambia rispetto al livello 1

|                      | livello 1: vassoio          | livello 2: scatola              |
|----------------------|-----------------------------|---------------------------------|
| lato interno         | 26 cm                       | 14.8–15.8 cm                    |
| altezza delle pareti | 4 cm                        | 10.6–11.6 cm                    |
| oggetti per scena    | 3–5                         | 3–5, alti fino a 17 cm          |

Nel livello 1 il vassoio era largo e basso: si poteva posare un oggetto quasi ovunque e da qualsiasi altezza. 
Nel livello 2 all'interno della scatola restano pochi millimetri tra gli oggetti e le pareti, e le pareti sono alte quanto metà di una bottiglia: ogni errore di qualche millimetro sul posto, sull'inclinazione della pinza o sulla presa fa finire un oggetto sul bordo o contro un altro oggetto vicino.

Il codice del livello 1, lanciato così com'era, faceva già un punteggio **34/36** oggetti. Ma `valuta.py` conta un oggetto se è dentro
il quadrato della scatola e sotto il bordo, anche se è coricato o appoggiato sopra un altro. Per vedere davvero cosa
succede ho usato anche uno script di diagnosi che, dopo ogni posa, legge dalla simulazione le **posizioni reali** degli
oggetti (come fa `valuta.py`, solo per misurare: la soluzione non le usa) e conta quelli **non dritti sul fondo**:
inclinati più di 20°, sollevati dal fondo o fuori. Molto utile è stato lo script `tools/controlla_pose.py`.
Le palle sono escluse, perché rotolano e la loro inclinazione non conta.

## Il posto nel contenitore

`posto_nel_contenitore(contenitore, raggio, occupati)` sceglie dove posare un oggetto:

1. **fin dove può stare il centro dell'oggetto**: `lato/2 − parete − raggio − 3 mm`. Esempio: lato esterno visto
   162 mm, parete 5 mm, bottiglia di raggio 26 mm → 81 − 5 − 26 − 3 = **47 mm** dal centro della scatola, per asse;
2. **i posti possibili**: una griglia di punti a 5 mm l'uno dall'altro in quel quadrato, ruotata come la scatola;
3. **lo spazio libero da ogni punto**: per ogni oggetto già dentro, la distanza tra i centri meno i due raggi. Un punto
   è libero se restano almeno **6 mm**;
4. **la scelta**: tra i punti liberi, il **più lontano dal centro**. Così i primi oggetti vanno negli angoli e il centro
   resta per l'ultimo. Se nessun punto è libero, si sceglie quello con più spazio intorno.

Gli oggetti "già dentro" sono quelli che la ricognizione appena fatta vede dentro il quadrato della scatola: se uno si è
spostato, si usa la sua posizione nuova.

I due margini sono diversi apposta. Le **pareti** sono ferme e misurate bene: il lato visto è quello esterno con 0–2 mm
in meno, il centro è giusto entro 3 mm. Gli **altri oggetti** sono misurati peggio e possono spostarsi.

Il **raggio** di un oggetto è il 99° percentile della distanza dei suoi punti dal centro, visti dall'alto: il cerchio che
lo contiene, valido per qualsiasi rotazione. Quello dell'oggetto da posare viene dal **controllo da vicino** con la camera
del polso (vedi "Come ci sono arrivato", passo 3).

## La posa

```
porta il FONDO dell'oggetto sopra il posto, alla quota di trasporto     vai_a, punto = fondo
scendi in linea retta finché il fondo è 15 mm sopra il fondo della scatola   linea_retta, punto = fondo
apri le dita di 8 mm per lato, non di più risali in verticale da dove sei
```

- **Il fondo, non il punto di presa**: vicino alla base, alla quota di trasporto, la IK non riesce a tenere la pinza
  verticale (fino a **20°** di inclinazione). L'oggetto è preso a `presa` metri dal suo fondo, quindi il fondo è
  `presa` più in là del punto di presa lungo l'asse della pinza: si chiede alla IK di portare **quel punto** sul posto
  (la IK accetta un punto qualsiasi della pinza, vedi `docs/cinematica.md`). Se non è raggiungibile, si torna al punto
  di presa.
- **Dita aperte di poco**: aperte del tutto (70 mm) in una scatola con 14 cm di spazio toccherebbero le pareti. Al
  rilascio sono orientate lungo la diagonale, dal centro verso il posto: è la direzione con più spazio.
- **Risalita da dove si è**: con la pinza inclinata, il punto di presa non è sopra il posto; tornarci trascinerebbe di
  lato l'oggetto appena lasciato.

## La quota di presa e il palmo

Tra le dita, il corpo del polso (`link6`) finisce **52 mm sopra il punto di presa** (`DIST_PUNTO_PRESA − DIST_PALMO`
= 112 − 60 mm, dal modello del robot). Un oggetto più alto di ~10 cm, preso a metà, ci sbatterebbe con la cima. Per
questo la quota di presa è:

```
presa = max(metà oggetto,  altezza − 52 mm + 5 mm,  27 mm)
```

Esempio: bottiglia di 167 mm → la metà sarebbe 84 mm, ma la cima finirebbe 83 mm sopra il punto di presa, contro il
palmo: la si prende a 167 − 52 + 5 = **120 mm**.

## Come ci sono arrivato

Ogni passo è un commit sul branch `features/livello2`. Ogni correzione è nata da una misura, e quasi sempre ha
scoperto il problema successivo, che prima era nascosto.

| versione | livello 2 (`valuta.py`) | non dritti sul fondo (su 32) | scena più lenta |
|----------|-------------------------|------------------------------|-----------------|
| partenza: codice del livello 1 | 34 / 36  | —                           | 122 s (L2_02)   |
| passo 1  | 36 / 36                 | 14                           | 90 s            |
| passo 2  | 36 / 36                 | 3, di cui 2 fuori            | 121 s           |
| passo 3  | 36 / 36                 | 1                            | 97 s            |
| passo 4  | 35 / 36                 | 1                            | 99 s            |
| passo 5  | **36 / 36**             | **0**                        | 78 s            |

Il livello 1 è rimasto 40/40 a ogni passo.

**Partenza → passo 1: i posti fissi finivano sulle pareti.** I 5 posti del livello 1 erano a (±65, ±65) mm dal
centro, pensati per il vassoio da 26 cm. Nella scatola la parete è a ~75 mm: un oggetto di raggio 25 mm posato a 65 mm
arriva a 90. Le tazze restavano in bilico sul bordo (fondo a 105 mm, l'altezza della parete), poi cadevano fuori o
dentro rovesciate, e venivano riprese (L2_01: 4 pose per 3 oggetti). Da qui il posto calcolato da lato della scatola e
raggio, e il rilascio con le dita poco aperte.

![Partenza, L2_01: la tazza gialla lasciata nel posto fisso a 65 mm, sopra la parete](img/l2_posto_fisso.png)

**Passo 1 → passo 2: le bottiglie si rovesciavano anche nella scatola vuota.** Registrando inclinazione e quota di
bottiglia e pinza durante la posa (L2_09, prima posa): sopra la scatola la pinza era inclinata di 20°; la discesa si è
fermata con il fondo della bottiglia a 106 mm (la parete è alta 116), le dita sono state forzate ad aprirsi da 53 a
70 mm e alla risalita la bottiglia è caduta coricata. La bottiglia era presa a 66 mm dal fondo: con 20° il fondo si
sposta di 66 · sin 20° ≈ 23 mm, e il posto calcolato valeva per il punto di presa. Da qui il fondo portato sul posto:
oggetti non dritti da 14 a 3.

![Passo 1 e passo 2, L2_09: la stessa posa, prima con il fondo sul bordo, poi sul fondo](img/l2_fondo_sul_posto.png)

**Passo 2 → passo 3: le tazze sembravano più larghe.** Nelle scene con 5 oggetti c'erano catene di urti (L2_02: 8 pose
per 5 oggetti, 121 s su 150). All'origine c'era una tazza di raggio 26 mm vista con raggio 43, troppo grande per un
angolo: finiva verso il centro e rubava il posto all'ultimo oggetto. Misurando i raggi dei 36 oggetti contro quelli
veri:

| oggetti | camera head      | camera del polso, da vicino |
|---------|------------------|-----------------------------|
| tazze   | da 0 a +17 mm    | da 0 a +4 mm                |
| blocchi | da −3 a +6 mm    | da −4 a −1 mm               |

La camera head vede le tazze di sbieco: il centro è spostato e le distanze misurate da lì gonfiano il raggio. Il polso
le misura bene, ma `posa` riceveva l'oggetto della ricognizione: `prendi` lo rivedeva da vicino e poi teneva il
risultato per sé. Ora `prendi` lo restituisce. In più il raggio è passato dal 95° al 99° percentile: il 95° tagliava gli
angoli dei blocchi, pochi punti ma sono quelli che urtano. L2_02 è sceso a 5 pose e 79 s.

![Passo 2 e passo 3, L2_02 a fine scena vista dall'alto: prima oggetti accatastati, poi quattro angoli e il centro](img/l2_raggio_dal_polso.png)

**Passo 3 → passo 4: le bottiglie alte erano più in basso del previsto.** In L2_06 l'ultima bottiglia, alta 167 mm,
urtava una vicina **durante lo spostamento in alto**: MuJoCo registrava il contatto a 132 mm di quota, mentre il fondo
calcolato era a 163. Misurando il fondo vero di ogni oggetto in mano: tazze, blocchi e palle entro 2 mm; le bottiglie
più in basso del previsto, da −8 mm (alta 123 mm) a −29 mm (alta 167), senza inclinarsi tra le dita. La regola era
precisa: la pinza non prendeva mai più in basso di ~55 mm sotto la cima. Il modello del robot ha dato la spiegazione:
il palmo è 52 mm sopra il punto di presa, e la cima delle bottiglie ci sbatteva contro, fermando la discesa. Era così
anche al livello 1, ma con il vassoio basso non aveva conseguenze. Dopo la correzione il fondo previsto è giusto entro
2 mm e lo spostamento non urta più niente.

Il conteggio però è sceso a 35/36. Corretto il trasporto, la bottiglia arrivava davvero al posto scelto, il centro, e lì
lo spazio non bastava: 47 mm dalla bottiglia nell'angolo, contro 24 + 26 = 50 mm di raggi. Al passo 3 finiva dentro ma
inclinata, per caso.

**Passo 4 → passo 5: gli oggetti negli angoli restavano lontani dalle pareti.** La prima ipotesi era che la percezione
vedesse la scatola più grande del vero (162 mm contro 155 in L2_06). La misura sulle 20 scene l'ha smentita: `side`
nella descrizione della scena è il lato **interno** (le pareti stanno fuori, `env/world.py`), e il lato visto è quello
esterno con 0–2 mm in meno, come il codice si aspetta. La causa vera erano i 6 mm di margine lasciati **anche verso le
pareti**: gli oggetti d'angolo stavano a 40–42 mm dal centro per asse. Con 3 mm verso le pareti stanno a 44–50 mm, e al
centro restano ~20 mm: la quinta bottiglia scende senza toccare niente.

![Passo 4 e passo 5, L2_06: la quinta bottiglia, prima contro la vicina, poi al centro](img/l2_spazio_al_centro.png)

## Risultati

| misura                                     | livello 2, 10 scene                 |
|--------------------------------------------|-------------------------------------|
| oggetti nel contenitore                    | 36 / 36                             |
| oggetti non dritti sul fondo (posizioni vere) | 0 su 32 (palle escluse)          |
| pose                                       | 36 per 36 oggetti: nessuna ripresa  |
| tempo simulato per scena                   | 43–78 s (limite 150 s)              |
| tempo reale per scena                      | ~11–20 s (Windows, rendering glfw)  |
| livello 1 con lo stesso codice             | 40 / 40                             |
| sulla VM della parte 1 (Linux, EGL)        | 36 / 36, livello 1 40 / 40          |

## Limiti noti

- **Il posto si sceglie un oggetto alla volta**: angoli prima, centro per ultimo. Con 5 oggetti tutti grandi (per
  esempio 5 blocchi di raggio 38 mm) quattro angoli più il centro potrebbero non bastare; il codice sceglierebbe il
  posto con più spazio, ma l'oggetto toccherebbe i vicini.
- **Gli oggetti già dentro usano il raggio della camera head**, che gonfia le tazze: è prudente, ma spreca spazio. Si
  potrebbe ricordare il raggio misurato dal polso al momento della posa.
- **Margine dalle pareti di 3 mm**: copre gli errori misurati sulle 10 scene (lato e centro entro 3 mm). Una scatola
  vista peggio, per esempio parzialmente coperta, potrebbe far toccare la parete.
- **Tempi diversi, esiti diversi**: durante lo sviluppo, piccole differenze di tempo (per esempio 1 s di attesa in più
  nella diagnosi) cambiavano l'esito delle scene con molti oggetti. Con il passo 5 le scene danno 0 oggetti non dritti sia in
  `valuta.py` sia nella diagnosi, ma restano 10 scene pubbliche.

## Strumenti

| comando                                    | cosa fa                                                        |
|--------------------------------------------|----------------------------------------------------------------|
| `python tools/valuta.py 2`                 | esegue tutte le scene del livello 2 e conta gli oggetti dentro |
| `python tools/guarda_soluzione.py 2 6 1`   | scena 6 in una finestra MuJoCo, a velocità normale             |
| `python tools/controlla_pose.py 2 6`       | dopo ogni posa, dove sono davvero gli oggetti (scena 6)        |

Per vedere una versione precedente senza toccare il branch: `git switch --detach <commit>`, poi
`git switch features/livello2` per tornare.
