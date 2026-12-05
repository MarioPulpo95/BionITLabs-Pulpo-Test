# Take-home test: pick and place

## La soluzione

Un solo comando installa le dipendenze (in `.venv`) ed esegue la soluzione sulle scene di esempio:

```
./run.sh            # livelli 1, 2 e 3
./run.sh 2          # solo il livello 2
```

Per ogni livello stampa, scena per scena, quanti oggetti sono finiti nel contenitore e il tempo simulato, e salva il
log completo in `out/livelloN.log`. Serve Python 3 con il modulo `venv`, come nella macchina della parte 1.
L'output di riferimento sulla macchina della parte 1 (40/40, 36/36, 46/46) è in
[docs/risultati_vm.txt](docs/risultati_vm.txt).

```
solution.py         run(sim): il punto di ingresso
picker/             la soluzione: robot.py (cinematica e movimenti), percezione.py (camere -> scena),
                    presa.py (il ciclo osserva-prendi-posa), nastro.py (il ciclo del livello 3),
                    modelli.py (strutture dati)
tools/              strumenti per misurare e guardare la soluzione (non ne fanno parte)
tests/              prove della cinematica e della percezione
docs/               come funziona ogni parte e come ci sono arrivato, con le misure
RELAZIONE.pdf       la relazione (2 pagine); il sorgente è RELAZIONE.md
```

I documenti in `docs/`, da leggere in quest'ordine:

| documento                                  | cosa spiega                                                                  |
|--------------------------------------------|------------------------------------------------------------------------------|
| [cinematica.md](docs/cinematica.md)        | FK con MuJoCo, IK come ottimizzazione, raggiungibilità del braccio           |
| [percezione.md](docs/percezione.md)        | dalle camere alla scena: point cloud, tavolo, contenitore, oggetti           |
| [presa.md](docs/presa.md)                  | il ciclo del livello 1 e le cinque versioni con cui ci sono arrivato (v1–v5) |
| [livello2.md](docs/livello2.md)            | la scatola stretta: posto, release, palmo, i cinque passi                    |
| [livello3.md](docs/livello3.md)            | il nastro: riconoscimento, inseguimento durante il grasp, i quattro passi    |

Gli strumenti più utili:

| comando                                         | cosa fa                                                          |
|-------------------------------------------------|------------------------------------------------------------------|
| `python tools/valuta.py 2`                      | esegue le scene del livello 2 e conta gli oggetti nel contenitore |
| `python tools/controlla_pose.py 1 1`            | dopo ogni posa, dove sono davvero gli oggetti (scena 1, livello 1) |
| `python tools/guarda_soluzione.py 2 6 1`        | la scena in una finestra MuJoCo (serve uno schermo)              |
| `python tools/relazione_pdf.py`                 | rigenera RELAZIONE.pdf da RELAZIONE.md (serve `pip install markdown`) |
| `python tools/grafico_inseguimento.py out.png`  | grafico dell'inseguimento sul nastro, scena 0 (serve `pip install matplotlib`) |

`valuta.py` e `controlla_pose.py` leggono le posizioni vere degli oggetti dalla simulazione, solo per contarli: la
soluzione usa soltanto le camere.

## Il kit

The task and the rules are in the document you received (part 2). This is the kit that goes with it.

```
env/            the simulated cell, cameras included (do not modify)
scenes/         ten example scenes of each level
requirements.txt
```

Write `solution.py` next to this file, with a function `run(sim)`:

```python
from env import Sim, load_scenes
import solution

sim = Sim(load_scenes(1)[0])      # the first scene of level 1
solution.run(sim)
```

The images are rendered off screen through EGL, as in the check of part 1. To open a MuJoCo window in the same program,
start it with `MUJOCO_GL=glfw`.

AI tools: you may use any of them, as much as you like.

The arm's model comes from MuJoCo Menagerie (`env/assets/agilex_piper`, MIT licence, with a single visual mesh per
link). The dynamics and the depth noise are those of this test, not of the real products.
