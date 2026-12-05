#!/usr/bin/env bash
# Installa ed esegue la soluzione sulle scene di esempio, sulla macchina della parte 1 (Linux, rendering EGL).
#   ./run.sh            livelli 1, 2 e 3
#   ./run.sh 2          solo il livello 2
# Per ogni livello stampa il riepilogo per scena e salva il log completo in out/livelloN.log.
set -euo pipefail
cd "$(dirname "$0")"

python3 -m venv .venv
.venv/bin/pip install --quiet --upgrade pip
.venv/bin/pip install --quiet -r requirements.txt

export MUJOCO_GL=egl
mkdir -p out
livelli=("$@")
[ ${#livelli[@]} -eq 0 ] && livelli=(1 2 3)
for livello in "${livelli[@]}"; do
    echo "=== livello $livello (log completo in out/livello$livello.log)"
    .venv/bin/python tools/valuta.py "$livello" > "out/livello$livello.log" 2>&1 || true
    if grep -q '^totale' "out/livello$livello.log"; then
        sed -n '/^$/,$p' "out/livello$livello.log"          # il riepilogo, dopo la riga vuota
    else
        tail -n 20 "out/livello$livello.log"                # qualcosa è andato storto: le ultime righe
    fi
done
