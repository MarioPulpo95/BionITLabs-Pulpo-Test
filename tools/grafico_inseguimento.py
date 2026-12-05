"""Livello 3, scena 0: registra la y dell'oggetto (ground truth) e la posa della pinza durante la prima presa,
e salva il grafico dell'inseguimento per docs/livello3.md.
Serve matplotlib (solo per questo strumento): pip install matplotlib
Uso: python tools/grafico_inseguimento.py docs/img/l3_inseguimento.png"""
import os, sys, pathlib
os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import solution
import picker.presa as presa
from picker import robot
from env import Sim, load_scenes

scena = load_scenes(3)[0]
sim = Sim(scena)
righe, fasi = [], {}

init = robot.Braccio.__init__
def init_con_registro(b, s):
    init(b, s)
    def registra():
        p = b.posa()[0]
        o = sim.data.body("object0").xpos
        righe.append((sim.time, p[1], p[2], o[1], o[2], 2 * b.mezza_apertura))
    b.ogni_20ms = registra
robot.Braccio.__init__ = init_con_registro

segui = robot.Braccio.segui
def segui_e_segna(b, traiettoria, durata, angolo_dita, chiudi_dopo=None, **kw):
    if "inizio" not in fasi:
        fasi["inizio"], fasi["chiusura"], fasi["fine"] = sim.time, sim.time + chiudi_dopo, sim.time + durata
    return segui(b, traiettoria, durata, angolo_dita, chiudi_dopo=chiudi_dopo, **kw)
robot.Braccio.segui = segui_e_segna

class Fine(Exception):
    pass
def posa_e_basta(self, *a, **k):
    raise Fine
presa.Compito.posa = posa_e_basta
try:
    solution.run(sim)
except Fine:
    pass

d = np.array(righe)
t0 = fasi["inizio"]
zt = scena["table_z"]
sel = (d[:, 0] > t0 - 2.6) & (d[:, 0] < fasi["fine"] + 2.2)
t, yp, zp, yo, zo, ap = d[sel].T
t = t - t0
tc, tf = fasi["chiusura"] - t0, fasi["fine"] - t0
mosso = t[np.argmax(np.abs(np.diff(yp, prepend=yp[0])) > 1e-4)]          # quando il gripper inizia a spostarsi
fermo = t[(t < 0) & (np.abs(np.gradient(yp, t)) > 0.002)].max()          # quando arriva al punto di aggancio
fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5.4), sharex=True)
fasce = [(mosso, fermo, "#eeeeee", "verso l'aggancio"), (fermo, 0, "#ffffff", "attesa"),
         (0, tc, "#dbe7f5", "discesa"), (tc, tf, "#f7e3c8", "chiusura"), (tf, t[-1], "#e3f1e3", "salita")]
for a in (a1, a2):
    for x0, x1, c, _ in fasce:
        a.axvspan(x0, x1, color=c, lw=0)
    a.grid(alpha=0.3)
for x0, x1, _, testo in fasce:
    a1.text((x0 + x1) / 2, 1.02, testo, transform=a1.get_xaxis_transform(), ha="center", va="bottom", fontsize=8)
a1.plot(t, 1000 * yo, color="#c0392b", lw=2.2, label="oggetto (ground truth)")
a1.plot(t, 1000 * yp, color="#1f4e8c", lw=1.4, ls="--", label="punto di presa del gripper")
a1.set_ylabel("y [mm]")
a1.legend(loc="lower left", fontsize=8)
a2.plot(t, 1000 * (zp - zt), color="#1f4e8c", lw=1.6, label="punto di presa del gripper")
a2.plot(t, 1000 * (zo - zt), color="#c0392b", lw=1.6, label="base dell'oggetto")
a2.plot(t, 1000 * ap, color="#27ae60", lw=1.6, label="apertura delle dita")
a2.set_ylabel("quota, apertura [mm]")
a2.set_xlabel("tempo dall'inizio della discesa [s]")
a2.legend(loc="upper left", fontsize=8)
fig.suptitle("Livello 3, scena 0: grasp del primo oggetto, nastro a 58 mm/s", fontsize=10)
fig.tight_layout()
fig.savefig(sys.argv[1], dpi=130)
ins = (t >= 0) & (t <= tf)
print("scarto |y oggetto - y pinza| durante discesa e chiusura: max %.1f mm, medio %.1f mm"
      % (1000 * np.abs(yo - yp)[ins].max(), 1000 * np.abs(yo - yp)[ins].mean()))
print("base dell'oggetto a fine grafico: %.0f mm sopra il tavolo" % (1000 * (zo[-1] - zt)))
