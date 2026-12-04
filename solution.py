"""Soluzione del test: run(sim) prende gli oggetti dal tavolo e li posa nel contenitore."""
import logging

from env import OutOfTime
from picker.presa import Compito
from picker.robot import Braccio

log = logging.getLogger("solution")


def run(sim):
    compito = Compito(sim, Braccio(sim))
    try:
        compito.esegui()
    except OutOfTime:
        log.warning("tempo della scena finito (%d oggetti posati)", compito.posati)
