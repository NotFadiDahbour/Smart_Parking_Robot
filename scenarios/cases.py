"""Inputs to the experiment and observer. Hazard data never enters the navigator."""
import json
from pathlib import Path

CATALOG=json.loads(Path(__file__).with_name('catalog.json').read_text(encoding='utf-8'))
# Pairs use identical setup, floor, physics, scanner, spawn, step and actuator limits.
SUITE=[('A',0),('A',1),('A',2),('A',3),('B',0),('B',1),('B',2),
       ('C',0),('C',1),('D',0),('E',0),('E',1)]


def case(letter,trial):
    cfg=dict(CATALOG[letter])
    delta=[0,.025,-.025,.040][trial%4]
    initial=cfg.get('start',[-4.68,0.,0.])
    cfg['start']=[initial[0], initial[1]+delta, initial[2]]
    cfg.setdefault('encoder_scale',[1.,1.])
    if letter=='B':
        cfg['at']+=.65*trial
    if letter=='C' and trial%2:
        cfg['target']='P05'
    return cfg
