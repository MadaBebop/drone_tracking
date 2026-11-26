"""Prove sul riconoscimento della sagoma, con immagini sintetiche.

Un prato verde rumoroso visto da 50 m, con il drone ad ala delta e le esche
che un rilevatore a colore o a macchia prenderebbe: un'auto rossa, un furgone
grigio e una barra scura sul bordo come le gambe del drone nell'inquadratura.
"""
import math

import cv2
from drone_tracking.riconoscimento import classifica, px_per_metro, SAGOMA_DELTA
import numpy as np
import pytest

LARGHEZZA, ALTEZZA = 640, 480


def scala(quota=50.0):
    return px_per_metro(LARGHEZZA, quota, 1.0)


def prato(seme=0):
    casuale = np.random.default_rng(seme)
    base = np.zeros((ALTEZZA, LARGHEZZA, 3), np.float32)
    base[:] = (55, 120, 70)                         # BGR, verde erba
    base += casuale.normal(0.0, 9.0, base.shape)    # tessitura
    # Rumore puntiforme bianco come quello della telecamera simulata.
    punti = casuale.random((ALTEZZA, LARGHEZZA)) < 0.004
    base[punti] = 240
    return np.clip(base, 0, 255).astype(np.uint8)


def poligono_m(img, punti_m, centro_px, angolo, px_m, colore):
    c, s = math.cos(angolo), math.sin(angolo)
    punti = [(centro_px[0] + (x * c - y * s) * px_m,
              centro_px[1] - (x * s + y * c) * px_m) for x, y in punti_m]
    cv2.fillPoly(img, [np.array(punti, np.int32)], colore)


def baricentro(angolo, px_m, centro_px=(320, 240)):
    """Baricentro in pixel dello Shahed disegnato da solo, su fondo vuoto."""
    vuoto = np.zeros((ALTEZZA, LARGHEZZA), np.uint8)
    poligono_m(vuoto, SAGOMA_DELTA, centro_px, angolo, px_m, 255)
    m = cv2.moments(vuoto, binaryImage=True)
    return m['m10'] / m['m00'], m['m01'] / m['m00']


def rettangolo_m(img, lato_x, lato_y, centro_px, angolo, px_m, colore):
    a, b = lato_x / 2.0, lato_y / 2.0
    poligono_m(img, ((a, b), (-a, b), (-a, -b), (a, -b)), centro_px, angolo, px_m, colore)


def scena(angolo_delta=0.3, quota=50.0, con_delta=True):
    img = prato()
    px_m = scala(quota)
    if con_delta:
        poligono_m(img, SAGOMA_DELTA, (320, 240), angolo_delta, px_m, (60, 58, 56))
    rettangolo_m(img, 4.0, 2.0, (180, 130), 0.6, px_m, (0, 0, 230))      # auto rossa
    rettangolo_m(img, 5.0, 2.2, (470, 330), -0.4, px_m, (80, 76, 76))    # furgone grigio
    cv2.rectangle(img, (600, 200), (639, 215), (25, 25, 25), -1)         # gamba sul bordo
    return img, px_m


@pytest.mark.parametrize('angolo', [0.0, 0.7, 1.9, 3.0, -2.2])
def test_il_delta_e_riconosciuto_in_ogni_orientamento(angolo):
    img, px_m = scena(angolo)
    bersaglio, esche = classifica(img, px_m)
    assert bersaglio is not None
    # Il baricentro della sagoma non sta nella sua origine: e li che il
    # rilevatore deve indicare il bersaglio. Lo si ricava disegnandola da sola.
    assert math.dist(bersaglio['centro'], baricentro(angolo, px_m)) < 3.0
    # Auto e furgone scartati: per forma, o il furgone gia per taglia (11 m2
    # contro i 3.4 dello Shahed).
    motivi = sorted(e['motivo'] for e in esche)
    assert len(motivi) == 2
    assert set(motivi) <= {'rettangolo', 'troppo grande'}


def test_la_sagoma_dello_shahed_e_un_delta_con_il_muso():
    """Il muso che sporge abbassa la solidita, ma resta lontano da un'auto."""
    img, px_m = scena(0.4)
    bersaglio, _ = classifica(img, px_m)
    assert bersaglio is not None
    assert bersaglio['estensione'] < 0.6
    assert 0.62 <= bersaglio['solidita'] < 0.9


def test_senza_il_delta_le_esche_non_vengono_agganciate():
    img, px_m = scena(con_delta=False)
    bersaglio, esche = classifica(img, px_m)
    assert bersaglio is None
    assert len(esche) == 2


def test_piu_in_basso_il_delta_e_piu_grande_e_si_riconosce_ancora():
    img, px_m = scena(quota=30.0)
    bersaglio, _ = classifica(img, px_m)
    assert bersaglio is not None
    assert bersaglio['area'] > 300


def test_un_delta_della_taglia_sbagliata_non_e_il_bersaglio():
    img, _ = scena()
    # Lo stesso fotogramma giudicato come se fosse ripreso da 15 m: un drone
    # vero sarebbe tre volte piu grande, quindi questo e un oggetto piccolo.
    bersaglio, _ = classifica(img, scala(15.0))
    assert bersaglio is None


def test_cio_che_tocca_il_bordo_non_e_mai_un_candidato():
    img, px_m = scena(con_delta=False)
    _, esche = classifica(img, px_m)
    for esca in esche:
        x, y, w, h = cv2.boundingRect(esca['contorno'])
        assert x > 2 and x + w < LARGHEZZA - 2


def test_fotogramma_vero_della_simulazione():
    """Un fotogramma di Gazebo a 50 m, 26 novembre: delta, furgone, riflesso.

    Il delta e il triangolo grigio a destra del centro; il furgone tocca il
    bordo in alto a destra; al centro c'e il riflesso rumoroso della
    telecamera, che prima produceva falsi bersagli.
    """
    import os
    percorso = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'dati', 'delta_50m.png')
    img = cv2.imread(percorso)
    bersaglio, esche = classifica(img, px_per_metro(640, 49.83, 1.0))
    assert bersaglio is not None
    assert math.dist(bersaglio['centro'], (497.6, 228.9)) < 3.0
    assert all(e['motivo'] != 'triangolo meno simile' for e in esche)


def test_il_riflesso_rumoroso_non_e_un_bersaglio():
    """Puntini bianchi fitti su erba: forma a volte plausibile, superficie no."""
    img = prato(seme=4)
    casuale = np.random.default_rng(5)
    zona = img[200:290, 280:380]
    punti = casuale.random(zona.shape[:2]) < 0.35
    zona[punti] = 250
    bersaglio, _ = classifica(img, scala())
    assert bersaglio is None


def test_senza_quota_si_giudica_solo_la_forma():
    img, _ = scena()
    bersaglio, _ = classifica(img, None)
    assert bersaglio is not None
