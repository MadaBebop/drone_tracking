#!/usr/bin/env python3
"""Riconoscimento del bersaglio dalla SAGOMA, non dal colore.

Il rilevatore a colore prendeva la macchia rossa piu grande: avrebbe
agganciato qualunque auto rossa. Qui il bersaglio e uno Shahed (ala a delta
con fusoliera dal muso tondo, 3.5 x 2.5 m) e lo si riconosce dalla forma
vista dall'alto, scartando le esche che un rilevatore a colore o a macchia
prenderebbe.

  1. terreno: il prato e il colore dominante del fotogramma. Si prende la
     mediana in Lab e si tengono i pixel che se ne discostano; un filtro
     mediano prima toglie il rumore puntiforme della telecamera;
  2. candidati: i contorni che toccano il bordo sono scartati (gambe del
     drone nell'inquadratura, oggetti tagliati di cui la forma non e nota);
  3. taglia: a quota nota l'area attesa in pixel e fissata dalle dimensioni
     del bersaglio; troppo lontana, non e lui;
  4. superficie: un oggetto vero ha luminosita quasi costante dentro il suo
     contorno, il riflesso rumoroso della telecamera no;
  5. forma: un triangolo riempie meta del rettangolo minimo che lo contiene
     (estensione 0.5), un rettangolo quasi tutto (~1), un cerchio il 79%.
     L'estensione e invariante a scala e rotazione, e regge anche a 20 pixel
     di lato, dove i momenti di Hu sono gia rumorosi. matchShapes contro il
     modello del delta serve a scegliere fra piu triangoli.

Logica pura, senza ROS: si prova con immagini sintetiche e con fotogrammi
salvati dalla simulazione.
"""
import cv2
import numpy as np

# Sagoma dello Shahed vista dall'alto, in metri, muso su +x: il muso tondo e
# la fusoliera (larga 0.4 m) sporgono davanti all'ala a delta, che si innesta
# sulla fusoliera a x = 0.22 e finisce con il bordo d'uscita dritto a -1.75.
# Deve combaciare con il modello `bersaglio` di sim/worlds/iris_runway.sdf.
SAGOMA_DELTA = (
    (1.75, 0.0), (1.69, 0.1), (1.55, 0.2), (0.224, 0.2),
    (-1.75, 1.25), (-1.75, -1.25),
    (0.224, -0.2), (1.55, -0.2), (1.69, -0.1),
)


def area_poligono(punti):
    """Area di un poligono semplice, con la formula di Gauss."""
    doppia = 0.0
    for (x0, y0), (x1, y1) in zip(punti, punti[1:] + punti[:1]):
        doppia += x0 * y1 - x1 * y0
    return abs(doppia) / 2.0


AREA_DELTA_M2 = area_poligono(SAGOMA_DELTA)


def modello_contorno(sagoma=SAGOMA_DELTA, scala_px=40.0):
    """Contorno OpenCV della sagoma, per matchShapes."""
    punti = np.array([[x * scala_px, -y * scala_px] for x, y in sagoma])
    punti -= punti.min(axis=0)
    return punti.astype(np.int32).reshape(-1, 1, 2)


MODELLO_DELTA = modello_contorno()


def maschera_non_terreno(frame, soglia=28.0):
    """Pixel che non sono prato: distanti dal colore mediano del fotogramma."""
    pulito = cv2.medianBlur(frame, 5)
    lab = cv2.cvtColor(pulito, cv2.COLOR_BGR2LAB).astype(np.float32)
    mediana = np.median(lab[::4, ::4].reshape(-1, 3), axis=0)
    distanza = np.linalg.norm(lab - mediana, axis=2)
    maschera = (distanza > soglia).astype(np.uint8) * 255
    nucleo = np.ones((3, 3), np.uint8)
    maschera = cv2.morphologyEx(maschera, cv2.MORPH_OPEN, nucleo)
    return cv2.morphologyEx(maschera, cv2.MORPH_CLOSE, nucleo)


def tocca_il_bordo(contorno, larghezza, altezza, margine=2):
    x, y, w, h = cv2.boundingRect(contorno)
    return (x <= margine or y <= margine
            or x + w >= larghezza - margine or y + h >= altezza - margine)


def caratteristiche(contorno):
    """Misure di forma invarianti a scala e rotazione."""
    area = cv2.contourArea(contorno)
    (_, _), (w, h), _ = cv2.minAreaRect(contorno)
    rettangolo = max(w * h, 1e-6)
    inviluppo = max(cv2.contourArea(cv2.convexHull(contorno)), 1e-6)
    momenti = cv2.moments(contorno)
    if momenti['m00'] > 0:
        centro = (momenti['m10'] / momenti['m00'], momenti['m01'] / momenti['m00'])
    else:
        x, y, bw, bh = cv2.boundingRect(contorno)
        centro = (x + bw / 2.0, y + bh / 2.0)
    return {
        'area': area,
        'estensione': area / rettangolo,
        'solidita': area / inviluppo,
        'allungamento': max(w, h) / max(min(w, h), 1e-6),
        'somiglianza': cv2.matchShapes(contorno, MODELLO_DELTA,
                                       cv2.CONTOURS_MATCH_I1, 0.0),
        'centro': centro,
    }


def disuniformita(luminosita, contorno):
    """Deviazione standard della luminosita dentro il contorno.

    Un oggetto vero e una superficie: dentro il suo contorno la luminosita e
    quasi costante. Il riflesso rumoroso della telecamera simulata e fatto di
    puntini bianchi su erba, e dentro un suo pezzo la luminosita salta. La
    misura non dipende dal colore dell'oggetto.
    """
    maschera = np.zeros(luminosita.shape, np.uint8)
    cv2.drawContours(maschera, [contorno], -1, 255, -1)
    maschera = cv2.erode(maschera, np.ones((3, 3), np.uint8))   # niente bordo
    if cv2.countNonZero(maschera) < 5:
        return 0.0
    _, deviazione = cv2.meanStdDev(luminosita, mask=maschera)
    return float(deviazione[0][0])


def nome_forma(misure):
    """Come appare una sagoma scartata, per il registro e l'immagine."""
    if misure['solidita'] < 0.8:
        return 'forma irregolare'
    if misure['estensione'] > 0.85:
        return 'rettangolo' if misure['allungamento'] > 1.3 else 'quadrato'
    return 'tondo'


def classifica(frame, px_per_m=None, soglia_terreno=28.0, tolleranza_area=2.5,
               estensione_massima=0.72, solidita_minima=0.62, area_minima_px=60.0,
               disuniformita_massima=12.0):
    """Il bersaglio nel fotogramma, e le esche scartate con il loro motivo.

    `px_per_m` e la scala a terra alla quota corrente; None se la quota non e
    nota, e allora la taglia non si giudica. Le soglie di default vengono dai
    fotogrammi veri del 26 novembre: il delta a 50 m misura estensione 0.64,
    solidita 0.97 e 237 px contro i 180 attesi, mentre i falsi positivi erano
    puntini nel riflesso rumoroso della telecamera, piu piccoli e frastagliati.
    Gli ultimi quindici, di forma plausibile per caso, avevano disuniformita
    fra 16 e 54; il delta vero 0. La solidita minima e scesa a 0.62 con lo
    Shahed realistico: la fusoliera che sporge davanti all'ala lascia due
    rientranze ai lati del muso, e a 50 m la sagoma intera vale 0.70-0.75.

    Restituisce (bersaglio, esche): bersaglio e un dizionario di misure con
    'contorno', oppure None; esche e una lista di dizionari con 'contorno' e
    'motivo'.
    """
    altezza, larghezza = frame.shape[:2]
    maschera = maschera_non_terreno(frame, soglia_terreno)
    luminosita = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    contorni, _ = cv2.findContours(maschera, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area_attesa = AREA_DELTA_M2 * px_per_m ** 2 if px_per_m else None

    accettati, esche = [], []
    for contorno in contorni:
        if cv2.contourArea(contorno) < area_minima_px:
            continue                        # rumore, non un oggetto
        if tocca_il_bordo(contorno, larghezza, altezza):
            continue                        # forma non nota per intero
        misure = caratteristiche(contorno)
        misure['contorno'] = contorno
        if area_attesa is not None and not (
                area_attesa / tolleranza_area <= misure['area']
                <= area_attesa * tolleranza_area):
            # Fuori taglia: non e un oggetto delle dimensioni del bersaglio.
            # Lo si segnala come esca solo se e almeno grande quanto un
            # quarto del bersaglio, altrimenti e un dettaglio del terreno.
            if misure['area'] >= area_attesa / tolleranza_area:
                misure['motivo'] = 'troppo grande'
                esche.append(misure)
            continue
        if misure['solidita'] < solidita_minima or misure['estensione'] > estensione_massima:
            misure['motivo'] = nome_forma(misure)
            esche.append(misure)
            continue
        misure['disuniformita'] = disuniformita(luminosita, contorno)
        if misure['disuniformita'] > disuniformita_massima:
            misure['motivo'] = 'riflesso, non un oggetto'
            esche.append(misure)
            continue
        accettati.append(misure)

    if not accettati:
        return None, esche
    # Fra piu triangoli vince quello piu simile al modello.
    accettati.sort(key=lambda m: m['somiglianza'])
    for altro in accettati[1:]:
        altro['motivo'] = 'triangolo meno simile'
        esche.append(altro)
    bersaglio = accettati[0]
    # Fiducia leggibile: 1 per un triangolo perfetto, 0 al limite accettato.
    bersaglio['fiducia'] = max(0.0, min(1.0, (estensione_massima - bersaglio['estensione'])
                                        / (estensione_massima - 0.5)))
    return bersaglio, esche


def disegna(frame, bersaglio, esche):
    """Annota il fotogramma: bersaglio in verde, esche in giallo con il motivo."""
    for esca in esche:
        cv2.drawContours(frame, [esca['contorno']], -1, (0, 220, 255), 1)
        x, y = (int(v) for v in esca['centro'])
        cv2.putText(frame, 'esca: ' + esca['motivo'], (x + 8, y + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 220, 255), 1, cv2.LINE_AA)
    if bersaglio is not None:
        cv2.drawContours(frame, [bersaglio['contorno']], -1, (0, 255, 0), 2)
        x, y = (int(v) for v in bersaglio['centro'])
        cv2.putText(frame, 'drone ala delta {:.2f}'.format(bersaglio['fiducia']),
                    (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1,
                    cv2.LINE_AA)
    return frame


def px_per_metro(larghezza_px, quota, tan_semi_fov):
    """Scala a terra in pixel per metro, o None se la quota non e utile."""
    if quota is None or quota < 2.0:
        return None
    return (larghezza_px / 2.0) / (quota * tan_semi_fov)
