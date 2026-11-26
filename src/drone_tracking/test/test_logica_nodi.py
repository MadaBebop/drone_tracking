"""Prove automatiche sulla logica dei nodi.

Non fanno volare nulla: verificano i percorsi di codice che in simulazione si
osservano male, perche richiedono di provocare un guasto (fermare il detector,
far tacere MAVROS) o di aspettare che scada una soglia. Sono le correzioni piu
facili da rompere in seguito senza accorgersene, ed e per questo che stanno qui.

    colcon test --packages-select drone_tracking
    colcon test-result --verbose

Il tempo non si puo far avanzare, quindi si riavvolgono gli istanti registrati
dai nodi: mettere l'ultimo messaggio "cinque secondi nel passato" equivale ad
aspettare cinque secondi senza riceverne.
"""
import math

import pytest
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String

from drone_tracking.controller_node import ControllerNode
from drone_tracking.detector_node import DetectorNode
from drone_tracking.gimbal_node import GimbalNode
from drone_tracking.gnss_denial_node import MODI, GnssDenialNode
from drone_tracking.mission_node import FaseMissione, MissionNode
from drone_tracking.sicurezza_node import SicurezzaNode
from drone_tracking.target_mover_node import (  # type: ignore
    FaseBersaglio, TargetMoverNode)
from drone_tracking.tracker_node import TrackerNode


@pytest.fixture(scope='module', autouse=True)
def contesto_ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def ora(nodo):
    return nodo.get_clock().now().nanoseconds / 1e9


def punto(x=0.0, y=0.0, z=0.0, t=None):
    """Un messaggio di posizione come lo pubblicano i nodi.

    Senza `t` resta senza marcatura, e chi lo riceve ripiega sull'ora
    d'arrivo: non e una scorciatoia della prova, e il caso da verificare
    quando un produttore non marca.
    """
    m = PointStamped()
    m.point.x, m.point.y, m.point.z = float(x), float(y), float(z)
    if t is not None:
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int((t - int(t)) * 1e9)
    return m


def controller_in_aggancio():
    """Controller pronto a inseguire: in volo, con posa e fase corrette."""
    nodo = ControllerNode()
    nodo.on_posa(PoseStamped())            # assetto piatto, yaw zero
    # Quota di crociera reale dello scenario. Non e un dettaglio: la zona
    # morta e in metri, e la stessa coordinata immagine vale meno metri di
    # errore piu si vola bassi. A 12 m — la quota della prima versione — un
    # bersaglio a un quinto di semicampo cadeva sotto soglia e il comando
    # usciva nullo, facendo fallire le prove sul coasting per un motivo che
    # con il coasting non c'entra nulla.
    nodo.on_altitudine(Float64(data=50.0))
    nodo.on_stato_missione(String(data=FaseMissione.AGGANCIO.value))
    return nodo


def test_compensazione_dassetto_lavora_sugli_angoli():
    """Se il bersaglio in immagine e solo l'effetto dell'assetto, l'errore e nullo.

    E la proprieta che distingue la correzione giusta da quella precedente, che
    divideva l'assetto per il semicampo in radianti e sovracorreggeva del 27%.
    """
    nodo = controller_in_aggancio()
    try:
        u = 0.3
        nodo.roll = math.atan(u * nodo.tan_semi_fov_o)
        nodo.pitch = 0.0
        nodo.on_tracked(punto(x=u, y=0.0, z=300.0))
        assert abs(nodo.cmd_corrente.linear.x) < 1e-6
        assert abs(nodo.cmd_corrente.linear.y) < 1e-6
    finally:
        nodo.destroy_node()


def test_compensazione_tiene_conto_del_gimbal():
    """Con il gimbal attivo l'assetto e gia compensato: non va sottratto due volte.

    E il difetto che ha fatto peggiorare l'inseguimento quando la sospensione
    cardanica e stata introdotta: due correzioni sullo stesso effetto, di cui
    la seconda con il segno rovesciato.
    """
    nodo = controller_in_aggancio()
    try:
        u = 0.25
        # Il corpo e inclinato, ma il giunto compensa esattamente: la
        # telecamera guarda dove guardava, quindi l'immagine dice il vero e
        # non va corretta. Un bersaglio al centro deve dare errore nullo.
        nodo.roll = 0.30
        nodo.gimbal_roll = -0.30
        nodo.pitch = 0.0
        nodo.gimbal_pitch = 0.0
        nodo.on_tracked(punto(x=0.0, y=0.0, z=300.0))
        assert abs(nodo.cmd_corrente.linear.y) < 1e-6
        assert abs(nodo.cmd_corrente.linear.x) < 1e-6

        # Gimbal in saturazione: resta un residuo, e quello va compensato.
        nodo.primo_aggancio = True
        nodo.roll = 0.60
        nodo.gimbal_roll = -0.45
        residuo = 0.15
        nodo.on_tracked(punto(x=math.tan(residuo) / nodo.tan_semi_fov_o,
                              y=0.0, z=300.0))
        assert abs(nodo.cmd_corrente.linear.y) < 1e-6, (
            'il residuo di saturazione deve essere ancora compensato')
    finally:
        nodo.destroy_node()


def controller_con_anticipo():
    """Controller con il termine di anticipo acceso.

    Il default e zero, perche misurato non conviene: le prove che verificano
    l'aritmetica del termine devono quindi accenderlo esplicitamente,
    altrimenti passerebbero perche il termine non viene calcolato affatto.
    """
    from rclpy.parameter import Parameter

    nodo = controller_in_aggancio()
    nodo.set_parameters([Parameter('k_anticipo', Parameter.Type.DOUBLE, 1.0)])
    return nodo


def riempi_finestra(nodo, quota, ripetizioni=None):
    """Porta la finestra della velocita a un numero di campioni sufficiente.

    La stima istantanea impostata sulle variabili del nodo viene inserita piu
    volte: la grandezza usata e la mediana, e sotto il minimo di campioni
    l'intero termine si disattiva.
    """
    for _ in range(ripetizioni or nodo.campioni_velocita_min):
        nodo._aggiorna_finestra_velocita(quota)


def test_anticipo_pareggia_la_velocita_del_bersaglio():
    """Con il drone fermo, l'anticipo vale la velocita stimata del bersaglio."""
    nodo = controller_con_anticipo()
    try:
        quota = 12.0
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_x = 0.0
        nodo.vel_stimata_y = 0.1          # unita normalizzate al secondo
        riempi_finestra(nodo, quota)
        avanti, laterale = nodo._anticipo()
        atteso = -0.1 * quota * nodo.tan_semi_fov_v
        assert abs(avanti - atteso) < 1e-9
        assert abs(laterale) < 1e-9
    finally:
        nodo.destroy_node()


def test_anticipo_si_disattiva_senza_i_dati_necessari():
    from rclpy.parameter import Parameter

    nodo = controller_con_anticipo()
    try:
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_y = 0.1

        # Stima del filtro non valida. E la sola condizione rimasta al
        # controllo: la validita dell'ingresso noto la verifica il tracker, che
        # semplicemente non pubblica una velocita che non sia quella propria
        # del bersaglio.
        nodo.vel_stimata_valida = False
        riempi_finestra(nodo, 12.0)
        assert nodo._anticipo() == (0.0, 0.0)

        # Un campione solo: sotto il minimo, la mediana non e affidabile.
        nodo.vel_stimata_valida = True
        nodo._aggiorna_finestra_velocita(12.0)
        assert len(nodo.finestra_velocita) == 1
        assert nodo._anticipo() == (0.0, 0.0)

        # Termine disattivato per scelta.
        riempi_finestra(nodo, 12.0)
        nodo.set_parameters([Parameter('k_anticipo', Parameter.Type.DOUBLE, 0.0)])
        assert nodo._anticipo() == (0.0, 0.0)
    finally:
        nodo.destroy_node()


def test_la_velocita_predetta_non_e_valida():
    """Durante la predizione la velocita non porta informazione nuova.

    Lo stato di velocita resta congelato all'ultimo valore stimato finche non
    arriva una misura. Pubblicarlo come valido significa spacciare per misure
    ripetute cio che e una sola misura ripetuta: chi ne fa una mediana la
    trova immobile, e il filtraggio si annulla proprio nei fotogrammi che
    precedono la perdita, gli unici in cui serve.

    La POSIZIONE predetta resta invece valida: e cio che tollera le
    micro-interruzioni dell'inseguimento.
    """
    nodo = tracker_con_velivolo()
    pubblicate = []
    nodo._pubblica_velocita = (
        lambda valida, istante=None: pubblicate.append(valida))
    try:
        nodo.on_detection(punto(x=0.1, y=0.1, z=100.0))   # acquisizione
        nodo.istante_vel_drone = ora(nodo)
        nodo.on_detection(punto(x=0.2, y=0.1, z=100.0))   # misura
        assert pubblicate[-1] is True, 'una misura deve valere una velocita'

        nodo.on_detection(punto(x=0.0, y=0.0, z=0.0))     # niente segnale
        assert pubblicate[-1] is False, (
            'la velocita predetta e stata pubblicata come valida')
    finally:
        nodo.destroy_node()


def test_velocita_impossibile_viene_rifiutata():
    """Una stima oltre il limite fisico non va troncata, va rifiutata.

    Misurato su quattordici perdite: tre stime valevano 41, 33 e 76 m/s contro
    un bersaglio che non supera i 15. Estrapolare 76 m/s per otto secondi manda
    il punto di ricerca a seicento metri dal vero; troncare a 25 lo manderebbe
    a duecento, sempre nella direzione sbagliata. Un valore impossibile non
    significa "circa quello", significa "non lo so", e la ricerca deve poterlo
    sapere.
    """
    nodo = controller_in_aggancio()
    try:
        quota = 50.0
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_x = 0.0
        # 2.0 unita normalizzate al secondo a 50 m di quota sono 75 m/s.
        nodo.vel_stimata_y = 2.0
        for _ in range(nodo.campioni_velocita_min):
            nodo._aggiorna_finestra_velocita(quota)
        assert nodo._velocita_bersaglio() is None, (
            'una velocita impossibile e stata accettata')

        # Sotto il limite la stessa strada deve invece produrre un valore.
        nodo.finestra_velocita = []
        nodo.vel_stimata_y = 0.2          # 7.5 m/s
        for _ in range(nodo.campioni_velocita_min):
            nodo._aggiorna_finestra_velocita(quota)
        assert nodo._velocita_bersaglio() is not None
    finally:
        nodo.destroy_node()


def test_la_velocita_stabilita_sopravvive_alla_fine_delle_misure():
    """Cessate le misure, la velocita resta utilizzabile per un tempo breve.

    I fotogrammi che precedono la perdita sono predizioni e non alimentano la
    finestra: senza memoria la velocita risulterebbe ignota proprio alla
    perdita, cioe nell'unico istante in cui la ricerca deve usarla. Misurato:
    con la sola esclusione delle predizioni la stima pubblicata alla perdita
    valeva (0.0, 0.0) e la ricerca smetteva di extrapolare.
    """
    nodo = controller_in_aggancio()
    try:
        quota = 50.0
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_x = 0.0
        nodo.vel_stimata_y = 0.2
        riempi_finestra(nodo, quota)
        stabilita = nodo._velocita_bersaglio()
        assert stabilita is not None

        # Le misure cessano: finestra vuota, come dopo qualche fotogramma di
        # sola predizione.
        nodo.finestra_velocita = []
        assert nodo._velocita_bersaglio() == stabilita, (
            'la velocita appena stabilita e stata dimenticata subito')

        # Passato il tempo di validita torna ignota, invece di restare vera
        # per sempre.
        avanti, laterale, istante = nodo.ultima_velocita_valida
        nodo.ultima_velocita_valida = (
            avanti, laterale, istante - nodo.validita_velocita_s - 1.0)
        assert nodo._velocita_bersaglio() is None
    finally:
        nodo.destroy_node()


def test_una_stima_impossibile_non_sostituisce_una_buona():
    """Il valore ricordato non viene aggiornato da una stima fuori dal fisico."""
    nodo = controller_in_aggancio()
    try:
        quota = 50.0
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_x = 0.0
        nodo.vel_stimata_y = 0.2                  # 7.5 m/s, plausibile
        riempi_finestra(nodo, quota)
        buona = nodo._velocita_bersaglio()

        nodo.finestra_velocita = []
        nodo.vel_stimata_y = 2.0                  # 75 m/s, impossibile
        riempi_finestra(nodo, quota)
        assert nodo._velocita_bersaglio() == buona, (
            'una stima impossibile ha sostituito quella buona')
    finally:
        nodo.destroy_node()


def test_la_mediana_scarta_le_inversioni_di_direzione():
    """Una direzione che si inverte fra fotogrammi non deve sopravvivere.

    E la situazione misurata prima di ogni perdita: il bersaglio scivola al
    bordo dell'inquadratura mentre il velivolo manovra, e la sua posizione
    nell'immagine oscilla da un lato all'altro. La velocita istantanea segue
    l'oscillazione, la mediana no.
    """
    nodo = controller_in_aggancio()
    try:
        quota = 50.0
        nodo.vel_stimata_valida = True
        nodo.vel_stimata_x = 0.0

        # Sette campioni: cinque di un moto coerente e due che lo negano.
        for valore in (0.1, 0.1, -0.4, 0.1, 0.1, 0.5, 0.1):
            nodo.vel_stimata_y = valore
            nodo._aggiorna_finestra_velocita(quota)

        avanti, _ = nodo._velocita_bersaglio()
        atteso = -0.1 * quota * nodo.tan_semi_fov_v
        assert abs(avanti - atteso) < 1e-6, (
            'la mediana ha seguito le inversioni: %.2f invece di %.2f'
            % (avanti, atteso))
    finally:
        nodo.destroy_node()


def test_coasting_smorza_invece_di_azzerare():
    nodo = controller_in_aggancio()
    try:
        nodo.on_tracked(punto(x=0.3, y=0.2, z=300.0))
        base = nodo.cmd_corrente.linear.x
        assert abs(base) > 0.1, 'il comando di partenza deve essere non nullo'

        nodo.on_tracked(punto(x=0.0, y=0.0, z=0.0))
        # Tolleranza larga: fra la perdita e questa riga passano microsecondi di
        # orologio reale, che la rampa di smorzamento conta comunque.
        assert abs(nodo._comando_da_pubblicare().linear.x - base) < 0.05

        # Meta della rampa trascorsa: comando dimezzato.
        nodo.istante_perdita_vista = ora(nodo) - nodo.durata_coasting_s / 2
        assert abs(abs(nodo._comando_da_pubblicare().linear.x)
                   - abs(base) / 2) < 0.05

        # Rampa esaurita: comando nullo.
        nodo.istante_perdita_vista = ora(nodo) - nodo.durata_coasting_s - 0.1
        assert nodo._comando_da_pubblicare().linear.x == 0.0
    finally:
        nodo.destroy_node()


def test_guardia_fov_passa_al_coasting():
    """Una stima fuori campo non viene inseguita, ma non azzera il comando.

    E la situazione tipica di una fuga veloce: il bersaglio scivola al bordo
    poco prima di sparire, e azzerare li svuoterebbe il coasting.
    """
    nodo = controller_in_aggancio()
    try:
        nodo.on_tracked(punto(x=0.4, y=0.3, z=300.0))
        base = nodo.cmd_corrente.linear.x
        nodo.on_tracked(punto(x=1.5, y=0.3, z=300.0))
        assert nodo.istante_perdita_vista is not None
        assert abs(nodo._comando_da_pubblicare().linear.x) > 0.9 * abs(base)
    finally:
        nodo.destroy_node()


def test_watchdog_azzera_e_segnala():
    nodo = controller_in_aggancio()
    try:
        nodo.on_tracked(punto(x=0.3, y=0.2, z=300.0))
        nodo.pubblica_velocita_continua()
        assert nodo._ingressi_scaduti() == []

        # Tutti gli ingressi zittiti da cinque secondi.
        adesso = ora(nodo)
        nodo.istante_tracked = adesso - 5.0
        nodo.istante_posa = adesso - 5.0
        nodo.istante_quota = adesso - 5.0
        scaduti = nodo._ingressi_scaduti()
        assert len(scaduti) == 3

        nodo.pubblica_velocita_continua()
        assert nodo.cmd_corrente.linear.x == 0.0
        assert nodo.cmd_corrente.linear.y == 0.0
    finally:
        nodo.destroy_node()


def test_parametro_si_aggiorna_a_caldo():
    """`ros2 param set` deve arrivare all'attributo, non solo al parametro.

    Prima i parametri venivano letti una volta sola nel costruttore: un set a
    runtime cambiava un valore che nessuno rileggeva, e una scansione di
    velocita di fuga ha misurato tre volte la stessa configurazione credendo di
    variarla. La callback in parametri.py chiude quel buco, e questa prova
    impedisce che si riapra.
    """
    from rclpy.parameter import Parameter

    nodo = ControllerNode()
    try:
        nodo.set_parameters([Parameter('kp_x', Parameter.Type.DOUBLE, 3.3)])
        assert abs(nodo.kp_x - 3.3) < 1e-9
        nodo.set_parameters([Parameter('vel_max', Parameter.Type.DOUBLE, 7.5)])
        assert abs(nodo.vel_max - 7.5) < 1e-9
    finally:
        nodo.destroy_node()


def tracker_con_velivolo(avanti=0.0, laterale=0.0, quota=50.0):
    """Tracker che conosce il moto del velivolo, quindi applica l'ingresso noto.

    Senza questi valori il filtro non puo sapere quanta parte dello spostamento
    d'immagine sia sua, e allora non applica l'ingresso e non pubblica la
    velocita: e il comportamento prudente, non un caso da aggirare nelle prove.
    """
    nodo = TrackerNode()
    nodo.yaw = 0.0
    nodo.vel_drone = (avanti, laterale)
    nodo.istante_vel_drone = ora(nodo)
    nodo.quota = quota
    return nodo


def test_il_dt_viene_dagli_istanti_non_dall_arrivo():
    """Due misure distanti mezzo secondo, consegnate una dopo l'altra.

    Prima di marcare i messaggi, il filtro avrebbe letto un dt di pochi
    microsecondi — il tempo fra le due chiamate — e attribuito alla dinamica
    del bersaglio un salto che era solo trasporto accumulato.
    """
    nodo = tracker_con_velivolo()
    try:
        t0 = 1000.0
        nodo.on_detection(punto(x=0.1, y=0.1, z=100.0, t=t0))
        nodo.on_detection(punto(x=0.2, y=0.1, z=100.0, t=t0 + 0.5))
        assert abs(nodo.evoluzione_stato[0, 2] - 0.5) < 1e-3, (
            'il dt non viene dagli istanti dichiarati')
    finally:
        nodo.destroy_node()


def test_la_stima_pubblicata_e_portata_ad_adesso():
    """Il filtro stima dov'era il bersaglio; chi insegue vuole dov'e.

    Lo stato si riferisce all'istante dell'otturatore. Pubblicarlo tale e
    quale significa comandare verso un punto vecchio quanto la catena di
    percezione: un errore costante e direzionale, che non si media via e che
    il NIS non puo vedere.
    """
    nodo = tracker_con_velivolo()
    nodo.pub = Raccoglitore()
    try:
        nodo.stato_stimato[0, 0] = 0.10
        nodo.stato_stimato[1, 0] = 0.0
        nodo.stato_stimato[2, 0] = 1.0   # unita normalizzate al secondo
        nodo.stato_stimato[3, 0] = 0.0
        eta = 0.2
        nodo._pubblica_posizione(300.0, ora(nodo) - eta)
        pubblicato = nodo.pub.messaggi[-1].point.x
        assert abs(pubblicato - (0.10 + 1.0 * eta)) < 0.02, (
            'la stima non e stata portata avanti: pubblicato {:.3f}'.format(
                pubblicato))
    finally:
        nodo.destroy_node()


def test_l_estrapolazione_ha_un_tetto():
    """Una misura vecchia non autorizza a inventare.

    Estrapolare moltiplica l'errore sulla velocita per il tempo: oltre il
    tetto si aggiungerebbe piu incertezza di quanto ritardo si toglie. Meglio
    una stima dichiaratamente vecchia che una recente e inventata.
    """
    nodo = tracker_con_velivolo()
    nodo.pub = Raccoglitore()
    try:
        nodo.stato_stimato[0, 0] = 0.0
        nodo.stato_stimato[2, 0] = 1.0
        nodo._pubblica_posizione(300.0, ora(nodo) - 5.0)
        pubblicato = nodo.pub.messaggi[-1].point.x
        assert pubblicato <= nodo.eta_massima_s + 1e-6, (
            'estrapolati 5 s: {:.3f}'.format(pubblicato))
    finally:
        nodo.destroy_node()


def test_senza_marcatura_il_filtro_ripiega_sull_arrivo():
    """Un produttore che non marca non deve far cadere il filtro.

    Il ripiego e il comportamento vecchio, cioe l'ora d'arrivo: peggiore, ma
    definito, e dichiarato a chi legge i registri invece che silenzioso.
    """
    nodo = tracker_con_velivolo()
    try:
        nodo.on_detection(punto(x=0.1, y=0.1, z=100.0))
        nodo.on_detection(punto(x=0.12, y=0.1, z=100.0))
        assert nodo.bersaglio_acquisito, 'il filtro non regge un messaggio non marcato'
        assert nodo.ultimo_istante is not None
    finally:
        nodo.destroy_node()


def test_ingresso_noto_scarta_il_moto_del_velivolo():
    """Bersaglio fermo, velivolo che avanza: la velocita stimata resta nulla.

    E la proprieta che distingue questo filtro da quello di prima. Un bersaglio
    immobile scivola comunque nell'immagine mentre il velivolo trasla, e senza
    ingresso noto il filtro attribuisce quello scorrimento al bersaglio. Qui il
    velivolo fa 10 m/s in avanti a 50 m di quota: il bersaglio arretra
    nell'immagine di 10*dt/(quota*TAN_V) a ogni campione, e il filtro deve
    riconoscere che il movimento e suo.
    """
    dt, avanti = 0.1, 10.0
    passo = avanti * dt / (50.0 * 0.750)

    nodo = tracker_con_velivolo(avanti=avanti)
    try:
        for i in range(15):
            nodo.ultimo_istante = ora(nodo) - dt
            nodo.istante_vel_drone = ora(nodo)
            nodo.on_detection(punto(x=0.0, y=passo * i, z=300.0))
        vy = float(nodo.stato_stimato[3].item())
        assert abs(vy) < 0.05, (
            'il filtro attribuisce al bersaglio il moto del velivolo: %.3f' % vy)
    finally:
        nodo.destroy_node()

    # Controprova: senza conoscere il moto del velivolo, la stessa sequenza
    # produce una velocita pari allo scorrimento, cioe la diagnosi sbagliata.
    cieco = TrackerNode()
    try:
        for i in range(15):
            cieco.ultimo_istante = ora(cieco) - dt
            cieco.on_detection(punto(x=0.0, y=passo * i, z=300.0))
        vy = float(cieco.stato_stimato[3].item())
        assert vy > 0.1, 'controprova non significativa: %.3f' % vy
    finally:
        cieco.destroy_node()


def test_senza_moto_del_velivolo_la_velocita_non_si_pubblica():
    """Senza ingresso noto la velocita di stato torna relativa.

    E una grandezza diversa da quella promessa, e chi la legge non ha modo di
    accorgersene: meglio tacere che cambiare significato di nascosto.
    """
    nodo = TrackerNode()
    pubblicate = []
    nodo._pubblica_velocita = (
        lambda valida, istante=None: pubblicate.append(valida))
    try:
        nodo.on_detection(punto(x=0.1, y=0.1, z=100.0))
        nodo.ultimo_istante = ora(nodo) - 0.1
        nodo.on_detection(punto(x=0.12, y=0.1, z=100.0))
        assert pubblicate[-1] is False
    finally:
        nodo.destroy_node()


def test_misura_implausibile_viene_rifiutata():
    """Un valore anomalo va scartato, non pesato.

    Il disturbo non e gaussiano — il 30% dei messaggi e una perdita totale e il
    resto porta rumore con deviazione 0.3, quindici metri al suolo — e un
    filtro gaussiano senza rifiuto non ha modo di distinguere una misura
    sorprendente da una informativa: la media semplicemente.
    """
    nodo = tracker_con_velivolo()
    nis = []
    nodo.pub_nis = Raccoglitore()
    try:
        for i in range(20):
            nodo.ultimo_istante = ora(nodo) - 0.1
            nodo.istante_vel_drone = ora(nodo)
            nodo.on_detection(punto(x=0.0, y=0.0, z=300.0))
        prima = float(nodo.stato_stimato[0].item())

        nodo.ultimo_istante = ora(nodo) - 0.1
        nodo.istante_vel_drone = ora(nodo)
        nodo.on_detection(punto(x=0.9, y=0.0, z=300.0))   # salto impossibile
        dopo = float(nodo.stato_stimato[0].item())

        assert nodo.rifiuti_consecutivi == 1, 'la misura non e stata rifiutata'
        assert abs(dopo - prima) < 0.05, (
            'lo stato ha seguito il valore anomalo: %.3f -> %.3f' % (prima, dopo))
        nis = [m.data for m in nodo.pub_nis.messaggi]
        assert nis[-1] > nodo.soglia_gating, (
            'il NIS non segnala la sorpresa: %.2f' % nis[-1])
    finally:
        nodo.destroy_node()


def test_il_gating_scarta_un_valore_isolato_ma_segue_un_trasferimento():
    """Rifiutare una volta, poi seguire: e la differenza fra i due casi.

    Un valore anomalo isolato va scartato; un bersaglio che si e davvero
    spostato va inseguito. Il filtro distingue i due casi senza saperne nulla:
    rifiutando non corregge, quindi la covarianza cresce, e alla misura
    successiva il varco si e allargato abbastanza da lasciarla passare se
    insiste. Misurato: NIS 10.4 al primo salto, 8.7 al secondo con la soglia a
    9.21.
    """
    nodo = tracker_con_velivolo()
    try:
        for i in range(20):
            nodo.ultimo_istante = ora(nodo) - 0.1
            nodo.istante_vel_drone = ora(nodo)
            nodo.on_detection(punto(x=0.0, y=0.0, z=300.0))

        nodo.ultimo_istante = ora(nodo) - 0.1
        nodo.istante_vel_drone = ora(nodo)
        nodo.on_detection(punto(x=0.9, y=0.0, z=300.0))
        assert nodo.rifiuti_consecutivi == 1, 'il primo salto non e stato scartato'
        assert abs(float(nodo.stato_stimato[0].item())) < 0.05, (
            'lo stato ha seguito un valore isolato')

        for i in range(6):
            nodo.ultimo_istante = ora(nodo) - 0.1
            nodo.istante_vel_drone = ora(nodo)
            nodo.on_detection(punto(x=0.9, y=0.0, z=300.0))
        assert abs(float(nodo.stato_stimato[0].item()) - 0.9) < 0.15, (
            'il filtro non ha seguito un trasferimento che insiste: %.3f'
            % nodo.stato_stimato[0].item())
    finally:
        nodo.destroy_node()


def test_dopo_troppi_rifiuti_il_filtro_riacquisisce():
    """Rifiutare per sempre e il modo silenzioso di divergere.

    La crescita della covarianza di solito riapre il varco da sola, quindi
    questo paracadute non si vede quasi mai: per verificarlo si stringe la
    soglia al punto che nessuna crescita possa riaprirla. Senza, un filtro che
    scarta ogni misura resterebbe convinto di sapere dove sia il bersaglio, e
    nessuno se ne accorgerebbe.
    """
    nodo = tracker_con_velivolo()
    try:
        nodo.on_detection(punto(x=0.0, y=0.0, z=300.0))   # acquisizione
        nodo.soglia_gating = 1e-9                         # varco impossibile

        for i in range(nodo.max_rifiuti + 1):
            nodo.ultimo_istante = ora(nodo) - 0.1
            nodo.istante_vel_drone = ora(nodo)
            nodo.on_detection(punto(x=0.9, y=0.0, z=300.0))

        assert abs(float(nodo.stato_stimato[0].item()) - 0.9) < 1e-6, (
            'il filtro non e ripartito dalla misura')
        assert nodo.rifiuti_consecutivi == 0
    finally:
        nodo.destroy_node()


def test_matrice_Q_scala_con_dt():
    nodo = TrackerNode()
    try:
        import numpy as np

        Q1 = nodo._matrice_Q(0.1)
        Q2 = nodo._matrice_Q(0.2)
        # Termine di velocita lineare in dt, posizione con dt^3.
        assert abs(Q2[2, 2] / Q1[2, 2] - 2.0) < 1e-4
        assert abs(Q2[0, 0] / Q1[0, 0] - 8.0) < 1e-3
        # Termini incrociati presenti e simmetrici.
        assert Q1[0, 2] > 0
        assert abs(Q1[0, 2] - Q1[2, 0]) < 1e-9
        # Una matrice di covarianza non puo avere autovalori negativi.
        assert all(v >= -1e-9 for v in np.linalg.eigvalsh(Q1))
    finally:
        nodo.destroy_node()


def test_velocita_stimata_segue_il_moto_reale():
    """Con un bersaglio a velocita costante la stima deve avvicinarla.

    Lo smorzamento ad hoc rimosso (0.6 per ogni correzione) si componeva: dopo
    dieci aggiornamenti la velocita stimata era lo 0.6% di quella vera, e
    questa prova sarebbe fallita di due ordini di grandezza.
    """
    nodo = TrackerNode()
    try:
        passo = 0.05      # unita normalizzate per campione
        dt = 0.1          # secondi fra due campioni  -> 0.5 u/s
        for i in range(15):
            nodo.ultimo_istante = ora(nodo) - dt
            nodo.on_detection(punto(x=passo * i, y=0.0, z=300.0))
        vx = float(nodo.stato_stimato[2].item())
        assert 0.2 < vx < 0.8, 'velocita stimata fuori scala: %.3f' % vx
    finally:
        nodo.destroy_node()


def test_predizione_estrapola_durante_la_perdita():
    nodo = TrackerNode()
    try:
        for i in range(10):
            nodo.ultimo_istante = ora(nodo) - 0.1
            nodo.on_detection(punto(x=0.05 * i, y=0.0, z=300.0))
        prima = float(nodo.stato_stimato[0].item())
        nodo.ultimo_istante = ora(nodo) - 0.1
        nodo.on_detection(punto(x=0.0, y=0.0, z=0.0))   # segnale assente
        dopo = float(nodo.stato_stimato[0].item())
        assert dopo > prima, 'la predizione deve avanzare, non restare ferma'
    finally:
        nodo.destroy_node()


class Raccoglitore:
    """Publisher finto: raccoglie i messaggi invece di spedirli.

    Serve perche il comando al gimbal e un'uscita, e un'uscita si verifica
    leggendola: senza questo si potrebbe solo controllare che il nodo non
    sollevi eccezioni, che non e la stessa cosa.
    """

    def __init__(self):
        self.messaggi = []

    def publish(self, msg):
        self.messaggi.append(msg)


def gimbal_con_raccoglitori():
    nodo = GimbalNode()
    nodo.pub_roll = Raccoglitore()
    nodo.pub_pitch = Raccoglitore()
    return nodo


def test_gimbal_comanda_l_opposto_dell_assetto():
    """La rotazione del giunto deve annullare quella del corpo.

    Se il segno fosse invertito l'accoppiamento fra assetto e inquadratura
    raddoppierebbe invece di annullarsi, ed e un errore che in volo si vede
    solo come "il gimbal peggiora le cose".
    """
    nodo = gimbal_con_raccoglitori()
    try:
        nodo.roll = 0.20
        nodo.pitch = -0.15
        nodo.istante_posa = ora(nodo)
        nodo.comanda()
        assert abs(nodo.pub_roll.messaggi[-1].data + 0.20) < 1e-9
        assert abs(nodo.pub_pitch.messaggi[-1].data - 0.15) < 1e-9
    finally:
        nodo.destroy_node()


def test_gimbal_satura_al_limite_del_giunto():
    nodo = gimbal_con_raccoglitori()
    try:
        nodo.roll = 1.4          # ben oltre i 45 gradi del giunto
        nodo.pitch = -1.4
        nodo.istante_posa = ora(nodo)
        nodo.comanda()
        assert abs(nodo.pub_roll.messaggi[-1].data + nodo.limite_rad) < 1e-9
        assert abs(nodo.pub_pitch.messaggi[-1].data - nodo.limite_rad) < 1e-9
    finally:
        nodo.destroy_node()


def test_gimbal_disabilitato_comanda_zero():
    """Con la stabilizzazione spenta i giunti vanno tenuti a zero.

    E il modo in cui si ottiene la configurazione di riferimento: stesso
    velivolo, stesse masse, telecamera che si comporta come se fosse fissa.
    """
    from rclpy.parameter import Parameter

    nodo = gimbal_con_raccoglitori()
    try:
        nodo.set_parameters([Parameter('abilitato', Parameter.Type.BOOL, False)])
        nodo.roll = 0.3
        nodo.istante_posa = ora(nodo)
        nodo.comanda()
        assert nodo.pub_roll.messaggi[-1].data == 0.0
        assert nodo.pub_pitch.messaggi[-1].data == 0.0
    finally:
        nodo.destroy_node()


def test_gimbal_senza_posa_non_comanda():
    nodo = gimbal_con_raccoglitori()
    try:
        nodo.istante_posa = None
        nodo.comanda()
        assert nodo.pub_roll.messaggi == []

        # Posa vecchia di cinque secondi: vale come assente.
        nodo.istante_posa = ora(nodo) - 5.0
        nodo.comanda()
        assert nodo.pub_roll.messaggi == []
    finally:
        nodo.destroy_node()


def test_gnss_non_attacca_prima_dell_avvio():
    """Arming e decollo hanno bisogno di un fix valido.

    Negare il GPS a terra farebbe fallire il decollo per un motivo che non ha
    niente a che vedere con l'esperimento, e il fallimento sarebbe facile da
    attribuire al controllo invece che al banco di prova.
    """
    nodo = GnssDenialNode()
    try:
        nodo.fase_missione = FaseMissione.ATTESA.value
        nodo.aggiorna()
        assert nodo.attivo is False

        nodo.fase_missione = FaseMissione.PATTUGLIAMENTO.value
        nodo.aggiorna()
        assert nodo.attivo is True

        # Ritorno in ATTESA: l'attacco va rimosso, non lasciato attivo.
        nodo.fase_missione = FaseMissione.ATTESA.value
        nodo.aggiorna()
        assert nodo.attivo is False
    finally:
        nodo.destroy_node()


def test_gnss_ogni_modo_ha_un_valore_di_riposo_distinto():
    for modo, (nome, attacco, riposo) in MODI.items():
        assert nome.startswith('SIM_'), modo
        assert attacco != riposo, modo


def immagine_con_rosso(larghezza_px, altezza_px, dimensione=(640, 480)):
    """Fotogramma nero con un rettangolo rosso al centro, delle dimensioni date."""
    import numpy as np
    w, h = dimensione
    frame = np.zeros((h, w, 3), dtype=np.uint8)
    x0 = w // 2 - larghezza_px // 2
    y0 = h // 2 - altezza_px // 2
    frame[y0:y0 + altezza_px, x0:x0 + larghezza_px] = (0, 0, 255)   # BGR
    return frame


def detector_in_volo(quota=50.0):
    nodo = DetectorNode()
    # Queste prove riguardano il ripiego a colore; la sagoma ha le sue in
    # test_riconoscimento.py.
    nodo.modalita_rilevamento = 'colore'
    nodo.fase_missione = FaseMissione.PATTUGLIAMENTO.value
    nodo.quota = quota
    nodo.target_pub = Raccoglitore()
    nodo.debug_pub = Raccoglitore()
    return nodo


def _rileva(nodo, larghezza_px, altezza_px):
    frame = immagine_con_rosso(larghezza_px, altezza_px)
    nodo.on_image(nodo.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
    return nodo.target_pub.messaggi[-1]


def test_rilevatore_accetta_un_bersaglio_della_taglia_giusta():
    """A 50 m un veicolo di 4x2 m occupa ~330 px quadrati: quello va accettato."""
    nodo = detector_in_volo(quota=50.0)
    try:
        msg = _rileva(nodo, 26, 13)
        assert msg.point.z > 0.0, 'bersaglio della taglia attesa rifiutato'
        assert abs(msg.point.x) < 0.05 and abs(msg.point.y) < 0.05, 'centro sbagliato'
    finally:
        nodo.destroy_node()


def test_rilevatore_scarta_un_rosso_troppo_grande():
    """Un tetto rosso non e un veicolo, e la quota lo dice.

    A 50 m il bersaglio deve occupare ~330 px quadrati: ventimila sono sessanta
    volte tanto. Prima veniva accettato, perche l'unico controllo era una soglia
    minima e nulla impediva a un contorno enorme di superarla.
    """
    nodo = detector_in_volo(quota=50.0)
    try:
        msg = _rileva(nodo, 200, 100)
        assert msg.point.z == 0.0, 'blob da 20000 px accettato come bersaglio'
    finally:
        nodo.destroy_node()


def test_rilevatore_scarta_il_rumore_piccolo():
    nodo = detector_in_volo(quota=50.0)
    try:
        msg = _rileva(nodo, 5, 5)
        assert msg.point.z == 0.0
    finally:
        nodo.destroy_node()


def test_senza_quota_il_rilevatore_non_giudica_la_taglia():
    """Senza quota la taglia attesa non e calcolabile, e si accetta.

    Scartare per ignoranza sarebbe peggio: al decollo e nei primi istanti la
    quota non e ancora arrivata, e un rilevamento valido non va buttato solo
    perche non lo si sa verificare.
    """
    nodo = detector_in_volo(quota=None)
    try:
        msg = _rileva(nodo, 200, 100)
        assert msg.point.z > 0.0, 'scartato senza poter giudicare'
    finally:
        nodo.destroy_node()


def test_la_taglia_attesa_cala_col_quadrato_della_quota():
    """Raddoppiando la quota il bersaglio deve apparire quattro volte piu piccolo."""
    nodo = detector_in_volo(quota=50.0)
    try:
        a50 = nodo._area_attesa(640)
        nodo.quota = 100.0
        a100 = nodo._area_attesa(640)
        assert abs(a50 / a100 - 4.0) < 0.01, 'la legge 1/h^2 non e rispettata'
    finally:
        nodo.destroy_node()


def test_a_ritardo_zero_il_rilevamento_esce_subito():
    """Il percorso normale non deve passare da nessuna coda."""
    nodo = detector_in_volo(quota=50.0)
    try:
        assert nodo.ritardo_s == 0.0
        _rileva(nodo, 26, 13)
        assert len(nodo.target_pub.messaggi) == 1
        assert not nodo.coda_ritardo
    finally:
        nodo.destroy_node()


def test_la_latenza_iniettata_trattiene_il_rilevamento():
    """Con la latenza accesa il rilevamento esce dopo, non subito.

    Serve a misurare quanto costa un ritardo che in simulazione non esiste e su
    hardware vale 50-150 ms: a 20 m/s sono uno-tre metri di errore sistematico,
    sempre nella stessa direzione.
    """
    nodo = detector_in_volo(quota=50.0)
    try:
        nodo.ritardo_s = 0.2
        frame = immagine_con_rosso(26, 13)
        nodo.on_image(nodo.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
        assert not nodo.target_pub.messaggi, 'pubblicato senza attendere'
        assert len(nodo.coda_ritardo) == 1

        # Il tempo non si puo far avanzare: si riavvolge l'istante di scadenza,
        # che equivale ad aspettare.
        quando, msg = nodo.coda_ritardo[0]
        nodo.coda_ritardo[0] = (quando - 1.0, msg)
        nodo._svuota_coda()
        assert len(nodo.target_pub.messaggi) == 1
        assert not nodo.coda_ritardo
    finally:
        nodo.destroy_node()


def sicurezza_in_volo(x=0.0, y=0.0, quota=50.0, carica=1.0):
    """Nodo di sicurezza con il velivolo in volo operativo entro i limiti."""
    nodo = SicurezzaNode()
    nodo.posizione = (x, y)
    nodo.quota = quota
    nodo.carica = carica
    nodo.modo_volo = 'GUIDED'
    # Telemetria fresca e velivolo armato: e la condizione normale in volo, e
    # senza di essa il controllo sull eta dei dati non sarebbe mai esercitato
    # dalle prove che seguono.
    nodo.armato = True
    nodo.istante_posa = ora(nodo)
    nodo.controlla()          # porta il nodo in quota operativa
    return nodo


def test_sicurezza_rientro_comandato_blocca_come_un_limite():
    """Il rientro chiesto dall'operatore passa dalla stessa strada dei limiti.

    Se fosse solo un cambio di modo, missione e controllo continuerebbero a
    spingere setpoint e a ogni ritorno in GUIDED il drone ripartirebbe.
    """
    nodo = sicurezza_in_volo()
    try:
        nodo.on_rientro(Bool(data=False))
        assert not nodo.bloccato
        nodo.on_rientro(Bool(data=True))
        assert nodo.bloccato
        assert 'rientro' in nodo.motivo
        # Il controllo periodico non lo scioglie: serve un reset esplicito.
        nodo.controlla()
        assert nodo.bloccato
    finally:
        nodo.destroy_node()


def test_sicurezza_ferma_oltre_il_confine():
    """Un bersaglio che fugge verso l'orizzonte non va inseguito all'infinito.

    Senza questo limite il velivolo lo seguiva finche aveva corrente, ed e il
    difetto che rendeva il progetto inadatto a volare davvero.
    """
    nodo = sicurezza_in_volo()
    try:
        nodo.controlla()
        assert not nodo.bloccato

        nodo.posizione = (nodo.raggio_max + 10.0, 0.0)
        nodo.controlla()
        assert nodo.bloccato
        assert 'confine' in nodo.motivo
    finally:
        nodo.destroy_node()


def test_sicurezza_ferma_oltre_il_tetto_di_quota():
    nodo = sicurezza_in_volo()
    try:
        nodo.quota = nodo.quota_max + 1.0
        nodo.controlla()
        assert nodo.bloccato and 'tetto' in nodo.motivo
    finally:
        nodo.destroy_node()


def test_sicurezza_ferma_con_la_batteria_scarica():
    nodo = sicurezza_in_volo()
    try:
        nodo.carica = nodo.batteria_min - 0.05
        nodo.controlla()
        assert nodo.bloccato and 'batteria' in nodo.motivo
    finally:
        nodo.destroy_node()


def test_carica_non_nota_non_e_carica_scarica():
    """MAVROS riporta -1 quando la carica non si misura.

    Confonderlo con lo zero fermerebbe ogni volo su un velivolo che non
    riporta la percentuale, cioe trasformerebbe una rete di sicurezza in un
    impedimento.
    """
    nodo = sicurezza_in_volo()
    try:
        from sensor_msgs.msg import BatteryState
        nodo.on_batteria(BatteryState(percentage=-1.0))
        assert nodo.carica is None
        nodo.controlla()
        assert not nodo.bloccato
    finally:
        nodo.destroy_node()


def test_durante_il_decollo_la_quota_bassa_non_e_una_violazione():
    """Salendo, il velivolo e sotto il minimo perche ci sta arrivando.

    Difetto trovato in volo, non a banco: la prova precedente verificava la
    quota a ZERO — a terra — e passava, mentre a 1 m in salita il nodo
    comandava RTL e abortiva il decollo. Il minimo non significa «mai sotto
    cinque metri» ma «non scendere sotto cinque metri mentre operi».
    """
    nodo = SicurezzaNode()
    try:
        nodo.posizione = (0.0, 0.0)
        nodo.carica = 1.0
        nodo.modo_volo = 'GUIDED'
        for quota in (0.0, 0.5, 1.0, 3.0, 4.9):
            nodo.quota = quota
            nodo.controlla()
            assert not nodo.bloccato, 'bloccato a %.1f m durante la salita' % quota
    finally:
        nodo.destroy_node()


def test_scendere_sotto_il_minimo_dopo_esserci_stati_e_una_violazione():
    """Raggiunta la quota operativa, scendere sotto il minimo va fermato."""
    nodo = sicurezza_in_volo(quota=50.0)
    try:
        assert nodo.in_quota_operativa
        nodo.quota = 2.0
        nodo.controlla()
        assert nodo.bloccato and 'minimo' in nodo.motivo
    finally:
        nodo.destroy_node()


def test_una_discesa_comandata_non_e_una_violazione():
    """Fuori da GUIDED la quota la comanda qualcun altro: RTL, LAND, il pilota.

    Intervenire li significherebbe contrastare un atterraggio voluto.
    """
    nodo = sicurezza_in_volo(quota=50.0)
    try:
        nodo.modo_volo = 'LAND'
        nodo.quota = 2.0
        nodo.controlla()
        assert not nodo.bloccato
    finally:
        nodo.destroy_node()


def test_il_blocco_non_cade_da_solo():
    """Rientrare nel confine non basta a riprendere l'inseguimento.

    Se il blocco cadesse appena il velivolo torna dentro, la missione
    riprenderebbe a inseguire e lo riporterebbe fuori: un ciclo che entra e
    esce dal confine invece di fermarsi. Si sgancia solo con un reset
    esplicito, che e una decisione di chi comanda.
    """
    nodo = sicurezza_in_volo()
    try:
        nodo.posizione = (nodo.raggio_max + 10.0, 0.0)
        nodo.controlla()
        assert nodo.bloccato

        nodo.posizione = (0.0, 0.0)
        nodo.controlla()
        assert nodo.bloccato, 'il blocco e caduto da solo'

        nodo.on_reset(Bool(data=True))
        assert not nodo.bloccato
    finally:
        nodo.destroy_node()


def mission_in_aggancio():
    nodo = MissionNode()
    posa = PoseStamped()
    posa.pose.position.x = 20.0
    posa.pose.position.y = 20.0
    posa.pose.position.z = 50.0
    nodo.on_position(posa)
    nodo.fase = FaseMissione.AGGANCIO
    nodo.bersaglio_agganciato = True
    return nodo


def stima_bersaglio(x, y, vx, vy, valida=True):
    """Messaggio di stima come lo pubblica il controllo."""
    msg = Odometry()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.twist.twist.linear.x = vx
    msg.twist.twist.linear.y = vy
    msg.twist.covariance[0] = 1.0 if valida else 0.0
    return msg


def rilevamento(visto):
    """Messaggio del rilevatore. La convenzione e l'area: z a zero, niente."""
    return punto(x=0.1, y=0.1, z=120.0 if visto else 0.0)


def test_riaggancio_non_scatta_sulla_predizione_del_filtro():
    """Un lampo di un fotogramma non deve valere un riaggancio.

    Misurato: con la ricerca direzionale il drone arriva abbastanza vicino da
    far comparire il bersaglio nell'angolo dell'inquadratura per uno o due
    fotogrammi. Il filtro resta poi valido per `soglia_perdita` fotogrammi
    anche senza altre misure, e la missione, contando quelli, dichiarava il
    riaggancio: ne uscivano agganci di quattro secondi con il rilevatore che
    non vedeva nulla in nessun campione, e per tutta la loro durata la
    missione smetteva di cercare.
    """
    nodo = mission_in_aggancio()
    try:
        nodo.fase = FaseMissione.RICERCA
        nodo.bersaglio_agganciato = False

        # Il tracker pubblica posizioni valide — sono predizioni, ma da fuori
        # non si distinguono — e nessun rilevamento le sostiene.
        for _ in range(20):
            nodo.on_target(punto(x=0.1, y=0.1, z=120.0))
        assert nodo.fase == FaseMissione.RICERCA, (
            'riagganciato senza un solo rilevamento')
    finally:
        nodo.destroy_node()


def test_riaggancio_scatta_sui_rilevamenti_veri():
    """Con rilevamenti consecutivi veri il riaggancio deve invece scattare."""
    nodo = mission_in_aggancio()
    try:
        nodo.fase = FaseMissione.RICERCA
        nodo.bersaglio_agganciato = False

        for _ in range(nodo.frame_conferma_riaggancio - 1):
            nodo.on_rilevamento(rilevamento(True))
        nodo.on_target(punto(x=0.1, y=0.1, z=120.0))
        assert nodo.fase == FaseMissione.RICERCA, 'un rilevamento in meno basta'

        nodo.on_rilevamento(rilevamento(True))
        nodo.on_target(punto(x=0.1, y=0.1, z=120.0))
        assert nodo.fase == FaseMissione.AGGANCIO
    finally:
        nodo.destroy_node()


def test_i_rilevamenti_devono_essere_consecutivi():
    """Un buco azzera il conteggio: due lampi separati non fanno un aggancio."""
    nodo = mission_in_aggancio()
    try:
        nodo.fase = FaseMissione.RICERCA
        nodo.bersaglio_agganciato = False

        nodo.on_rilevamento(rilevamento(True))
        nodo.on_rilevamento(rilevamento(False))
        nodo.on_rilevamento(rilevamento(True))
        nodo.on_target(punto(x=0.1, y=0.1, z=120.0))
        assert nodo.fase == FaseMissione.RICERCA
    finally:
        nodo.destroy_node()


def test_rilevamenti_a_rilevamento_disattivato_non_si_accumulano():
    """Il conteggio non deve sopravvivere alla porta chiusa.

    Altrimenti i rilevamenti arrivati mentre il rilevamento era ancora
    disattivato si sommerebbero, e l'aggancio scatterebbe nell'istante esatto
    in cui la porta si apre, senza aver visto nulla da quel momento.
    """
    nodo = MissionNode()
    try:
        posa = PoseStamped()
        posa.pose.position.z = 50.0
        nodo.on_position(posa)
        nodo.fase = FaseMissione.PATTUGLIAMENTO
        nodo.rilevamento_attivo = False

        for _ in range(20):
            nodo.on_rilevamento(rilevamento(True))
            nodo.on_target(punto(x=0.1, y=0.1, z=120.0))
        assert nodo.fase == FaseMissione.PATTUGLIAMENTO
        assert nodo.rilevamenti_consecutivi == 0
    finally:
        nodo.destroy_node()


def test_bloccata_la_missione_congela_la_fase():
    """Il registro non deve dire AGGANCIO mentre il velivolo rientra.

    Verificato in volo: dopo il blocco la missione continuava a valutare le
    transizioni, e il CSV registrava un inseguimento che non stava avvenendo.
    Nessun comando usciva davvero, ma la prova mentiva a chi poi la analizza.
    """
    nodo = mission_in_aggancio()
    try:
        nodo.blocco_sicurezza = True
        nodo.istante_ultimo_target = ora(nodo) - 10.0
        nodo.istante_perdita = ora(nodo) - nodo.soglia_avvia_ricerca_s - 1.0
        nodo.istante_ultima_posa = ora(nodo)
        nodo.aggiorna_missione()
        assert nodo.fase == FaseMissione.AGGANCIO, (
            'la fase e cambiata mentre la missione era bloccata')
    finally:
        nodo.destroy_node()


def test_ricerca_parte_dalla_posizione_del_bersaglio():
    """Il centro della ricerca e dove era il BERSAGLIO, non dove era il drone.

    A velocita reali le due posizioni differiscono di decine di metri, e
    cercare attorno a se stessi significa cercare dove il bersaglio non e.
    """
    nodo = mission_in_aggancio()
    try:
        nodo.on_stima_bersaglio(stima_bersaglio(200.0, 100.0, 15.0, 0.0))
        nodo.istante_ultimo_target = ora(nodo) - 10.0
        nodo.istante_perdita = ora(nodo) - nodo.soglia_avvia_ricerca_s - 1.0
        nodo.istante_ultima_posa = ora(nodo)
        nodo.aggiorna_missione()

        assert nodo.fase == FaseMissione.RICERCA
        # Il drone era a (20, 20): il centro deve essere quello del bersaglio.
        assert abs(nodo.ricerca_centro_x - 200.0) < 1.0
        assert abs(nodo.ricerca_centro_y - 100.0) < 1.0
    finally:
        nodo.destroy_node()


def test_inseguimento_cieco_va_dove_il_bersaglio_stava_andando():
    """Acceso, il primo tempo della ricerca extrapola il moto.

    Il default e zero, cioe spento, perche misurato non conviene: l'errore
    della velocita stimata vale quanto la velocita stessa. La prova lo accende
    esplicitamente, come quella sull'anticipo, altrimenti passerebbe senza
    verificare nulla.
    """
    from rclpy.parameter import Parameter

    nodo = mission_in_aggancio()
    try:
        nodo.set_parameters([Parameter(
            'durata_inseguimento_cieco_s', Parameter.Type.DOUBLE, 8.0)])
        adesso = ora(nodo)
        nodo.on_stima_bersaglio(stima_bersaglio(200.0, 100.0, 15.0, 0.0))
        nodo.fase = FaseMissione.RICERCA
        nodo.istante_inizio_ricerca = adesso
        # Quattro secondi di estrapolazione a 15 m/s: sessanta metri avanti.
        nodo.stima_bersaglio = (200.0, 100.0, 15.0, 0.0, adesso - 4.0)
        nodo.esegui_ricerca()

        # Il waypoint pubblicato non e ispezionabile da qui, ma il centro
        # della spirale viene aggiornato alla stessa posizione extrapolata,
        # quindi verificarlo verifica l'estrapolazione.
        assert abs(nodo.ricerca_centro_x - 260.0) < 2.0, nodo.ricerca_centro_x
        assert abs(nodo.ricerca_centro_y - 100.0) < 2.0
    finally:
        nodo.destroy_node()


def test_senza_velocita_stimata_non_si_extrapola():
    """Se la velocita non e ricostruibile, l'estrapolazione non deve inventare.

    Volare verso l'ultima posizione nota e cio che faceva la spirale: senza la
    bandiera di validita il primo tempo della ricerca sarebbe indistinguibile
    dal secondo, e sembrerebbe funzionare senza fare nulla.
    """
    nodo = mission_in_aggancio()
    try:
        nodo.on_stima_bersaglio(
            stima_bersaglio(200.0, 100.0, 15.0, 0.0, valida=False))
        assert nodo.stima_bersaglio[2] == 0.0
        assert nodo.stima_bersaglio[3] == 0.0
    finally:
        nodo.destroy_node()


def test_mission_passa_a_ricerca_senza_messaggi():
    """Il silenzio del tracker non deve congelare la fase AGGANCIO.

    Prima il conteggio della perdita viveva solo nella callback dei messaggi:
    se il detector moriva, non arrivava nessun messaggio a farlo partire.
    """
    nodo = mission_in_aggancio()
    try:
        nodo.istante_ultimo_target = ora(nodo) - 10.0
        nodo.aggiorna_missione()
        assert nodo.istante_perdita is not None

        nodo.istante_perdita = ora(nodo) - nodo.soglia_avvia_ricerca_s - 1.0
        nodo.istante_ultima_posa = ora(nodo)
        nodo.aggiorna_missione()
        assert nodo.fase == FaseMissione.RICERCA
    finally:
        nodo.destroy_node()


def test_mission_non_rinuncia_se_il_bersaglio_e_visibile():
    nodo = mission_in_aggancio()
    try:
        nodo.istante_perdita = ora(nodo) - 100.0
        nodo.on_target(punto(x=0.1, y=0.1, z=300.0))
        assert nodo.istante_perdita is None
        assert nodo.fase == FaseMissione.AGGANCIO
    finally:
        nodo.destroy_node()


# --------------------------------------------------------------------------
# Bersaglio a traiettoria prefissata
#
# Serve a misurare, non a dimostrare. Nel modo reattivo il bersaglio scappa dal
# drone e il drone insegue il bersaglio: un anello chiuso in cui una differenza
# di scheduling di un millisecondo cresce di circa un fattore dieci ogni
# venticinque secondi. Misurato sulle prove raccolte, dopo sessanta secondi due
# prove della stessa configurazione hanno il bersaglio a 44-357 m di distanza,
# quindi non condividono piu lo stimolo e confrontarle significa confrontare
# esperimenti diversi.
# --------------------------------------------------------------------------

def bersaglio_prefissato():
    nodo = TargetMoverNode()
    nodo.modo = 'prefissato'
    return nodo


def test_lo_shahed_fermo_resta_dove_e_anche_quando_e_agganciato():
    """Il default dal 26 novembre: uno Shahed a terra non si sposta da solo.

    Prima il bersaglio orbitava e scappava dieci secondi dopo ogni aggancio,
    e il drone lo perdeva per costruzione invece di restargli sopra.
    """
    nodo = TargetMoverNode()
    try:
        assert nodo.modo == 'fermo'
        pose = []
        nodo._invia_posa = lambda x, y, z: pose.append((x, y))
        nodo.on_stato_missione(String(data=FaseMissione.ATTESA.value))
        partenza = (nodo.pos_x, nodo.pos_y)
        nodo.on_stato_missione(String(data=FaseMissione.TRASFERIMENTO.value))
        for _ in range(50):
            nodo.on_stato_missione(String(data=FaseMissione.AGGANCIO.value))
            nodo.muovi_bersaglio()
        assert nodo.fase == FaseBersaglio.PATTUGLIO, 'e partita una fuga'
        assert pose and all(p == partenza for p in pose)
    finally:
        nodo.destroy_node()


def test_la_traiettoria_prefissata_non_dipende_dal_drone():
    """Lo stimolo deve essere lo stesso qualunque cosa faccia l inseguitore.

    E la proprieta per cui esiste questo modo: senza, due prove della stessa
    configurazione non sono due prove della stessa cosa.
    """
    nodo = bersaglio_prefissato()
    try:
        nodo.drone_x, nodo.drone_y = 0.0, 0.0
        vicino = [nodo._posa_prefissata(t)[:2] for t in (10.0, 35.0, 60.0, 100.0)]
        nodo.drone_x, nodo.drone_y = 900.0, -400.0
        lontano = [nodo._posa_prefissata(t)[:2] for t in (10.0, 35.0, 60.0, 100.0)]
        assert vicino == lontano, 'la traiettoria guarda ancora il drone'
    finally:
        nodo.destroy_node()


def test_la_traiettoria_prefissata_e_una_funzione_del_tempo():
    """Stesso istante, stesso punto: nessuno stato accumulato."""
    nodo = bersaglio_prefissato()
    try:
        primo = nodo._posa_prefissata(123.4)
        for t in (0.0, 50.0, 300.0, 7.0):      # la rimescola
            nodo._posa_prefissata(t)
        assert nodo._posa_prefissata(123.4) == primo
    finally:
        nodo.destroy_node()


def test_il_bersaglio_prefissato_resta_nella_zona():
    """Le fughe si alternano fra andata e ritorno, quindi non se ne va.

    Senza l alternanza il bersaglio accumulerebbe 260 m a ogni fuga e uscirebbe
    sia dal confine di sicurezza sia dallo scenario, rendendo la seconda meta
    di ogni prova priva di contenuto.
    """
    nodo = bersaglio_prefissato()
    try:
        cx, cy = nodo.centro_iniziale
        distanze = [math.hypot(x - cx, y - cy)
                    for x, y, _ in (nodo._posa_prefissata(t / 2.0)
                                    for t in range(800))]
        assert max(distanze) < 400.0, 'si allontana: max %.0f m' % max(distanze)
    finally:
        nodo.destroy_node()


def test_il_bersaglio_prefissato_non_fa_salti():
    """Fra due campioni a 10 Hz non puo percorrere piu della sua velocita.

    Un salto sarebbe letto dal rilevatore come un movimento impossibile e
    scartato dal gating, falsando la prova che questo modo deve rendere pulita.
    """
    nodo = bersaglio_prefissato()
    try:
        prec, massimo = None, 0.0
        for i in range(4000):
            x, y, _ = nodo._posa_prefissata(i * 0.1)
            if prec is not None:
                massimo = max(massimo, math.hypot(x - prec[0], y - prec[1]) / 0.1)
            prec = (x, y)
        assert massimo <= nodo.vel_evasione * 1.05, '%.1f m/s' % massimo
    finally:
        nodo.destroy_node()


def test_nel_modo_prefissato_l_aggancio_non_scatena_la_fuga():
    """La fuga la governa l orologio: guardare la missione riaprirebbe l anello."""
    nodo = bersaglio_prefissato()
    try:
        nodo.istante_aggancio = ora(nodo) - 100.0
        nodo.on_stato_missione(String(data=FaseMissione.AGGANCIO.value))
        assert nodo.fase == FaseBersaglio.PATTUGLIO
    finally:
        nodo.destroy_node()


def test_ogni_parametro_aggiorna_l_attributo_che_il_nodo_legge():
    """`parametro()` scrive sull attributo che PORTA IL NOME DEL PARAMETRO.

    Se il valore di ritorno viene assegnato a un attributo con un altro nome,
    l aggiornamento a caldo finisce su un attributo che nessuno legge: il
    comando `ros2 param set` riesce, `ros2 param get` conferma, e il nodo
    continua col valore di partenza. E costato un volo intero, e a occhio la
    riga sbagliata e indistinguibile da quella giusta.

    Il quarto argomento dichiara il nome dell attributo e risolve il caso.
    Questa prova e statica: legge i sorgenti invece di eseguirli, perche il
    difetto non si manifesta finche qualcuno non cambia quel parametro a caldo.
    """
    import ast
    import glob
    import os

    radice = os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), 'drone_tracking')
    disallineati = []
    for percorso in glob.glob(os.path.join(radice, '*.py')):
        albero = ast.parse(open(percorso, encoding='utf-8').read())
        for nodo_ast in ast.walk(albero):
            if not isinstance(nodo_ast, ast.Assign):
                continue
            valore = nodo_ast.value
            if not (isinstance(valore, ast.Call)
                    and isinstance(valore.func, ast.Name)
                    and valore.func.id == 'parametro'):
                continue
            if len(valore.args) >= 4:       # attributo dichiarato: a posto
                continue
            bersaglio = nodo_ast.targets[0]
            if not isinstance(bersaglio, ast.Attribute):
                continue
            nome_param = valore.args[1]
            if not isinstance(nome_param, ast.Constant):
                continue
            if bersaglio.attr != nome_param.value:
                disallineati.append('%s:%d  self.%s <- %s'
                                    % (os.path.basename(percorso),
                                       nodo_ast.lineno, bersaglio.attr,
                                       nome_param.value))

    assert not disallineati, (
        'parametri che non aggiornano l attributo letto dal nodo:\n  '
        + '\n  '.join(disallineati))


def test_il_bersaglio_non_fa_accelerazioni_impossibili():
    """Nessun veicolo frena a cinque g, e il nostro lo faceva.

    Misurato prima della correzione: all inizio della fuga il bersaglio passava
    da 10 m/s a 0.35 in due decimi di secondo, 48 m/s^2. La discontinuita cade
    esattamente nell istante su cui il progetto misura tutto, e presenta al
    filtro un moto che nessun bersaglio vero produce.

    La soglia e larga rispetto al limite dichiarato perche la derivata seconda
    si stima per differenze finite su una tabella campionata: conta che sia
    dell ordine di `accel_evasione`, non che lo rispetti al decimale.
    """
    nodo = bersaglio_prefissato()
    try:
        passo = 0.05
        campioni = [nodo._posa_prefissata(i * passo)[:2] for i in range(4000)]
        velocita = [math.hypot(b[0] - a[0], b[1] - a[1]) / passo
                    for a, b in zip(campioni, campioni[1:])]
        accelerazioni = [abs(b - a) / passo for a, b in zip(velocita, velocita[1:])]
        assert max(accelerazioni) <= nodo.accel_evasione * 1.5, (
            '%.1f m/s2, cioe %.1f g' % (max(accelerazioni),
                                        max(accelerazioni) / 9.81))
    finally:
        nodo.destroy_node()


def test_cambiare_un_parametro_ricostruisce_il_profilo():
    """La tabella vale solo per i valori con cui e stata costruita.

    Tenerla dopo un cambio a caldo riprodurrebbe il guasto gia pagato oggi: il
    parametro risulta impostato, la rilettura conferma, e il nodo continua col
    valore vecchio. Qui si verifica che la cache non sopravviva ai suoi dati.
    """
    nodo = bersaglio_prefissato()
    try:
        prima = nodo._posa_prefissata(60.0)
        nodo.vel_evasione = nodo.vel_evasione * 2.0
        assert nodo._posa_prefissata(60.0) != prima, 'la tabella non si e rifatta'
    finally:
        nodo.destroy_node()


def test_la_telemetria_ferma_e_una_violazione():
    """Il silenzio non e sicurezza: e non sapere piu dove si e.

    Senza questo controllo il nodo teneva l ultima posa ricevuta e non ne
    guardava l eta: se il ponte verso l autopilota taceva a meta volo, i valori
    restavano congelati all ultima lettura buona, che era dentro i limiti, e
    la sorveglianza restava accesa e muta.
    """
    nodo = sicurezza_in_volo()
    try:
        assert nodo._violazione() is None, 'parte gia in violazione'
        nodo.istante_posa = ora(nodo) - nodo.timeout_telemetria_s - 0.5
        violazione = nodo._violazione()
        assert violazione is not None, 'il silenzio non e stato rilevato'
        assert 'telemetria' in violazione, violazione
    finally:
        nodo.destroy_node()


def test_a_terra_il_silenzio_non_e_una_violazione():
    """Prima del volo non c e nulla da sorvegliare.

    Il controllo si arma solo quando il velivolo risulta armato o ha raggiunto
    la quota operativa, altrimenti scatterebbe a ogni avvio dello stack mentre
    MAVROS si collega.
    """
    nodo = SicurezzaNode()
    try:
        nodo.istante_posa = ora(nodo) - 60.0
        nodo.armato = False
        nodo.in_quota_operativa = False
        assert nodo._violazione() is None
    finally:
        nodo.destroy_node()


def test_la_telemetria_ferma_viene_prima_degli_altri_limiti():
    """Su dati vecchi gli altri controlli rispondono guardando il passato.

    Un velivolo che ha superato il confine mentre la telemetria taceva risulta
    ancora dentro, perche la posizione memorizzata e quella di prima. Il motivo
    riportato deve essere il silenzio, non un giudizio fondato su di esso.
    """
    nodo = sicurezza_in_volo(x=0.0, y=0.0)
    try:
        nodo.carica = 0.01                       # anche la batteria e sotto
        nodo.istante_posa = ora(nodo) - nodo.timeout_telemetria_s - 1.0
        assert 'telemetria' in nodo._violazione()
    finally:
        nodo.destroy_node()


def test_la_telemetria_fresca_non_blocca():
    nodo = sicurezza_in_volo()
    try:
        for _ in range(5):
            nodo.istante_posa = ora(nodo)
            nodo.controlla()
        assert not nodo.bloccato
    finally:
        nodo.destroy_node()
