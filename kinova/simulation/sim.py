"""Simulation des Kinova-Arbeitsplatzes ohne Arm und ohne Kortex-API (Team-Laptops und Tests, 10.11.2026).

Start: ``python kinova/dashboard/server.py --sim`` (Bedienseite http://127.0.0.1:8080, Team-Schlüssel ``sim``).

Nachgebildet:
- **Arm:** dieselbe Klasse ``arm.Arm`` mit allen Prüfungen (Arbeitsraum, Tempo, Bahnsimulation, Zieltoleranz); statt der
  Kortex-API ein Ersatz mit denselben Aufrufen. Kartesische Fahrten laufen auf einer Geraden mit der befohlenen
  Geschwindigkeit, die Gelenke folgen per inverser Kinematik. Ist ein Bahnpunkt nicht ohne Gelenkanschlag erreichbar,
  bricht die Fahrt wie am Arm sofort mit ``CONTROL_CARTESIAN_CANNOT_START`` ab.
- **Greifer:** ganzer Hub in ``GREIFER_HUB_S``; ein Würfel zwischen den Fingern hält sie an und hängt dann im Greifer.
- **Würfel:** Kante wie ``--wuerfel-mm``, oben ein AprilTag 36h11 (Sticker 45 mm, schwarze Kante 36 mm, IDs 200–205).
  Beim Loslassen fällt ein Würfel senkrecht auf den Tisch oder auf den Würfel darunter.
- **Jengasteine:** Quader ohne Tag (Standard 75 × 25 × 15 mm, IDs ab 1000), einzeln abgelegt mit ``/api/sim/stein``
  wie aus einem Magazin. Greifen über Länge oder Breite; beim Loslassen liegt ein Stein auf dem Höchsten, das seine
  Grundfläche überdeckt (Trennachsentest), und bleibt waagerecht. Greifen auch mit geneigtem oder waagerechtem
  Werkzeug (Schließrichtung waagerecht), dann liegen die Polster auf zwei Seitenflächen des Steins.
- **Schiebestift:** ein Quader mit ``schieber`` (``/api/sim/stein``), im Greifer gehalten. Trifft seine Spitze die
  Stirnfläche eines Steins und zeigt er entlang dessen Längsachse (±10°), schiebt er den Stein vor sich her. Liegt die
  Steinmitte danach über nichts mehr, kippt der Stein und fällt. Kein Klemmen: jeder Stein lässt sich schieben, auch
  einer, der die Lage darüber trägt; die Lagen darüber bleiben liegen.
- **Kameras:** Farb- und Tiefenbild per Strahlverfolgung, Kinovas Vorgabe-Intrinsik, Nennmaße der Hand-Auge-Kette.
- **Kollision:** Fingerspitzen oder Flansch im Tisch, Finger in einem Würfel oder der gehaltene Würfel im Tisch/in einem
  anderen Würfel versetzen den Arm in den Fehlerzustand. Dazu Greifergehäuse, Finger, Armband mit Kamera und letztes
  Handgelenk (Meshes wie ``kollision.py``) gegen Würfel und Steine. Quittieren kann nur der Betreuer (Dashboard der Simulation).

Nicht nachgebildet (Unterschiede zum echten Arbeitsplatz): Kollision der übrigen Armglieder mit Würfeln, Umkippen
(außer dem geschobenen Stein) und Rutschen, Reibung im Turm, Linsenverzeichnung, Videolatenz, Bewegungsunschärfe, Abweichung der echten Kinematik vom Nennmodell
(≈ 7 mm, siehe kinematik.py) und der Fehler der Hand-Auge-Kette. Erfolg in der Simulation ist kein Nachweis am Arm.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from types import SimpleNamespace

import bahn as bahn_mod
import kinematik as kin
import kollision
import numpy as np

TISCH_Z_M = kollision.TISCH_Z_M  # wie die Tischplatte am echten Arbeitsplatz (Tiefenbild 9.11.2026)
FARBE_INTR = {"aufloesung": "RESOLUTION_1280x720", "fx": 1297.67, "fy": 1298.63, "cx": 620.91, "cy": 238.28,
              "verzeichnung": [0.0] * 5}  # Kinovas Vorgabe (vom Arm gelesen 9.11.2026)
TIEFE_INTR = {"aufloesung": "RESOLUTION_480x270", "fx": 335.76, "fy": 335.76, "cx": 236.14, "cy": 134.15,
              "verzeichnung": [0.0] * 5}
FARBE_GROESSE = (1280, 720)
TIEFE_GROESSE = (480, 270)
TIEFE_MIN_M = 0.12  # ANNAHME: näher misst die Tiefenkamera nicht (am Arm nicht geprüft)
STICKER_M = 0.045
GREIFER_HUB_S = 0.6  # ganz offen ↔ ganz zu (Robotiq 2F-85: bis 150 mm/s laut Datenblatt)
TAKT_S = 0.02
FINGER_DICKE_M = 0.008  # ANNAHME: Fingerpolster außen an der Innenfläche
FINGER_BREITE_M = 0.022  # Robotiq-2F-85-Polster (Datenblatt: 22 mm)
FINGER_LAENGE_M = 0.035  # Bereich über dem Spitzenende, der greift
GREIF_WINKEL_DEG = 20.0  # weicht die Schließrichtung mehr ab, rutscht der Würfel aus den Fingern
SENKRECHT_DEG = 5.0  # Werkzeugachse so nah an der Senkrechten: Greifen wie bisher (Würfel von oben)
SCHIEB_WINKEL_DEG = 10.0  # Schiebestift höchstens so schräg zur Längsachse eines Steins, sonst stößt er an
HAND_GLIEDER = ("robotiq_base", "left_knuckle", "right_knuckle", "left_finger", "right_finger", "left_inner_knuckle",
                "right_inner_knuckle", "left_finger_tip", "right_finger_tip", "bracelet_link", "spherical_wrist_2_link")
HAND_RAND_M = 0.0015  # Meshpunkte so weit innerhalb einer Fläche zählen als Kollision (Punkte sind Rastermittel)
FARBE_HOLZ = np.array([95.0, 160.0, 205.0])  # BGR
FARBE_TISCH = np.array([108.0, 112.0, 116.0])


class SimFehler(Exception):
    """Ersatz für die Kortex-Ausnahmen (wird in der Simulation nicht ausgelöst)."""


# --- Ersatz für die benutzten Kortex-Nachrichten ----------------------------------------------------------------


class _Nachricht:
    """Kleiner Ersatz für eine protobuf-Nachricht: Unterfelder entstehen beim ersten Zugriff, Listen über ``add()``."""

    def __init__(self, **werte):
        self.__dict__["_liste"] = []
        self.__dict__.update(werte)

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        neu = _Nachricht()
        self.__dict__[name] = neu
        return neu

    def add(self, **werte) -> _Nachricht:
        n = _Nachricht(**werte)
        self._liste.append(n)
        return n

    def __iter__(self):
        return iter(self._liste)

    def __len__(self) -> int:
        return len(self._liste)

    def __getitem__(self, i):
        return self._liste[i]

    def __bool__(self) -> bool:
        return bool(self._liste) or len(self.__dict__) > 1

    def HasField(self, name: str) -> bool:
        return name in self.__dict__


class _Aufzaehlung:
    def __init__(self, **werte):
        self._werte = werte
        self._namen = {v: k for k, v in werte.items()}

    def Name(self, wert) -> str:
        return self._namen.get(int(wert), str(wert))

    def Value(self, name: str) -> int:
        return self._werte[name]


ARMZUSTAENDE = {"ARMSTATE_BASE_INITIALIZATION": 0, "ARMSTATE_IDLE": 1, "ARMSTATE_ARM_INITIALIZATION": 2,
                "ARMSTATE_IN_FAULT": 3, "ARMSTATE_MAINTENANCE": 4, "ARMSTATE_SERVOING_LOW_LEVEL": 5,
                "ARMSTATE_SERVOING_READY": 6, "ARMSTATE_SERVOING_PLAYING_SEQUENCE": 7,
                "ARMSTATE_SERVOING_MANUALLY_CONTROLLED": 8}
EREIGNISSE = {"ACTION_END": 0, "ACTION_ABORT": 1, "ACTION_PAUSE": 2, "ACTION_START": 3, "ACTION_PREPROCESS_ABORT": 4}
BAHNFEHLER = {"TRAJECTORY_ERROR_TYPE_UNSPECIFIED": 0, "TRAJECTORY_ERROR_TYPE_LARGE_SPEED": 1,
              "TRAJECTORY_ERROR_TYPE_INVALID_ACCELERATION": 2, "TRAJECTORY_ERROR_TYPE_INVALID_TIME_STEP": 3,
              "TRAJECTORY_ERROR_TYPE_WRONG_STARTING_POINT": 4, "TRAJECTORY_ERROR_TYPE_INVALID_POSITION": 5}
BAHNGROESSEN = {"TRAJECTORY_ERROR_IDENTIFIER_UNSPECIFIED": 0, "TRAJECTORY_ERROR_IDENTIFIER_TIME": 1,
                "TRAJECTORY_ERROR_IDENTIFIER_POSITION": 2, "TRAJECTORY_ERROR_IDENTIFIER_VELOCITY": 3,
                "TRAJECTORY_ERROR_IDENTIFIER_ACCELERATION": 4}
UNTERFEHLER = {"SUB_ERROR_NONE": 0, "CONTROL_CARTESIAN_CANNOT_START": 1, "SIMULATION_KOLLISION": 2,
               "SIMULATION_STOPP": 3}
B2 = SimpleNamespace(
    **ARMZUSTAENDE, **EREIGNISSE, **UNTERFEHLER,
    ArmState=_Aufzaehlung(**ARMZUSTAENDE), ActionEvent=_Aufzaehlung(**EREIGNISSE),
    SubErrorCodes=_Aufzaehlung(**UNTERFEHLER),
    SINGLE_LEVEL_SERVOING=2, GRIPPER_SPEED=2, GRIPPER_POSITION=3, JOINT_CONSTRAINT_DURATION=1,
    TRAJECTORY_CONTINUITY_MODE_POSITION=1,
    TrajectoryErrorType=_Aufzaehlung(**BAHNFEHLER), TrajectoryErrorIdentifier=_Aufzaehlung(**BAHNGROESSEN),
    Action=_Nachricht, ServoingModeInformation=_Nachricht, NotificationOptions=_Nachricht,
    GripperCommand=_Nachricht, GripperRequest=_Nachricht, PreComputedJointTrajectory=_Nachricht)


def kortex_sim(welt: SimWelt) -> dict:
    """Dasselbe Wörterbuch wie ``kinova_lesen._kortex()``, soweit ``arm.Arm`` es benutzt."""

    class Base:
        def __init__(self, router):
            pass

        def GetServoingMode(self, options=None):
            return _Nachricht(servoing_mode=B2.SINGLE_LEVEL_SERVOING)

        def SetServoingMode(self, info, options=None):
            pass

        def OnNotificationActionTopic(self, rueckruf, optionen, options=None):
            return welt.abonnieren(rueckruf)

        def Unsubscribe(self, griff, options=None):
            welt.abbestellen(griff)

        def ExecuteAction(self, aktion, options=None):
            welt.aktion(aktion)

        def PlayPreComputedJointTrajectory(self, spur, options=None):
            welt.bahn(spur)

        def GetTrajectoryErrorReport(self, options=None):
            return welt.bahn_bericht

        def Stop(self, options=None):
            welt.anhalten()

        def ClearFaults(self, options=None):
            welt.quittieren()

        def SendGripperCommand(self, befehl, options=None):
            welt.greifer_befehl(befehl.mode, float(befehl.gripper.finger[0].value))

        def GetMeasuredGripperMovement(self, anfrage, options=None):
            g = _Nachricht()
            g.finger.add(finger_identifier=1, value=welt.greifer)
            return g

    class Zyklisch:
        def __init__(self, router):
            pass

        def RefreshFeedback(self, options=None):
            return welt.rueckmeldung()

    class Steuerung:
        def __init__(self, router):
            pass

        def GetToolConfiguration(self, options=None):
            t = _Nachricht()
            p = kin.Pose.aus_matrix(welt.werkzeug)
            t.tool_transform = _Nachricht(x=p.x, y=p.y, z=p.z, theta_x=p.theta_x, theta_y=p.theta_y,
                                          theta_z=p.theta_z)
            return t

    return {"Base_pb2": B2, "klassen": {"base": Base, "base_cyclic": Zyklisch, "control_config": Steuerung},
            "RouterClientSendOptions": _Nachricht, "fehlerarten": (SimFehler,)}


# --- Welt ---------------------------------------------------------------------------------------------------------


JENGA_MASSE_M = (0.075, 0.025, 0.015)  # Jengastein: Länge, Breite, Höhe (Standardmaße)
STEIN_ID_START = 1000  # Quader (Jengasteine) bekommen IDs ab hier und tragen keinen AprilTag


@dataclass
class SimWuerfel:
    """Würfel mit AprilTag oben oder, mit ``masse_m``, ein Quader ohne Tag (Jengastein)."""

    id: int
    mitte: np.ndarray  # Mittelpunkt in der Basis (m)
    kante_m: float
    r: np.ndarray = field(default_factory=lambda: np.eye(3))  # Lage (z oben, solange er nicht im Greifer hängt)
    masse_m: tuple[float, float, float] | None = None  # Quader: Länge (lokal x), Breite (y), Höhe (z)
    farbe: tuple[float, float, float] | None = None  # Quader: Farbe BGR 0–255 (Standard Holz)
    schieber: bool = False  # Schiebestift: schiebt Steine, wenn er im Greifer hängt

    @property
    def quader(self) -> bool:
        return self.masse_m is not None

    @property
    def halb(self) -> np.ndarray:
        """Halbe Kantenlängen entlang der lokalen Achsen x, y, z."""
        return np.asarray(self.masse_m, dtype=float) / 2 if self.quader else np.full(3, self.kante_m / 2)

    @property
    def gier_deg(self) -> float:
        return math.degrees(math.atan2(self.r[1, 0], self.r[0, 0]))

    def matrix(self) -> np.ndarray:
        return kin.transform(self.r, self.mitte)

    def enthaelt(self, p: np.ndarray, rand_m: float = 0.001) -> np.ndarray:
        """Welche Punkte (N×3) liegen im Würfel (um ``rand_m`` verkleinert)?"""
        lokal = (np.atleast_2d(p) - self.mitte) @ self.r
        return np.all(np.abs(lokal) < self.halb - rand_m, axis=1)

    def als_dict(self) -> dict:
        d = {"id": self.id, "mitte_mm": [round(float(v) * 1000, 1) for v in self.mitte],
             "gier_deg": round(self.gier_deg, 1), "kante_mm": round(self.kante_m * 1000, 1)}
        if self.quader:
            d["masse_mm"] = [round(v * 1000, 1) for v in self.masse_m]
        if self.farbe is not None:
            d["farbe_bgr"] = [int(v) for v in self.farbe]
        if self.schieber:
            d["schieber"] = True
        return d


def _grundflaeche(w: SimWuerfel, rand_m: float) -> np.ndarray:
    """Ecken der Grundfläche (4×2) in der Basis, um ``rand_m`` verkleinert."""
    hx, hy = w.halb[0] - rand_m, w.halb[1] - rand_m
    return np.array([(x, y) for x, y in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]) @ w.r[:2, :2].T + w.mitte[:2]


def _ueberlappen(a: SimWuerfel, b: SimWuerfel) -> bool:
    """Liegen die Grundflächen übereinander? Würfel unter sich wie bisher (Mittenabstand), mit Quadern genau
    (Trennachsentest der beiden gedrehten Rechtecke, je 1 mm verkleinert)."""
    if not (a.quader or b.quader):
        return math.hypot(*(a.mitte[:2] - b.mitte[:2])) < 0.5 * (a.kante_m + b.kante_m)
    pa, pb = _grundflaeche(a, 0.001), _grundflaeche(b, 0.001)
    for ecken in (pa, pb):
        for i in range(4):
            kante = ecken[(i + 1) % 4] - ecken[i]
            n = np.array([-kante[1], kante[0]])
            sa, sb = pa @ n, pb @ n
            if sa.max() <= sb.min() or sb.max() <= sa.min():
                return False
    return True


def _gier(r: np.ndarray) -> np.ndarray:
    return kin.rot_z(math.atan2(r[1, 0], r[0, 0]))


def start_szene(kante_m: float = 0.070) -> list[SimWuerfel]:
    """Sechs Würfel (Tag-IDs 200–205) vor dem Arm, alle Tags aus der Home-Pose im Farbbild. Blickfeld dort in
    Höhe der Würfeloberseiten etwa x 0,33–0,53 m, y −0,18…0,17 m (Hauptpunkt cy = 238 px liegt hoch im Bild)."""
    orte = [(0.37, -0.15, 12.0), (0.37, 0.00, -8.0), (0.37, 0.15, 25.0),
            (0.48, -0.15, -20.0), (0.48, 0.00, 5.0), (0.48, 0.15, 33.0)]
    return [SimWuerfel(200 + i, np.array([x, y, TISCH_Z_M + kante_m / 2]), kante_m, kin.rot_z(math.radians(g)))
            for i, (x, y, g) in enumerate(orte)]


def zufalls_szene(seed: int, anzahl: int = 6, kante_m: float = 0.070) -> list[SimWuerfel]:
    """Zufällige Lagen im Bereich x 0,33–0,55 m, y −0,22…0,22 m, Mitten mindestens 1,6 Kanten auseinander (Platz für die
    Finger). Nicht alle Tags sind dann aus der Home-Pose zu sehen."""
    if not 1 <= anzahl <= 8:
        raise ValueError("1 bis 8 Würfel")
    rng = np.random.default_rng(seed)
    wuerfel: list[SimWuerfel] = []
    for _ in range(20000):
        if len(wuerfel) == anzahl:
            break
        x, y = rng.uniform(0.33, 0.55), rng.uniform(-0.22, 0.22)
        if all(math.hypot(x - w.mitte[0], y - w.mitte[1]) > 1.6 * kante_m for w in wuerfel):
            wuerfel.append(SimWuerfel(200 + len(wuerfel), np.array([x, y, TISCH_Z_M + kante_m / 2]), kante_m,
                                      kin.rot_z(math.radians(rng.uniform(-45, 45)))))
    if len(wuerfel) < anzahl:
        raise ValueError(f"{anzahl} Würfel passen nicht nebeneinander")
    return wuerfel


def _drehung_zwischen(r0: np.ndarray, r1: np.ndarray, f: float) -> np.ndarray:
    import cv2

    rvec, _ = cv2.Rodrigues(r0.T @ r1)
    return r0 @ cv2.Rodrigues(rvec * f)[0]


def _winkel_diff(a, b) -> np.ndarray:
    return (np.asarray(b, dtype=float) - np.asarray(a, dtype=float) + 180.0) % 360.0 - 180.0


class SimWelt:
    """Gemeinsamer Zustand: Arm, Greifer, Würfel. Ein Taktgeber-Thread rechnet Bewegungen fort."""

    def __init__(self, gelenke_deg, wuerfel: list[SimWuerfel], zeitraffer: float = 1.0,
                 werkzeug: np.ndarray = kin.WERKZEUG_STANDARD):
        self.sperre = threading.RLock()
        self.werkzeug = werkzeug
        self.zeitraffer = max(0.1, float(zeitraffer))
        self.gelenke = np.asarray(gelenke_deg, dtype=float) % 360.0
        self.pose = kin.vorwaerts(self.gelenke, werkzeug)["werkzeug"]
        self.greifer = 0.0
        self._greifer_befehl: tuple[str, float] | None = None
        self.fehler = 0
        self.meldung: str | None = None
        self.wuerfel = list(wuerfel)
        self.gehalten: tuple[SimWuerfel, np.ndarray, float] | None = None  # Würfel, T_ee_würfel, Weite
        self._abos: dict[int, object] = {}
        self._fahrt: dict | None = None
        # Vorberechnete Bahnen: Grenzen, gegen die die Steuerung prüft (ANNAHME wie bahn.py: weiche Grenze 40 °/s²)
        self.bahn_v_grenze = bahn_mod.GELENK_V_GRENZE_DEG_S.copy()
        self.bahn_a_grenze = bahn_mod.GELENK_A_GRENZE_DEG_S2.copy()
        self.bahn_bericht = _Nachricht()
        # so viele Aktionen/Bahnen enden sofort mit ACTION_END, ohne dass sich der Arm bewegt (am Arm 9. und 12.11.2026
        # direkt nach einem Greiferbefehl, der am Würfel stehen blieb); für Tests
        self.leer_beenden = 0
        self._geduldet: str | None = None  # Kollision beim Quittieren: gilt bis zum Herausfahren nicht erneut
        self._halt = threading.Event()
        self._thread: threading.Thread | None = None

    # --- Taktgeber ----------------------------------------------------------------------------------------------
    def start(self) -> None:
        self._thread = threading.Thread(target=self._schleife, name="sim-takt", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._halt.set()
        if self._thread:
            self._thread.join(timeout=2)

    def _schleife(self) -> None:
        letzte = time.monotonic()
        while not self._halt.wait(TAKT_S):
            jetzt = time.monotonic()
            self.takt(min(0.1, jetzt - letzte) * self.zeitraffer)
            letzte = jetzt

    def takt(self, dt: float) -> None:
        ereignisse = []
        with self.sperre:
            lief = self._fahrt is not None
            fertig = lief and self._fahrt_takt(dt)
            self._greifer_takt(dt)
            self._gehaltenen_mitfuehren()
            self._schieben()
            kollision = None if self.fehler else self._kollision_pruefen()
            if kollision is None:
                self._geduldet = None
            elif kollision == self._geduldet:
                kollision = None
            if kollision is not None:
                # Arm bleibt stehen und meldet einen Fehler (wie die Kollisionserkennung am Arm), auch wenn die Fahrt
                # in diesem Takt ihr Ziel erreicht hätte
                self._fahrt = None
                self._greifer_befehl = None
                self.fehler = 1
                self.meldung = f"Kollision: {kollision}"
                if lief:
                    ereignisse.append((B2.ACTION_ABORT, B2.SIMULATION_KOLLISION))
            elif fertig:
                ereignisse.append((B2.ACTION_END, 0))
        self._melden(ereignisse)

    # --- Meldungen an arm.Arm -------------------------------------------------------------------------------
    def abonnieren(self, rueckruf):
        with self.sperre:
            griff = _Nachricht(identifier=max(self._abos, default=0) + 1)
            self._abos[griff.identifier] = rueckruf
            return griff

    def abbestellen(self, griff) -> None:
        with self.sperre:
            self._abos.pop(griff.identifier, None)

    def _melden(self, ereignisse) -> None:
        for ereignis, details in ereignisse:
            n = _Nachricht(action_event=ereignis, abort_details=details)
            for rueckruf in list(self._abos.values()):
                rueckruf(n)

    def _spaeter_melden(self, ereignis: int, details: int = 0) -> None:
        threading.Timer(0.01, self._melden, args=([(ereignis, details)],)).start()

    # --- Zustand --------------------------------------------------------------------------------------------
    def rueckmeldung(self) -> _Nachricht:
        with self.sperre:
            p = kin.Pose.aus_matrix(self.pose)
            fb = _Nachricht()
            fb.base = _Nachricht(tool_pose_x=p.x, tool_pose_y=p.y, tool_pose_z=p.z, tool_pose_theta_x=p.theta_x,
                                 tool_pose_theta_y=p.theta_y, tool_pose_theta_z=p.theta_z,
                                 active_state=B2.ARMSTATE_IN_FAULT if self.fehler else B2.ARMSTATE_SERVOING_READY,
                                 fault_bank_a=self.fehler, fault_bank_b=0, arm_voltage=24.0)
            for g in self.gelenke:
                fb.actuators.add(position=float(g))
            fb.interconnect.gripper_feedback.motor.add(position=self.greifer * 100.0)
            return fb

    def t_ee(self) -> np.ndarray:
        return self.pose @ kin.invers(self.werkzeug)

    def schnappschuss(self) -> tuple[np.ndarray, list[tuple]]:
        """Armpose und Würfel (ID, Matrix, halbe Kantenlängen x/y/z, Farbe oder None) für die Kameras."""
        with self.sperre:
            return self.pose.copy(), [(w.id, w.matrix(), w.halb, w.farbe) for w in self.wuerfel]

    def info(self, wahrheit: bool) -> dict:
        with self.sperre:
            d = {"meldung": self.meldung, "zeitraffer": self.zeitraffer}
            if wahrheit:
                d["wuerfel"] = [w.als_dict() for w in self.wuerfel]
                d["gehalten"] = None if self.gehalten is None else self.gehalten[0].id
            return d

    # --- Fahrten --------------------------------------------------------------------------------------------
    def aktion(self, aktion) -> None:
        with self.sperre:
            if self.fehler:
                self._spaeter_melden(B2.ACTION_ABORT, B2.SIMULATION_KOLLISION)
                return
            if self.leer_beenden > 0:
                self.leer_beenden -= 1
                self._spaeter_melden(B2.ACTION_END)
                return
            if aktion.HasField("reach_pose"):
                fahrt = self._pose_planen(aktion.reach_pose)
            elif aktion.HasField("reach_joint_angles"):
                fahrt = self._gelenke_planen(aktion.reach_joint_angles)
            else:
                fahrt = None
            if fahrt is None:
                self._spaeter_melden(B2.ACTION_ABORT, B2.CONTROL_CARTESIAN_CANNOT_START)
                return
            self._fahrt = fahrt
            self.meldung = None

    def bahn(self, spur) -> None:
        """PlayPreComputedJointTrajectory: prüfen wie die Steuerung (Start = jetzige Stellung, 1-ms-Takt, Tempo und
        Beschleunigung in den Grenzen, keine Sprünge), sonst ACTION_PREPROCESS_ABORT mit Fehlerbericht."""
        with self.sperre:
            if self.fehler:
                self._spaeter_melden(B2.ACTION_ABORT, B2.SIMULATION_KOLLISION)
                return
            if self.leer_beenden > 0:
                self.leer_beenden -= 1
                self._spaeter_melden(B2.ACTION_END)
                return
            el = list(spur.trajectory_elements)
            zeit = np.array([float(e.time_from_start) for e in el])
            q = np.array([list(e.joint_angles) for e in el], dtype=float)
            v = np.array([list(e.joint_speeds) for e in el], dtype=float)
            a = np.array([list(e.joint_accelerations) for e in el], dtype=float)
            fehler = []

            def melden(art, groesse, index, wert, lo, hi):
                fehler.append({"error_type": BAHNFEHLER[art], "error_identifier": BAHNGROESSEN[groesse],
                               "index": int(index), "error_value": float(wert), "min_value": float(lo),
                               "max_value": float(hi), "message": ""})

            start = float(np.max(np.abs(_winkel_diff(self.gelenke, q[0] % 360.0)))) if len(q) else 0.0
            if len(q) < 2 or abs(zeit[0]) > 1e-9 or start > 0.5:
                melden("TRAJECTORY_ERROR_TYPE_WRONG_STARTING_POINT", "TRAJECTORY_ERROR_IDENTIFIER_POSITION",
                       0, start, 0.0, 0.5)
            elif np.any(np.abs(np.diff(zeit) - 0.001) > 1e-6):
                melden("TRAJECTORY_ERROR_TYPE_INVALID_TIME_STEP", "TRAJECTORY_ERROR_IDENTIFIER_TIME",
                       0, float(np.max(np.diff(zeit))), 0.001, 0.001)
            else:
                for j in range(7):
                    if np.max(np.abs(v[:, j])) > self.bahn_v_grenze[j] * 1.001:
                        melden("TRAJECTORY_ERROR_TYPE_LARGE_SPEED", "TRAJECTORY_ERROR_IDENTIFIER_VELOCITY", j,
                               np.max(np.abs(v[:, j])), -self.bahn_v_grenze[j], self.bahn_v_grenze[j])
                    if np.max(np.abs(a[:, j])) > self.bahn_a_grenze[j] * 1.001:
                        melden("TRAJECTORY_ERROR_TYPE_INVALID_ACCELERATION", "TRAJECTORY_ERROR_IDENTIFIER_ACCELERATION",
                               j, np.max(np.abs(a[:, j])), -self.bahn_a_grenze[j], self.bahn_a_grenze[j])
                    sprung = float(np.max(np.abs(np.diff(q[:, j]))))
                    if sprung > self.bahn_v_grenze[j] * 0.001 * 1.5:
                        melden("TRAJECTORY_ERROR_TYPE_INVALID_POSITION", "TRAJECTORY_ERROR_IDENTIFIER_POSITION", j,
                               sprung, 0.0, self.bahn_v_grenze[j] * 0.001)
            self.bahn_bericht = _Nachricht()
            for f in fehler:
                self.bahn_bericht.trajectory_error_elements.add(**f)
            if fehler:
                self._spaeter_melden(B2.ACTION_PREPROCESS_ABORT)
                return
            self._fahrt = {"art": "bahn", "pfad": [g % 360.0 for g in q], "dauer": max(0.001, float(zeit[-1])),
                           "zeit": 0.0}
            self.meldung = None

    def _pose_planen(self, rp) -> dict | None:
        z = rp.target_pose
        ziel = kin.Pose(z.x, z.y, z.z, z.theta_x, z.theta_y, z.theta_z).matrix()
        start = self.pose.copy()
        v = max(1e-3, float(rp.constraint.speed.translation or 0.05))
        w = max(1e-3, float(rp.constraint.speed.orientation or 15.0))
        w = min(w, math.degrees(v))  # wie Firmware 2.2.0: Drehtempo in rad/s ≈ Wegtempo in m/s (arm.DREH_RAD_S_JE_M_S)
        weg = float(np.linalg.norm(ziel[:3, 3] - start[:3, 3]))
        dreh = kin.winkel_abstand_deg(start[:3, :3], ziel[:3, :3])
        dauer = max(0.05, weg / v, dreh / w)
        n = max(4, math.ceil(dauer / 0.05))
        q = self.gelenke.copy()
        pfad = [q]
        for i in range(1, n + 1):
            t = self._zwischen(start, ziel, i / n)
            q_neu, fehler_m, fehler_deg = kin.inverse_kinematik(t, q, self.werkzeug, iterationen=80)
            reserve = min(kin.anschlag_reserven(q_neu).values())
            sprung = float(np.max(np.abs(_winkel_diff(q, q_neu))))
            if fehler_m > 0.002 or fehler_deg > 0.3 or reserve < 0.5 or sprung > 20.0:
                grund = (f"Gelenkanschlag ({reserve:.1f}° Reserve)" if reserve < 0.5 else
                         f"Gelenksprung {sprung:.0f}°" if sprung > 20.0 else "Ziel nicht erreichbar")
                self.meldung = f"Fahrt abgelehnt bei {100 * i // n} % der Bahn: {grund}"
                return None
            pfad.append(q_neu)
            q = q_neu
        return {"art": "pose", "start": start, "ziel": ziel, "pfad": pfad, "dauer": dauer, "zeit": 0.0}

    def _gelenke_planen(self, rj) -> dict:
        ziel = [float(g.value) for g in rj.joint_angles.joint_angles]
        dauer = float(rj.constraint.value or 3.0)
        pfad = [np.asarray(q, dtype=float) % 360.0 for q in kollision.gelenk_bahn(list(self.gelenke), ziel, 60)]
        return {"art": "gelenke", "pfad": pfad, "dauer": max(0.05, dauer), "zeit": 0.0}

    @staticmethod
    def _zwischen(start: np.ndarray, ziel: np.ndarray, f: float) -> np.ndarray:
        return kin.transform(_drehung_zwischen(start[:3, :3], ziel[:3, :3], f),
                             start[:3, 3] + f * (ziel[:3, 3] - start[:3, 3]))

    @staticmethod
    def _pfad_bei(pfad: list[np.ndarray], f: float) -> np.ndarray:
        x = f * (len(pfad) - 1)
        i = min(len(pfad) - 2, int(x))
        return (pfad[i] + (x - i) * _winkel_diff(pfad[i], pfad[i + 1])) % 360.0

    def _fahrt_takt(self, dt: float) -> bool:
        """Fahrt fortschreiben; True, wenn sie in diesem Takt ihr Ziel erreicht."""
        fahrt = self._fahrt
        fahrt["zeit"] += dt
        f = min(1.0, fahrt["zeit"] / fahrt["dauer"])
        self.gelenke = self._pfad_bei(fahrt["pfad"], f)
        if fahrt["art"] == "pose":
            self.pose = fahrt["ziel"].copy() if f >= 1.0 else self._zwischen(fahrt["start"], fahrt["ziel"], f)
        else:
            self.pose = kin.vorwaerts(self.gelenke, self.werkzeug)["werkzeug"]
        if f >= 1.0:
            self._fahrt = None
            return True
        return False

    def anhalten(self) -> None:
        with self.sperre:
            lief = self._fahrt is not None
            self._fahrt = None
            if self._greifer_befehl is not None and self._greifer_befehl[0] == "tempo":
                self._greifer_befehl = None
        if lief:
            self._spaeter_melden(B2.ACTION_ABORT, B2.SIMULATION_STOPP)

    def quittieren(self) -> None:
        """Fehler zurücksetzen. Steckt der Greifer noch im Hindernis, darf er erst einmal herausfahren."""
        with self.sperre:
            self.fehler = 0
            self.meldung = None
            self._geduldet = self._kollision_pruefen()

    # --- Greifer --------------------------------------------------------------------------------------------
    def greifer_befehl(self, modus: int, wert: float) -> None:
        with self.sperre:
            if self.fehler:
                return
            if modus == B2.GRIPPER_POSITION:
                self._greifer_befehl = ("position", min(1.0, max(0.0, wert)))
            elif modus == B2.GRIPPER_SPEED:
                self._greifer_befehl = None if wert == 0 else ("tempo", max(-1.0, min(1.0, wert)))

    def _finger_punkte(self, position: float | None = None) -> np.ndarray:
        """Stützpunkte beider Fingerpolster in der Basis (Polster als Quader, 3 × 3 × 3 Punkte je Finger)."""
        p = self.greifer if position is None else position
        halb = kin.greifer_weite_m(p) / 2
        unten = kin.fingerspitze_unter_flansch_m(p)
        xs = np.linspace(halb, halb + FINGER_DICKE_M, 3)
        ys = np.linspace(-FINGER_BREITE_M / 2, FINGER_BREITE_M / 2, 3)
        zs = np.linspace(unten - FINGER_LAENGE_M, unten, 3)
        gitter = np.array([(x, y, z) for x in xs for y in ys for z in zs])
        beide = np.vstack([gitter, gitter * np.array([-1.0, 1.0, 1.0])]) + (kin.GREIFER_MITTE_X_M, 0.0, 0.0)
        return beide @ self.t_ee()[:3, :3].T + self.t_ee()[:3, 3]

    def _zwischen_den_fingern(self) -> tuple[SimWuerfel, float, bool] | None:
        """Würfel, der beim Schließen zwischen die Finger gerät: (Würfel, Weite beim Kontakt, sicher gegriffen)."""
        t_ee = self.t_ee()
        weite = kin.greifer_weite_m(self.greifer)
        unten = kin.fingerspitze_unter_flansch_m(self.greifer)
        ex = t_ee[:3, 0]
        if self.gehalten is not None:
            return self.gehalten[0], self.gehalten[2], True
        if t_ee[2, 2] > -math.cos(math.radians(SENKRECHT_DEG)):
            return self._zwischen_den_fingern_geneigt(t_ee, weite, unten)
        for w in self.wuerfel:
            c = (kin.invers(t_ee) @ np.append(w.mitte, 1.0))[:3]
            hx, hy, hz = w.halb
            if w.quader:
                # Quader: Winkel zwischen Schließrichtung und Längsachse; greifen über Länge oder Breite
                phi = (math.degrees(math.atan2(ex[1], ex[0])) - w.gier_deg + 90.0) % 180.0 - 90.0
                cs, sn = abs(math.cos(math.radians(phi))), abs(math.sin(math.radians(phi)))
                breite = 2 * (hx * cs + hy * sn)  # Ausdehnung in Schließrichtung
                quer = hx * sn + hy * cs  # halbe Ausdehnung quer dazu
                sicher = min(abs(phi), 90.0 - abs(phi)) <= GREIF_WINKEL_DEG
            else:
                phi = (math.degrees(math.atan2(ex[1], ex[0])) - w.gier_deg + 45.0) % 90.0 - 45.0
                breite = w.kante_m * (abs(math.cos(math.radians(phi))) + abs(math.sin(math.radians(phi))))
                quer = hx
                sicher = abs(phi) <= GREIF_WINKEL_DEG
            if abs(c[1]) > quer - 0.004:  # Polster müssen die Fläche treffen
                continue
            ueberlappung = min(unten, c[2] + hz) - max(unten - FINGER_LAENGE_M, c[2] - hz)
            if ueberlappung < min(0.008, 2 * hz - 0.0005):  # dünne Teile (Schiebestift): ganz überdeckt
                continue
            if abs(c[0] - kin.GREIFER_MITTE_X_M) + breite / 2 > weite / 2 + 0.001:
                continue
            return w, breite, sicher
        return None

    def _zwischen_den_fingern_geneigt(self, t_ee: np.ndarray, weite: float,
                                      unten: float) -> tuple[SimWuerfel, float, bool] | None:
        """Wie ``_zwischen_den_fingern`` bei geneigtem Werkzeug, nur Quader: Ausdehnung des Quaders entlang der
        Greiferachsen aus seinen Ecken. Polster (FINGER_BREITE_M quer, FINGER_LAENGE_M entlang der Werkzeugachse) müssen
        sich mit ihm jeweils mindestens 8 mm überdecken; sicher, wenn eine Quaderachse höchstens GREIF_WINKEL_DEG von der
        Schließrichtung abweicht und waagerecht liegt (der Stein bleibt beim Anhängen waagerecht)."""
        inv = kin.invers(t_ee)
        for w in self.wuerfel:
            if not w.quader:
                continue
            hx, hy, hz = w.halb
            ecken = np.array([(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)]) @ w.r.T + w.mitte
            lokal = np.c_[ecken, np.ones(8)] @ inv[:3].T
            lo, hi = lokal.min(0), lokal.max(0)
            breite = float(hi[0] - lo[0])
            if min(hi[1], FINGER_BREITE_M / 2) - max(lo[1], -FINGER_BREITE_M / 2) < 0.008:
                continue
            if min(hi[2], unten) - max(lo[2], unten - FINGER_LAENGE_M) < 0.008:
                continue
            mitte_x = 0.5 * float(hi[0] + lo[0])
            if abs(mitte_x - kin.GREIFER_MITTE_X_M) + breite / 2 > weite / 2 + 0.001:
                continue
            ex = t_ee[:3, 0]
            achsen = [w.r[:, i] for i in range(3)]
            fluchtend = max(abs(float(a @ ex)) for a in achsen)
            sicher = abs(ex[2]) < math.sin(math.radians(GREIF_WINKEL_DEG)) and \
                fluchtend >= math.cos(math.radians(GREIF_WINKEL_DEG))
            return w, breite, sicher
        return None

    def _greifer_takt(self, dt: float) -> None:
        """Greifer fortschreiben, in Teilschritten von höchstens 2 % des Hubs: Die Fingerspitzen sinken beim Schließen
        um 14 mm, ein flaches Teil gerät erst spät zwischen die Polster. Bei langen Takten (Zeitraffer, viele Objekte)
        schlössen sie sonst in einem Sprung hindurch."""
        teile = max(1, math.ceil(dt / GREIFER_HUB_S / 0.02))
        for _ in range(teile):
            if self._greifer_befehl is None:
                break
            self._greifer_teilschritt(dt / teile)

    def _greifer_teilschritt(self, dt: float) -> None:
        befehl = self._greifer_befehl
        if befehl is None:
            return
        art, wert = befehl
        schritt = dt / GREIFER_HUB_S
        if art == "position":
            delta = max(-schritt, min(schritt, wert - self.greifer))
        else:
            delta = -wert * schritt  # Kortex: negativ schließt
        neu = min(1.0, max(0.0, self.greifer + delta))
        if delta > 0:
            kontakt = self._zwischen_den_fingern()
            if kontakt is not None:
                w, breite, sicher = kontakt
                grenze = kin.greifer_position_fuer_weite(breite)
                if neu >= grenze:
                    neu = max(self.greifer, grenze)
                    if self.gehalten is None and sicher:
                        self._anhaengen(w, breite)
        elif delta < 0 and self.gehalten is not None and kin.greifer_weite_m(neu) > self.gehalten[2] + 0.002:
            self._loslassen()
        self.greifer = neu
        if art == "position" and abs(neu - wert) < 1e-9:
            self._greifer_befehl = None

    def _anhaengen(self, w: SimWuerfel, breite: float) -> None:
        t_ee = self.t_ee()
        c = (kin.invers(t_ee) @ np.append(w.mitte, 1.0))[:3]
        c[0] = kin.GREIFER_MITTE_X_M  # die Finger schieben den Würfel in ihre Mitte, wie am Arm knapp neben die Achse
        w.mitte = (t_ee @ np.append(c, 1.0))[:3]
        if w.quader:
            # Quader: die Achse, die der Schließrichtung am nächsten liegt, richtet sich nach ihr aus
            ee_gier = math.degrees(math.atan2(t_ee[1, 0], t_ee[0, 0]))
            phi = (ee_gier - w.gier_deg + 90.0) % 180.0 - 90.0
            w.r = kin.rot_z(math.radians(ee_gier - round(phi / 90.0) * 90.0))
        else:
            w.r = _gier(t_ee[:3, :3])  # Kanten parallel zu den Fingern
        self.gehalten = (w, kin.invers(t_ee) @ w.matrix(), breite)

    def _gehaltenen_mitfuehren(self) -> None:
        if self.gehalten is None:
            return
        w, rel, _ = self.gehalten
        t = self.t_ee() @ rel
        w.mitte, w.r = t[:3, 3].copy(), t[:3, :3].copy()

    def _loslassen(self) -> None:
        w, _, _ = self.gehalten
        self.gehalten = None
        w.r = _gier(w.r)
        fall = self._absetzen(w)
        if fall > 0.01:
            self.meldung = f"{'Stein' if w.quader else 'Würfel'} {w.id} aus {fall * 1000:.0f} mm Höhe fallen gelassen"

    def _absetzen(self, w: SimWuerfel) -> float:
        """Würfel oder Stein senkrecht auf den Tisch oder auf das Höchste darunter setzen; liefert die Fallhöhe.
        Kein Kippen: ein Stein bleibt waagerecht liegen, sobald seine Grundfläche irgendetwas überdeckt."""
        unterlage = TISCH_Z_M
        unten = w.mitte[2] - w.halb[2]
        for andere in self.wuerfel:
            if andere is w or not _ueberlappen(andere, w):
                continue
            oben = andere.mitte[2] + andere.halb[2]
            if (w.quader or andere.quader) and oben > unten + 0.005:
                continue  # liegt höher (Quader): trägt nicht
            unterlage = max(unterlage, oben)
        w.mitte = np.array([w.mitte[0], w.mitte[1], unterlage + w.halb[2]])
        return unten - unterlage

    # --- Schiebestift ----------------------------------------------------------------------------------------
    def _schieben(self) -> None:
        """Hängt ein Schiebestift im Greifer und steckt seine Spitze in der Stirnfläche eines Steins: den Stein entlang
        seiner Längsachse so weit verschieben, dass sie ihn gerade berührt."""
        if self.gehalten is None or not self.gehalten[0].schieber:
            return
        s = self.gehalten[0]
        hx, hy, hz = s.halb
        stirn = np.array([(x, y, z) for x in (-hx, hx) for y in np.linspace(-hy, hy, 3) for z in np.linspace(-hz, hz, 3)])
        stirn = stirn @ s.r.T + s.mitte
        for w in self.wuerfel:
            if w is s or not w.quader or w.schieber:
                continue
            innen = w.enthaelt(stirn, rand_m=0.0)
            if not np.any(innen):
                continue
            achse = s.r[:, 0] @ w.r  # Stiftachse im Stein
            if abs(achse[0]) < math.cos(math.radians(SCHIEB_WINKEL_DEG)):
                continue  # schräg: Kollision meldet _kollision_pruefen
            lokal = (stirn[innen] - w.mitte) @ w.r
            mitte_spitze = lokal.mean(0)
            if abs(mitte_spitze[1]) > w.halb[1] or abs(mitte_spitze[2]) > w.halb[2]:
                continue
            richtung = 1.0 if mitte_spitze[0] < 0 else -1.0  # von der näheren Stirnseite her
            weg = float(np.max(richtung * lokal[:, 0] + w.halb[0])) + 0.0002
            w.mitte = w.mitte + richtung * weg * w.r[:, 0]
            if not self._getragen(w):
                fall = self._absetzen(w)
                self.meldung = f"Stein {w.id} kippt aus dem Turm und fällt {fall * 1000:.0f} mm"

    def _getragen(self, w: SimWuerfel) -> bool:
        """Liegt die Mitte von ``w`` innerhalb seiner Stützfläche (konvexe Hülle aller Stellen der Grundfläche, unter
        denen etwas liegt, auf dem er aufliegt)? Grundfläche als Raster 15 × 7 abgetastet."""
        import cv2

        unten = w.mitte[2] - w.halb[2]
        if unten < TISCH_Z_M + 0.001:
            return True
        hx, hy = w.halb[0], w.halb[1]
        raster = np.array([(x, y, 0.0) for x in np.linspace(-hx, hx, 15) for y in np.linspace(-hy, hy, 7)])
        punkte = raster @ w.r.T + w.mitte
        getragen = np.zeros(len(punkte), bool)
        for andere in self.wuerfel:
            if andere is w or abs(andere.mitte[2] + andere.halb[2] - unten) > 0.002:
                continue
            lokal = (punkte - andere.mitte) @ andere.r
            getragen |= (np.abs(lokal[:, 0]) <= andere.halb[0]) & (np.abs(lokal[:, 1]) <= andere.halb[1])
        if getragen.sum() < 3:
            return False
        huelle = cv2.convexHull((punkte[getragen, :2] * 1e4).astype(np.float32))
        return cv2.pointPolygonTest(huelle, (float(w.mitte[0] * 1e4), float(w.mitte[1] * 1e4)), False) >= 0

    # --- Kollision ------------------------------------------------------------------------------------------
    def _hand_punkte(self) -> dict[str, np.ndarray]:
        frames = kin.greifer_frames(self.t_ee(), self.greifer)
        f = kin.vorwaerts(self.gelenke)
        frames["bracelet_link"] = f["bracelet_link"]
        frames["spherical_wrist_2_link"] = f["spherical_wrist_2_link"]
        return {n: kollision.glied_punkte(n) @ frames[n][:3, :3].T + frames[n][:3, 3] for n in HAND_GLIEDER}

    def _kollision_pruefen(self) -> str | None:
        """Beschreibung der ersten Kollision oder None."""
        finger = self._finger_punkte()
        flansch = self.t_ee()[:3, 3]
        if np.min(finger[:, 2]) < TISCH_Z_M - 0.0005 or flansch[2] < TISCH_Z_M + 0.01:
            return "Greifer stößt auf den Tisch"
        gehalten = None if self.gehalten is None else self.gehalten[0]
        for w in self.wuerfel:
            if w is not gehalten and np.any(w.enthaelt(finger)):
                return f"Finger stößt an Würfel {w.id}"
        nah = [w for w in self.wuerfel if w is not gehalten
               and float(np.linalg.norm(w.mitte - flansch)) < 0.30 + float(np.linalg.norm(w.halb))]
        if nah:
            hand = self._hand_punkte()
            namen = np.repeat(np.array(list(hand)), [len(p) for p in hand.values()])
            punkte = np.vstack(list(hand.values()))
            for w in nah:
                kugel = float(np.linalg.norm(w.halb))  # nur Punkte in der Hüllkugel genau prüfen
                in_kugel = np.einsum("ij,ij->i", punkte - w.mitte, punkte - w.mitte) < kugel * kugel
                if not in_kugel.any():
                    continue
                innen = w.enthaelt(punkte[in_kugel], rand_m=HAND_RAND_M)
                if innen.any():
                    return f"{namen[in_kugel][innen][0]} stößt an {'Stein' if w.quader else 'Würfel'} {w.id}"
        if gehalten is not None:
            hx, hy, hz = gehalten.halb
            ecken = np.array([(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)])
            ecken = np.vstack([ecken, [0.0, 0.0, -hz]]) @ gehalten.r.T + gehalten.mitte
            name = "Stein" if gehalten.quader else "Würfel"
            if np.min(ecken[:, 2]) < TISCH_Z_M - 0.0005:
                return f"{name} {gehalten.id} stößt auf den Tisch"
            for w in self.wuerfel:
                if w is not gehalten and np.any(w.enthaelt(ecken)):
                    return f"{name} {gehalten.id} stößt an {'Stein' if w.quader else 'Würfel'} {w.id}"
        return None

    # --- Szene (Team-API in der Simulation) -----------------------------------------------------------------
    def szene_setzen(self, wuerfel: list[SimWuerfel]) -> None:
        with self.sperre:
            self.gehalten = None
            self.wuerfel = wuerfel

    def stein_hinzu(self, x_m: float, y_m: float, gier_deg: float = 0.0,
                    masse_m: tuple[float, float, float] = JENGA_MASSE_M,
                    farbe: tuple[float, float, float] | None = None, schieber: bool = False) -> SimWuerfel:
        """Einen Quader (Jengastein) bei (x, y) senkrecht von oben ablegen: auf den Tisch oder auf das, was dort
        liegt (z. B. einen Würfel als Sockel). Wie ein Magazin an einer festen Greifposition."""
        with self.sperre:
            neue_id = max([w.id for w in self.wuerfel if w.quader] + [STEIN_ID_START - 1]) + 1
            hoch = max([w.mitte[2] + w.halb[2] for w in self.wuerfel] + [TISCH_Z_M]) + 1.0
            stein = SimWuerfel(neue_id, np.array([x_m, y_m, hoch]), max(masse_m),
                               kin.rot_z(math.radians(gier_deg)), tuple(float(v) for v in masse_m),
                               None if farbe is None else tuple(float(v) for v in farbe), schieber)
            self._absetzen(stein)
            if np.any(stein.enthaelt(self._finger_punkte())):
                raise ValueError("Der Greifer steht an dieser Stelle; erst wegfahren")
            self.wuerfel.append(stein)
            return stein


# --- Kameras ------------------------------------------------------------------------------------------------------


def _sticker(tag_id: int, zelle_px: int = 20) -> np.ndarray:
    """Sticker 45 mm: weißer Rand (eine Zelle), schwarzer Tag-Rand und 6 × 6 Datenzellen (36 mm schwarze Kante)."""
    import cv2

    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                                        tag_id, 8 * zelle_px, borderBits=1)
    return cv2.copyMakeBorder(tag, zelle_px, zelle_px, zelle_px, zelle_px, cv2.BORDER_CONSTANT, value=255)


_STICKER: dict[int, np.ndarray] = {}
_STRAHLEN: dict[tuple, np.ndarray] = {}


def _strahlen(intr: dict, groesse: tuple[int, int]) -> np.ndarray:
    schluessel = (intr["fx"], intr["fy"], intr["cx"], intr["cy"], groesse)
    if schluessel not in _STRAHLEN:
        v, u = np.mgrid[0:groesse[1], 0:groesse[0]].astype(float)
        _STRAHLEN[schluessel] = np.stack([(u - intr["cx"]) / intr["fx"], (v - intr["cy"]) / intr["fy"],
                                          np.ones_like(u)], axis=-1)
    return _STRAHLEN[schluessel]


def rendern(t_bk: np.ndarray, wuerfel, intr: dict, groesse: tuple[int, int], farbe: bool,
            seed: int = 0) -> np.ndarray:
    """Bild der Szene aus der Kamera ``t_bk`` (Basis ← optischer Kamera-Frame). farbe=True: BGR uint8, sonst Tiefe in
    mm (uint16, 0 = keine Messung). Strahl d = ((u−cx)/fx, (v−cy)/fy, 1): Strahlparameter = Kamera-z."""
    import cv2

    breite, hoehe = groesse
    r, o = t_bk[:3, :3], t_bk[:3, 3]
    d = _strahlen(intr, groesse) @ r.T
    with np.errstate(divide="ignore", invalid="ignore"):
        tiefe = np.where(d[..., 2] < -1e-9, (TISCH_Z_M - o[2]) / d[..., 2], np.inf)
    tiefe = np.where(tiefe > 0, tiefe, np.inf)
    if farbe:
        p = o + d * np.where(np.isfinite(tiefe), tiefe, 0.0)[..., None]
        linie = (np.abs((p[..., 0] + 0.025) % 0.05 - 0.025) < 0.0008) | (np.abs((p[..., 1] + 0.025) % 0.05 - 0.025)
                                                                          < 0.0008)
        bild = np.broadcast_to(FARBE_TISCH, (hoehe, breite, 3)) * np.where(linie, 0.88, 1.0)[..., None]
        bild = np.where(np.isfinite(tiefe)[..., None], bild, 60.0)
    t_kb = kin.invers(t_bk)
    for tag_id, t_w, halb, *rest in wuerfel:
        h = np.broadcast_to(np.asarray(halb, dtype=float), (3,))  # halbe Kanten x, y, z (Würfel: alle gleich)
        holz = FARBE_HOLZ if not rest or rest[0] is None else np.asarray(rest[0], dtype=float)
        ecken = np.array([(x, y, z, 1.0) for x in (-h[0], h[0]) for y in (-h[1], h[1])
                          for z in (-h[2], h[2])]) @ (t_kb @ t_w).T
        if np.all(ecken[:, 2] > 0.02):
            uv = ecken[:, :2] / ecken[:, 2:3] * (intr["fx"], intr["fy"]) + (intr["cx"], intr["cy"])
            x0, y0 = np.clip(np.floor(uv.min(axis=0)).astype(int) - 2, 0, (breite, hoehe))
            x1, y1 = np.clip(np.ceil(uv.max(axis=0)).astype(int) + 3, 0, (breite, hoehe))
        elif np.any(ecken[:, 2] > 0.02):
            x0, y0, x1, y1 = 0, 0, breite, hoehe
        else:
            continue
        if x1 <= x0 or y1 <= y0:
            continue
        rw, c = t_w[:3, :3], t_w[:3, 3]
        dl = d[y0:y1, x0:x1] @ rw
        ol = rw.T @ (o - c)
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-h - ol) / dl
            t2 = (h - ol) / dl
        t1 = np.where(np.isnan(t1), -np.inf, t1)
        t2 = np.where(np.isnan(t2), np.inf, t2)
        nah = np.minimum(t1, t2)
        fern = np.maximum(t1, t2)
        t_nah, t_fern = nah.max(axis=-1), fern.min(axis=-1)
        treffer = (t_fern >= t_nah) & (t_nah > 0) & (t_nah < tiefe[y0:y1, x0:x1])
        if not np.any(treffer):
            continue
        tiefe[y0:y1, x0:x1] = np.where(treffer, t_nah, tiefe[y0:y1, x0:x1])
        if not farbe:
            continue
        achse = nah.argmax(axis=-1)
        normale_z = (achse == 2) & (np.take_along_axis(dl, achse[..., None], -1)[..., 0] < 0)
        hit = ol + dl * t_nah[..., None]
        oben = treffer & normale_z & (hit[..., 2] > 0)
        seite = treffer & ~oben
        teil = bild[y0:y1, x0:x1].copy()
        welt_normale = np.eye(3)[achse] @ rw.T
        hell = 0.55 + 0.35 * np.abs(welt_normale @ np.array([0.3, -0.4, 0.87]))
        teil = np.where(seite[..., None], holz * hell[..., None], teil)
        if tag_id >= STEIN_ID_START:  # Quader (Jengastein, Platte): Oberseite in seiner Farbe, kein Tag
            bild[y0:y1, x0:x1] = np.where(oben[..., None], holz * 1.05, teil)
            continue
        if tag_id not in _STICKER:
            _STICKER[tag_id] = _sticker(tag_id)
        st = _STICKER[tag_id]
        n = st.shape[0]
        su = ((hit[..., 0] + STICKER_M / 2) / STICKER_M * n).astype(int)
        sv = ((STICKER_M / 2 - hit[..., 1]) / STICKER_M * n).astype(int)
        auf = oben & (su >= 0) & (su < n) & (sv >= 0) & (sv < n)
        grau = st[np.clip(sv, 0, n - 1), np.clip(su, 0, n - 1)].astype(float)
        oben_farbe = np.where(auf[..., None], (grau[..., None] * 0.92 + 8.0) * np.ones(3), FARBE_HOLZ * 1.05)
        teil = np.where(oben[..., None], oben_farbe, teil)
        bild[y0:y1, x0:x1] = teil
    rng = np.random.default_rng(seed)
    if farbe:
        bild = cv2.GaussianBlur(np.asarray(bild, dtype=np.float32), (0, 0), 0.7)
        bild += rng.normal(0, 2.0, bild.shape).astype(np.float32)
        return np.clip(bild, 0, 255).astype(np.uint8)
    mm = np.where(np.isfinite(tiefe) & (tiefe > TIEFE_MIN_M), tiefe * 1000.0 + rng.normal(0, 1.0, tiefe.shape), 0.0)
    return np.clip(mm, 0, 65535).astype(np.uint16)


class SimLeser:
    """Kamera der Simulation mit derselben Schnittstelle wie ``kamera.Leser``."""

    def __init__(self, welt: SimWelt, name: str, hz: float = 5.0):
        self.welt, self.name, self.hz = welt, name, hz
        self.farbe = name == "farbe"
        self.intr = FARBE_INTR if self.farbe else TIEFE_INTR
        self.groesse = FARBE_GROESSE if self.farbe else TIEFE_GROESSE
        self.t_ee_kamera = kin.T_EE_FARBE if self.farbe else kin.T_EE_TIEFE
        self._an = False
        self._bild: np.ndarray | None = None
        self._zeit = 0.0
        self._zaehler = 0
        self._neu = threading.Condition()
        self._seed = 0
        self.fehler = None

    @property
    def laeuft(self) -> bool:
        return self._an

    def bild(self) -> np.ndarray:
        pose, wuerfel = self.welt.schnappschuss()
        self._seed += 1
        t_bk = pose @ kin.invers(self.welt.werkzeug) @ self.t_ee_kamera
        return rendern(t_bk, wuerfel, self.intr, self.groesse, self.farbe, seed=self._seed)

    def start(self) -> None:
        if self._an:
            return
        self._an = True
        threading.Thread(target=self._schleife, name=f"sim-kamera-{self.name}", daemon=True).start()

    def stop(self) -> None:
        self._an = False
        with self._neu:
            self._bild = None
            self._neu.notify_all()

    def _schleife(self) -> None:
        while self._an:
            b = self.bild()
            with self._neu:
                self._bild, self._zeit = b, time.time()
                self._zaehler += 1
                self._neu.notify_all()
            time.sleep(1.0 / self.hz)

    def letztes(self):
        with self._neu:
            return self._bild, self._zeit, self._zaehler

    def naechstes(self, nach: int, zeitlimit_s: float = 3.0):
        ende = time.time() + zeitlimit_s
        with self._neu:
            while self._zaehler <= nach and self._an:
                rest = ende - time.time()
                if rest <= 0:
                    break
                self._neu.wait(rest)
            return self._bild, self._zeit, self._zaehler

    def frisch(self, anzahl: int = 1, zeitlimit_s: float = 5.0) -> list[np.ndarray]:
        return [self.bild() for _ in range(anzahl)]


# --- Betrieb ------------------------------------------------------------------------------------------------------


def aufbauen(kante_m: float = 0.070, zeitraffer: float = 1.0, wuerfel: list[SimWuerfel] | None = None,
             schluessel: str = "sim", tisch_grenze_m: float = -0.025):
    """Dashboard mit simuliertem Arm (Start in der Home-Pose) und Kameras; liefert (Dashboard, Welt).
    tisch_grenze_m: Tischhöhe für die Arbeitsraumgrenze wie ``server.py --tisch-mm`` (Standard −25 mm wie am echten Server,
    der Tisch der Simulation liegt bei ``TISCH_Z_M``). So lehnt die Simulation dieselben Posen ab wie der Arm."""
    import shutil

    import arm as arm_mod
    import server

    home_original = server.KONFIG / "home_pose.json"
    home = arm_mod.home_laden(home_original)
    welt = SimWelt(home["gelenke_deg"] if home else [0.0, 15.0, 180.0, 230.0, 0.0, 55.0, 90.0],
                   start_szene(kante_m) if wuerfel is None else wuerfel, zeitraffer)
    welt.start()
    arm = arm_mod.Arm(kortex_sim(welt), router=None, arbeitsraum=kin.Arbeitsraum(tisch_z_m=tisch_grenze_m))
    arm.start()
    leser = {"farbe": SimLeser(welt, "farbe"), "tiefe": SimLeser(welt, "tiefe")}
    db = server.Dashboard(arm, leser, {"farbe": dict(FARBE_INTR), "tiefe": dict(TIEFE_INTR)},
                          schluessel=schluessel, freigabe=True)
    db.simulation = welt
    db.wuerfel_kante_m = kante_m
    # eigene Dateien, damit die Simulation die Home-Pose und Kalibrierung des echten Arms nicht überschreibt
    db.home_pfad = server.KONFIG / "home_pose_sim.json"
    if not db.home_pfad.exists() and home_original.exists():
        shutil.copyfile(home_original, db.home_pfad)
    db.kamera_konfig_pfad = server.KONFIG / "kamera_farbe_sim.json"
    db.park_pfad = server.KONFIG / "park_pose_sim.json"

    def szene(d: dict) -> dict:
        if d.get("zufall") is not None:
            neu = zufalls_szene(int(d["zufall"]), int(d.get("anzahl", 6)), db.wuerfel_kante_m)
        elif d.get("wuerfel") is not None:
            neu = [SimWuerfel(int(w["id"]), np.array([float(w["x_m"]), float(w["y_m"]),
                                                      TISCH_Z_M + db.wuerfel_kante_m / 2]),
                              db.wuerfel_kante_m, kin.rot_z(math.radians(float(w.get("gier_deg", 0.0)))))
                   for w in d["wuerfel"]]
        else:
            neu = start_szene(db.wuerfel_kante_m)
        if db.ablauf.status.get("laeuft") or db.arm.zustand().get("bewegt"):
            raise arm_mod.BewegungAbgelehnt("erst warten, bis der Arm steht")
        welt.szene_setzen(neu)
        db.ablauf.losgelassen()
        return {"wuerfel": len(neu)}

    def stein(d: dict) -> dict:
        """Einen Jengastein (Quader ohne Tag) ablegen: {"x_m", "y_m", "gier_deg", optional "masse_m": [l, b, h],
        "farbe_bgr", "schieber": true für einen Schiebestift}."""
        masse = tuple(float(v) for v in d.get("masse_m") or JENGA_MASSE_M)
        if len(masse) != 3 or not all(0.005 <= v <= 0.2 for v in masse):
            raise ValueError("masse_m: drei Längen zwischen 5 und 200 mm")
        if db.ablauf.status.get("laeuft") or db.arm.zustand().get("bewegt"):
            raise arm_mod.BewegungAbgelehnt("erst warten, bis der Arm steht")
        farbe = d.get("farbe_bgr")
        if farbe is not None and (len(farbe) != 3 or not all(0 <= float(v) <= 255 for v in farbe)):
            raise ValueError("farbe_bgr: drei Werte 0–255 (Blau, Grün, Rot)")
        s = welt.stein_hinzu(float(d["x_m"]), float(d["y_m"]), float(d.get("gier_deg", 0.0)), masse, farbe,
                             bool(d.get("schieber", False)))
        return {"id": s.id, "mitte_mm": [round(float(v) * 1000, 1) for v in s.mitte]}

    db.sim_szene = szene
    db.sim_stein = stein
    return db, welt


def betreiben(a) -> int:
    """Simulation als Server betreiben (``server.py --sim``)."""
    db, welt = aufbauen(a.wuerfel_mm / 1000.0, a.zeitraffer, tisch_grenze_m=a.tisch_mm / 1000.0)
    import server

    srv = server.server_starten(db, a)
    print("SIMULATION: kein echter Arm. Zurücksetzen der Würfel: POST /api/sim/szene")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for l in db.leser.values():
            l.stop()
        db.arm.stop()
        welt.stop()
        srv.server_close()
    return 0
