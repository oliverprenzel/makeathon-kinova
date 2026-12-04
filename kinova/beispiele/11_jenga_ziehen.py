"""Jenga spielen: einen Stein mit einem Schiebestift aus dem Turm drücken, auf der anderen Seite mit geneigtem Greifer
fassen, herausziehen, in der Area ablegen und von dort oben auf den Turm legen. Vorlage: jenga_play.py für den
Franka FR3 (dort Stäbe an den Fingern, hier ein loser Stift, den der Greifer aus einem Halter nimmt).

Warum ein Stift? Der Stein muss so weit heraus, dass die Finger ihn auf der anderen Seite fassen können (hier 28 mm).
Dazu muss etwas 28 mm tief in den 15 × 25 mm engen Kanal, den er hinterlässt. Die geschlossenen Robotiq-Finger sind
dafür zu dick (Polster allein 22 mm breit). Der Stift liegt quer zwischen den Fingern und ragt zur Seite ohne Kamera
heraus; dort reicht die Hand nur 37 mm über die Greifermitte (Greifergehäuse, Armband), die Kamera auf der
Gegenseite bis 74 mm. Der Stift muss so lang sein, dass die Hand beim Schieben noch vor der Turmwand bleibt:
Überstand vor der Greifermitte = Schiebetiefe + Freiraum der Hand. In der Simulation (Turm 12 Lagen, Hand als Mesh)
stößt ein 70 mm langer Stift (58 mm Überstand) mit dem Greifergehäuse an die Lagen darüber, 80 mm gehen; 100 mm lassen
Reserve für Ungenauigkeit am echten Arm. --stift-mm und --nur-schieben probieren das aus.

Warum geneigt greifen? Senkrecht von oben stieße die Hand an die Lagen über dem Stein (Armband 90 mm breit), dafür
müsste der Stein so weit heraus, dass er kippt. Um 30° vom Turm weg geneigt bleibt die Hand vor der Turmwand (ab
etwa 28°). Waagerecht wäre noch freier, erreicht der Kinova hier aber kaum (nur knapp über dem Tisch). Geneigt
erreicht er den Turm nur, wenn das Werkzeug vom Roboter weg zeigt (Richtung +x); deshalb steht der Turm um 45°
gedreht wie beim FR3: Beide Lagen lassen sich dann zum Roboter hin herausdrücken und schräg nach außen fassen.
Nach einer kartesischen Drehung steht der Arm oft so, dass eine spätere Gerade am Gelenkanschlag endet. Deshalb
rechnet das Programm mit der Nennkinematik (simulation/kinematik.py) eine Gelenkstellung aus, von der aus alle
Geraden des Griffs gehen, und neigt per Gelenkfahrt hoch über dem Turm.

Ablauf pro Zug:
  1. Stift aus dem Halter nehmen (Werkzeug senkrecht, Finger quer zum Stift an seinem hinteren Ende).
  2. Schieben: Stift waagerecht in Höhe der Steinmitte entlang der Steinachse; Stein um SCHIEBEN_MM herausdrücken.
  3. Stift zurück in den Halter.
  4. Werkzeug um 30° neigen, das überstehende Ende an den Seitenflächen greifen, Stein herausziehen.
  5. Stein (noch geneigtes Werkzeug, Stein waagerecht) mitten in der Area ablegen, per Gelenkfahrt nach Home.
  6. Wie 10_jenga_turm.py: Stein in der Area per Farbbild finden, von oben greifen, oben auf den Turm legen.

Grenzen: Ob ein Stein klemmt (die Lage darüber trägt), prüft das Programm noch nicht; in der Simulation lässt sich jeder
Stein schieben. Am FR3 wird das an der Kraft beim Anschieben erkannt; die Team-API liefert keine Kräfte.

Turm: auf zwei Würfeln wie in 10_jenga_turm.py, hier diagonal. Die Steine verdecken deren Tags; in der Simulation ist
die Lage bekannt, am echten Arm mit --turm angeben (Mitte, Gier der untersten Lage, Oberseite der Würfel).

Aufruf (im Projektordner):
  .venvKinova/Scripts/python kinova/beispiele/11_jenga_ziehen.py
  .venvKinova/Scripts/python kinova/beispiele/11_jenga_ziehen.py --zuege 1:1 2:0 --stift-mm 120
  .venvKinova/Scripts/python kinova/beispiele/11_jenga_ziehen.py --nur-schieben --stift-mm 80   # Stiftlänge testen
  .venvKinova/Scripts/python kinova/beispiele/11_jenga_ziehen.py --turm 450 -100 45 33 --area-z 13   # echter Arm
"""

import argparse
import importlib
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parents[1] / "simulation"))
j = importlib.import_module("10_jenga_turm")  # Steine in der Area finden und auflegen
import kinematik as kin  # noqa: E402  Nennkinematik des Gen3 (nur numpy): Gelenkstellung für das geneigte Greifen
from kinova_team import Abgelehnt, Roboter  # noqa: E402  (Pfad setzt 10_jenga_turm)

STEIN_L, STEIN_B, STEIN_H = j.STEIN_L, j.STEIN_B, j.STEIN_H
TURM_HALB = 1.5 * STEIN_B + j.STEIN_ABSTAND  # 39,5 mm: so weit stehen die Querlagen vor (Stirnseiten 37,5 mm)
TISCH_Z_SIM = -27.0
WUERFEL_SIM = 60.0

# Turm (Simulation): Mitte, um 45° gedreht; die beiden Würfel liegen auf der Diagonalen, Lage 0 quer dazu
TURM_MITTE_SIM = (450.0, -100.0)
TURM_GIER_SIM = 45.0

# Schiebestift und Halter (am echten Arm fest auf den Tisch schrauben und auf etwa 1 mm genau einmessen)
STIFT_QUER = 8.0  # quadratischer Querschnitt (mm); im 15 mm hohen Kanal ±3,5 mm Spiel
STIFT_GRIFF = 12.0  # Greifermitte so weit vom hinteren Ende (Polster 22 mm breit)
HALTER_MM = (300.0, -250.0)  # Mitte des Halters; der Stift liegt darauf entlang x, Spitze nach −x
HALTER_MASSE = (40.0, 40.0, 50.0)
HALTER_OBEN_Z = TISCH_Z_SIM + HALTER_MASSE[2]  # Oberseite des Halters (Basis-z, mm)
STIFT_HINTEN = 32.0  # so weit ragt der Stift hinten über den Halter (Platz für die Finger)
HALTER_GIER = 90.0  # Gier beim Greifen des Stifts: Spitze zeigt nach −x (genau so, nicht ±180° gewendet); die
#                     beiden Schieberichtungen liegen ±45° daneben
HALTER_FARBE_SIM, STIFT_FARBE_SIM = (90, 90, 90), (40, 80, 170)

# Robotiq 2F-85: Fingerspitzen unter dem Werkzeugpunkt, je nach Weite (aus dem Robotiq-Modell; am Arm nachmessen)
SPITZE_ZU_8 = 43.0  # Stift (8 mm) gegriffen
SPITZE_ZU_25 = 42.6  # Stein über die Breite (25 mm) gegriffen

SCHIEBEN_MM = 28.0  # so weit wird der Stein herausgedrückt (Mitte bleibt 9,5 mm im Turm: kippt nicht)
SCHIEB_ANLAUF = 15.0  # Stiftspitze so weit vor der Turmwand ansetzen
LANGSAM = 20.0  # mm/s am Turm
NEIGUNG = 30.0  # Werkzeug beim Greifen so weit vom Turm weg geneigt (°)
SPITZE_VOR_WAND = 17.0  # Mitte der Fingerspitzen so weit vor der Turmwand: die turmseitige Fingerkante (14 mm neben der
#                         Mitte) steht durch die Neigung 12 mm weiter vor
SPITZE_UEBER_MITTE = 0.5  # Fingerspitzen so hoch über der Steinmitte: die abgewandte Fingerkante liegt durch die Neigung
#                           7 mm tiefer und bleibt so 1 mm über der Steinunterseite (sonst stößt sie beim Ablegen auf)
ANFAHRT = 60.0  # entlang der Werkzeugachse so weit vor dem Greifpunkt neigen
RAUS_MM = STEIN_L - SCHIEBEN_MM + (TURM_HALB - STEIN_L / 2) + 5.0  # so weit ziehen: inneres Ende 5 mm vor der Wand
ABLEGEN_H = 3.0  # Stein so hoch über der Area loslassen
SICHER_H = 60.0  # Stift bzw. Finger so hoch über der Turmspitze
TEMPO = j.TEMPO


def drehung_geneigt(d, neigung: float) -> np.ndarray:
    """Werkzeugachsen (Spalten x, y, z) in der Basis: Schließrichtung waagerecht quer zu d, Werkzeugachse z um
    ``neigung`` aus der Senkrechten Richtung d gekippt (d zeigt zum Turm)."""
    a = math.radians(neigung)
    x = np.array([-d[1], d[0], 0.0])
    z = np.array([math.sin(a) * d[0], math.sin(a) * d[1], -math.cos(a)])
    return np.c_[x, np.cross(z, x), z]


def euler(rm: np.ndarray) -> tuple[float, float, float]:
    """Kinova-Euler-Winkel (θx, θy, θz) einer Drehmatrix: R = Rz(θz) · Ry(θy) · Rx(θx)."""
    ty = math.asin(max(-1.0, min(1.0, -rm[2, 0])))
    return (math.degrees(math.atan2(rm[2, 1], rm[2, 2])), math.degrees(ty),
            math.degrees(math.atan2(rm[1, 0], rm[0, 0])))


def gelenke_fuer_bahn(q_jetzt, rm: np.ndarray, punkte: list[np.ndarray], versuche: int = 40):
    """Gelenkstellung für die Pose (punkte[0], rm), von der aus alle Geraden punkte[0] → punkte[1] → … mit fester
    Orientierung ohne Gelenkanschlag gehen (der Arm folgt Geraden per inverser Kinematik; landet er nach einer
    kartesischen Drehung in einer ungünstigen Stellung, bricht eine spätere Gerade am Anschlag ab). Sucht mit
    verschiedenen Startwerten und nimmt die Lösung mit der größten Reserve; None, wenn keine passt."""
    rng = np.random.default_rng(0)
    werkzeug = kin.WERKZEUG_STANDARD
    beste, beste_reserve = None, 5.0  # mindestens 5° Reserve an jedem begrenzten Gelenk
    for k in range(versuche):
        start = np.asarray(q_jetzt, float) if k == 0 else rng.uniform(0.0, 360.0, 7)
        q, fehler_m, _ = kin.inverse_kinematik(kin.transform(rm, punkte[0] / 1000.0), start, werkzeug)
        if fehler_m > 1e-3:
            continue
        reserve = min(kin.anschlag_reserven(q).values())
        q_bahn = q
        for a, b in zip(punkte, punkte[1:]):
            n = max(2, int(np.linalg.norm(b - a) / 10.0))
            for i in range(1, n + 1):
                t = kin.transform(rm, (a + (b - a) * i / n) / 1000.0)
                q_neu, fehler_m, _ = kin.inverse_kinematik(t, q_bahn, werkzeug, iterationen=60)
                sprung = float(np.max(np.abs((q_neu - q_bahn + 180.0) % 360.0 - 180.0)))
                if fehler_m > 2e-3 or sprung > 20.0:
                    reserve = -1.0
                    break
                reserve = min(reserve, min(kin.anschlag_reserven(q_neu).values()))
                q_bahn = q_neu
            if reserve < 0:
                break
        if reserve > beste_reserve:
            beste, beste_reserve = q, reserve
    return None if beste is None else [float(v) for v in beste]


def stift_gier(p) -> float:
    """Gier (senkrechtes Werkzeug), bei der der Stift in Richtung p zeigt (er ragt zur −y-Seite des Werkzeugs)."""
    return math.degrees(math.atan2(-p[0], p[1]))


def lage_info(turm: dict, lage: int) -> tuple[float, np.ndarray]:
    """Gier der Lage und Schieberichtung p (Einheitsvektor entlang der Steinachse). Der Stein steht danach auf der
    Seite −p über; das geneigte Werkzeug greift ihn in Richtung d = −p. d zeigt immer vom Roboter weg (+x): zum
    Roboter hin geneigt erreicht der Arm den Turm nicht."""
    gier = j.gier_normiert(turm["gier"] + (90.0 if lage % 2 else 0.0))
    e = np.array([math.cos(math.radians(gier)), math.sin(math.radians(gier))])
    return gier, (-e if e[0] > 0 else e)


def stift_greifpunkt() -> tuple[float, float, float]:
    """Werkzeugpunkt zum Greifen des Stifts im Halter: Finger am hinteren Ende, Spitzen 1 mm unter dem Stift."""
    hinten_x = HALTER_MM[0] + HALTER_MASSE[0] / 2 + STIFT_HINTEN
    return hinten_x - STIFT_GRIFF, HALTER_MM[1], HALTER_OBEN_Z - 1.0 + SPITZE_ZU_8


def stift_nehmen(r, sicher_z: float) -> None:
    x, y, z = stift_greifpunkt()
    r.fahre_zu(x, y, max(sicher_z, z + 60), gier_deg=HALTER_GIER, tempo_mm_s=TEMPO)
    r.oeffnen()
    r.fahre_zu(z_mm=z, tempo_mm_s=TEMPO)
    r.schliessen()
    weite = r.greifer_weite_mm()
    if abs(weite - STIFT_QUER) > 3:
        r.oeffnen()
        r.fahre_zu(z_mm=z + 60, tempo_mm_s=TEMPO)
        sys.exit(f"Stift nicht gegriffen (Weite {weite:.1f} mm)")
    r.fahre_zu(z_mm=max(sicher_z, z + 60), tempo_mm_s=TEMPO)


def stift_ablegen(r, sicher_z: float) -> None:
    x, y, z = stift_greifpunkt()
    r.fahre_zu(x, y, max(sicher_z, z + 60), gier_deg=HALTER_GIER, tempo_mm_s=TEMPO)
    r.fahre_zu(z_mm=z + 1.0, tempo_mm_s=TEMPO)
    r.oeffnen()
    r.fahre_zu(z_mm=max(sicher_z, z + 60), tempo_mm_s=TEMPO)


def schieben(r, turm: dict, lage: int, platz: int, stift_laenge: float, sicher_z: float) -> tuple:
    """Stein (lage, platz 0..2) mit dem Stift um SCHIEBEN_MM herausdrücken. Liefert die Platzmitte (x, y), die Höhe
    der Steinmitte und die Schieberichtung p."""
    _, p = lage_info(turm, lage)
    x, y, unterseite, _ = j.turm_plaetze(lage + 1, turm)[3 * lage + platz]
    mitte = np.array([x, y])
    mitte_z = unterseite + STEIN_H / 2
    ueberstand = stift_laenge - STIFT_GRIFF  # Stiftspitze vor der Greifermitte
    z = mitte_z - STIFT_QUER / 2 - 1.0 + SPITZE_ZU_8  # Stiftmitte auf Höhe der Steinmitte

    def tcp(spitze: float) -> tuple[float, float]:
        """Werkzeugpunkt, wenn die Stiftspitze bei ``spitze`` (entlang p, ab Platzmitte) steht."""
        return tuple(mitte + (spitze - ueberstand) * p)

    start = tcp(-(TURM_HALB + SCHIEB_ANLAUF))
    print(f"  schieben: Lage {lage}, Platz {platz}, Richtung ({p[0]:+.2f}, {p[1]:+.2f})")
    r.fahre_zu(*start, sicher_z, gier_deg=stift_gier(p), tempo_mm_s=TEMPO)
    r.fahre_zu(z_mm=z, tempo_mm_s=TEMPO)
    r.fahre_zu(*tcp(-STEIN_L / 2 + SCHIEBEN_MM), tempo_mm_s=LANGSAM)
    r.fahre_zu(*start, tempo_mm_s=TEMPO)
    r.fahre_zu(z_mm=sicher_z, tempo_mm_s=TEMPO)
    return mitte, mitte_z, p


def herausziehen(r, platz: np.ndarray, mitte_z: float, p: np.ndarray, sicher_z: float) -> tuple:
    """Überstehendes Ende mit geneigtem Werkzeug greifen und den Stein herausziehen. Liefert die Werkzeugdrehung und
    die Lage der Steinmitte relativ zum Werkzeugpunkt (in Werkzeugachsen), fürs Ablegen."""
    d = -p  # zum Turm hin
    rm = drehung_geneigt(d, NEIGUNG)
    winkel = euler(rm)
    spitze = np.array([*(platz - (TURM_HALB + SPITZE_VOR_WAND) * d), mitte_z + SPITZE_UEBER_MITTE])
    tcp = spitze - rm[:, 2] * SPITZE_ZU_25
    vor = tcp - rm[:, 2] * ANFAHRT
    oben = np.array([vor[0], vor[1], sicher_z])
    raus = tcp + np.array([*(-RAUS_MM * d), 0.0])
    raus_oben = np.array([raus[0], raus[1], sicher_z])
    stein = np.array([*(platz + SCHIEBEN_MM * p), mitte_z])
    print(f"  greifen: Werkzeug {NEIGUNG:.0f}° geneigt (theta {winkel[0]:.0f}/{winkel[1]:.0f}/{winkel[2]:.0f}), "
          f"herausziehen ...")
    q = gelenke_fuer_bahn(r.gelenke(), rm, [oben, vor, tcp, raus, raus_oben, area_ueber(rm, stein - tcp)])
    if q is None:
        sys.exit("Keine Gelenkstellung gefunden, mit der der Arm den Stein geneigt greifen und ablegen kann.")
    r.fahre_zu(*oben, tempo_mm_s=TEMPO)
    r.gelenke_anfahren(q)  # hoch über dem Turm neigen, per Gelenkfahrt (schneller als 3 °/s kartesisch)
    r.fahre_zu(*oben, theta_deg=winkel, tempo_mm_s=TEMPO)  # Nennkinematik ≈ 7 mm ungenau: Pose genau nachfahren
    r.oeffnen()
    r.fahre_zu(*vor, theta_deg=winkel, tempo_mm_s=TEMPO)
    r.fahre_zu(*tcp, theta_deg=winkel, tempo_mm_s=LANGSAM)
    r.schliessen()
    weite = r.greifer_weite_mm()
    if abs(weite - STEIN_B) > 4:
        r.oeffnen()
        r.fahre_zu(*vor, theta_deg=winkel, tempo_mm_s=TEMPO)
        sys.exit(f"Stein nicht gegriffen (Weite {weite:.1f} mm statt {STEIN_B:.0f})")
    r.fahre_zu(*raus, theta_deg=winkel, tempo_mm_s=LANGSAM)
    r.fahre_zu(z_mm=sicher_z, theta_deg=winkel, tempo_mm_s=TEMPO)
    return rm, winkel, rm.T @ (stein - tcp)  # Steinmitte im Werkzeug, fürs Ablegen


AREA_FLAECHE_Z = TISCH_Z_SIM + j.AREA_HOEHE_SIM  # am echten Arm mit --area-z überschrieben


def area_ablage(rm: np.ndarray, stein_im_werkzeug: np.ndarray) -> np.ndarray:
    """Werkzeugpunkt, mit dem der gehaltene Stein mitten in der Area knapp über der Fläche liegt."""
    ziel = np.array([*j.AREA_MM, AREA_FLAECHE_Z + STEIN_H / 2 + ABLEGEN_H])
    return ziel - rm @ stein_im_werkzeug


def area_ueber(rm: np.ndarray, stein_im_werkzeug: np.ndarray) -> np.ndarray:
    return area_ablage(rm, stein_im_werkzeug) + np.array([0.0, 0.0, 80.0])


def in_area_ablegen(r, rm: np.ndarray, winkel, stein_im_werkzeug: np.ndarray) -> None:
    """Gehaltenen Stein (waagerecht, Werkzeug geneigt) mitten in der Area ablegen, dann per Gelenkfahrt nach Home
    (Werkzeug wieder senkrecht)."""
    tcp, ueber = area_ablage(rm, stein_im_werkzeug), area_ueber(rm, stein_im_werkzeug)
    r.fahre_zu(*ueber, theta_deg=winkel, tempo_mm_s=TEMPO)
    r.fahre_zu(*tcp, theta_deg=winkel, tempo_mm_s=TEMPO)
    r.oeffnen()  # ganz, das Auflegen greift danach über die Steinlänge
    r.fahre_zu(*ueber, theta_deg=winkel, tempo_mm_s=TEMPO)
    r.home()


def auflegen(r, turm: dict, index: int, flaeche_z, fahr_z: float):
    """Wie 10_jenga_turm.py: einen Stein in der Area finden und auf Platz ``index`` legen (Werkzeug senkrecht)."""
    x, y, unterseite, lagen_gier = j.turm_plaetze(index // 3 + 1, turm)[index]
    ablage_z = j.tcp_z(unterseite) + j.LOSLASSEN_H
    fahr_z = max(fahr_z, ablage_z + j.ANFAHRT_H)
    j.area_blick(r, flaeche_z, fahr_z)
    flaeche_z, steine = j.steine_finden(r)
    stein = j.stein_waehlen(steine, lagen_gier)
    if stein is None:
        for s in steine:
            print(f"  Objekt bei x {s['x']:.0f} y {s['y']:.0f}: {s['grund']}")
        sys.exit("Kein greifbarer Stein in der Area gefunden.")
    greif_z = j.tcp_z(stein["oben"] - STEIN_H)
    hoch = max(greif_z + j.ANFAHRT_H, fahr_z)
    g = j.greifer_gier(stein["gier"], r.pose()["theta_z_deg"])
    print(f"  auflegen: Stein bei x {stein['x']:.0f} y {stein['y']:.0f} -> Lage {index // 3}, Platz {index % 3}")
    r.fahre_zu(stein["x"], stein["y"], hoch, gier_deg=g, tempo_mm_s=TEMPO)
    r.fahre_zu(z_mm=greif_z, tempo_mm_s=TEMPO)
    r.schliessen()
    if abs(r.greifer_weite_mm() - STEIN_L) > 5:
        sys.exit("Greifen in der Area fehlgeschlagen")
    r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)
    r.fahre_zu(x, y, hoch, gier_deg=j.greifer_gier(lagen_gier, g), tempo_mm_s=TEMPO)
    r.fahre_zu(z_mm=ablage_z, tempo_mm_s=TEMPO)
    r.oeffnen()
    r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)
    return flaeche_z


def zuege_lesen(texte: list[str]) -> list[tuple[int, int]]:
    zuege = []
    for t in texte:
        lage, platz = (int(v) for v in t.split(":"))
        if not 0 <= platz <= 2:
            raise ValueError(f"Platz 0..2 erwartet: {t}")
        zuege.append((lage, platz))
    return zuege


def sim_aufbauen(r, lagen: int, stift_laenge: float) -> dict:
    """Simulation: Würfel, fertiger Turm, Area, Halter und Stift hinlegen; liefert den Turm."""
    g = math.radians(TURM_GIER_SIM - 90.0)  # Verbindungslinie der Würfel quer zur untersten Lage
    a = (WUERFEL_SIM + 2.0) / 2
    sockel = [{"x": TURM_MITTE_SIM[0] + s * a * math.cos(g), "y": TURM_MITTE_SIM[1] + s * a * math.sin(g),
               "oben": TISCH_Z_SIM + WUERFEL_SIM} for s in (-1, 1)]
    r.sim_szene(wuerfel=[{"id": 201 + i, "x_mm": s["x"], "y_mm": s["y"], "gier_deg": math.degrees(g)}
                         for i, s in enumerate(sockel)])
    turm = j.turm_aus_sockeln(*sockel)
    for x, y, _, gier in j.turm_plaetze(lagen, turm):
        r.sim_stein(x, y, gier, (STEIN_L, STEIN_B, STEIN_H))
    r.sim_stein(*j.AREA_MM, 0.0, (*j.AREA_GROESSE_MM, j.AREA_HOEHE_SIM), j.AREA_FARBE_SIM)
    r.sim_stein(*HALTER_MM, 0.0, HALTER_MASSE, HALTER_FARBE_SIM)
    hinten_x = HALTER_MM[0] + HALTER_MASSE[0] / 2 + STIFT_HINTEN
    r.sim_stein(hinten_x - stift_laenge / 2, HALTER_MM[1], 0.0, (stift_laenge, STIFT_QUER, STIFT_QUER),
                STIFT_FARBE_SIM, schieber=True)
    return turm


def sim_meldung(r) -> str | None:
    return (r.zustand().get("simulation") or {}).get("meldung")


def main() -> None:
    global AREA_FLAECHE_Z
    a = argparse.ArgumentParser(description="Kinova: Jenga-Steine mit einem Schiebestift ziehen und oben auflegen")
    a.add_argument("--lagen", type=int, default=6, help="so viele vollständige Lagen hat der Turm am Anfang")
    a.add_argument("--zuege", nargs="+", default=["1:1", "2:1", "3:1"],
                   help="Steine als Lage:Platz (Lage 0 = unten, Platz 0..2, 1 = Mitte)")
    a.add_argument("--stift-mm", type=float, default=100.0, help="Länge des Schiebestifts")
    a.add_argument("--nur-schieben", action="store_true", help="nur schieben (Stiftlänge testen), nicht ziehen")
    a.add_argument("--turm", type=float, nargs=4, metavar=("X", "Y", "GIER", "OBEN"),
                   help="echter Arm: Turmmitte, Gier der untersten Lage und Oberseite der Würfel (mm, °)")
    a.add_argument("--area-z", type=float, help="echter Arm: Höhe der Area-Oberfläche (mm)")
    args = a.parse_args()
    zuege = zuege_lesen(args.zuege)

    with Roboter() as r:
        sim = bool(r.zustand().get("simulation"))
        try:
            if sim:
                turm = sim_aufbauen(r, args.lagen, args.stift_mm)
                flaeche_z = AREA_FLAECHE_Z
            else:
                if args.turm is None or args.area_z is None:
                    sys.exit("Am echten Arm --turm X Y GIER OBEN und --area-z angeben.")
                turm = dict(zip(("x", "y", "gier", "oben"), args.turm))
                flaeche_z = args.area_z
                AREA_FLAECHE_Z = args.area_z
                input("Arm bewegt sich gleich. Arbeitsraum frei, Person am Not-Halt? [Enter] ")
            r.home()
            r.oeffnen()
            belegt = [[True] * 3 for _ in range(args.lagen)]
            oben_index = 3 * args.lagen  # nächster freier Platz oben
            beginn = time.time()
            erledigt = 0
            for n, (lage, platz) in enumerate(zuege):
                # Regel: nicht aus der obersten vollständigen Lage und nicht aus der unvollständigen darüber
                if lage > oben_index // 3 - 2 or lage >= len(belegt) or not belegt[lage][platz]:
                    print(f"Zug {lage}:{platz} übersprungen (zu weit oben oder schon leer)")
                    continue
                t0 = time.time()
                print(f"Zug {n + 1}: Lage {lage}, Platz {platz}")
                sicher_z = turm["oben"] + (oben_index // 3 + 1) * STEIN_H + SICHER_H + SPITZE_ZU_8
                stift_nehmen(r, sicher_z)
                platz_xy, mitte_z, p = schieben(r, turm, lage, platz, args.stift_mm, sicher_z)
                stift_ablegen(r, sicher_z)
                if args.nur_schieben:
                    print(f"Zug {n + 1}: geschoben in {time.time() - t0:.0f} s")
                    continue
                rm, winkel, stein_rel = herausziehen(r, platz_xy, mitte_z, p, sicher_z)
                belegt[lage][platz] = False
                in_area_ablegen(r, rm, winkel, stein_rel)
                flaeche_z = auflegen(r, turm, oben_index, flaeche_z, sicher_z)
                oben_index += 1
                erledigt += 1
                print(f"Zug {n + 1} fertig in {time.time() - t0:.0f} s")
            r.home()
            print(f"Fertig: {erledigt} Züge in {time.time() - beginn:.0f} s.")
            if sim_meldung(r):
                print("Simulation meldet:", sim_meldung(r))
        except Abgelehnt as fehler:
            print("abgebrochen:", fehler)
            print(f"Pose jetzt: {r.pose()}")
            if sim_meldung(r):
                print("Simulation meldet:", sim_meldung(r))


if __name__ == "__main__":
    main()
