"""Jenga-Turm mit beliebig vielen Lagen: Steine aus einer Ablagefläche (Area) holen, per Tiefenbild finden und
stapeln, 3 Steine pro Lage, jede Lage um 90° gedreht. Vorlage: jenga_stack.py für den Franka FR3.

Aufbau:
- Area: eine erhöhte Fläche (Kiste oder Brett, in der Simulation eine Platte 200 × 200 × 40 mm). Der Mensch legt
  Steine beliebig darauf, flach und mit etwas Abstand zueinander. Direkt auf dem Tisch geht es nicht: Der Server
  verlangt, dass die Fingerspitzen bei geschlossenem Greifer mindestens 10 mm über der Tischgrenze bleiben, ein
  15 mm hoher Stein wäre dann nicht mehr zu fassen.
- Turm: steht auf zwei gleichen Würfeln (201, 202) mit kleinem Spalt. Die Steine der untersten Lage liegen quer
  zur Verbindungslinie und damit mit voller Breite auf, der mittlere über dem Spalt auf beiden Würfeln. Die
  Würfel werden über ihre Tags eingemessen (dicht nebeneinander verschmilzt das Tiefenbild sie zu einem Objekt).

Steine finden: Die Kamera schaut von oben auf die Area. Alles, was mindestens eine halbe Steinhöhe über der
Fläche liegt, wird zu Objekten zusammengefasst; ein Objekt mit Oberseite von etwa 75 × 25 mm ist ein Stein, mit
Mitte, Höhe und Richtung. Gegriffen wird nur ein Stein, an dessen Stirnseiten Platz für die Finger ist.

Vor-Orientierung ist freiwillig: Liegt ein Stein schon in der Richtung der aktuellen Lage, nimmt der Arm ihn
zuerst, dann muss er sich unterwegs nicht drehen (bei 50 mm/s dreht er nur etwa 3 °/s, 90° kosten 30 s).
Sonst nimmt er einen anderen und dreht. Der Mensch entscheidet.

Die Steine werden an den Stirnseiten gegriffen (Finger schließen entlang der Länge). So stoßen die Finger beim
Ablegen nicht an die Nachbarsteine derselben Lage.

Simulation: Platte und Würfel werden hingelegt. Ist die Area leer, legt das Programm als „Mensch“ vier Steine
hin, mit --sortiert schon in der Richtung der kommenden Lage, sonst zufällig längs oder quer.

Aufruf (im Projektordner):
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --lagen 5
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --lagen 5 --sortiert
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --lagen 8 --start 9   # ab Stein 10 weiterbauen
"""

import argparse
import math
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from kinova_team import Abgelehnt, KinovaFehler, Roboter

# Jengastein (Standardmaße, ggf. nachmessen), mm
STEIN_L, STEIN_B, STEIN_H = 75.0, 25.0, 15.0
STEIN_ABSTAND = 2.0  # Spalt zwischen den Steinen einer Lage

# Area: Mitte und Größe der Ablagefläche, Achsen entlang x und y (mm). Höhe misst das Programm selbst.
AREA_MM = (450.0, 150.0)
AREA_GROESSE_MM = (200.0, 200.0)
AREA_HOEHE_SIM = 40.0  # nur Simulation: Höhe der Platte

# Turm: zwei gleiche Würfel nebeneinander (Lage auf etwa 5 cm genau), Würfel 60 mm + 2 mm Spalt
TURM = ((201, (419.0, -40.0)), (202, (481.0, -40.0)))
TAG_BLICK_H = 200.0  # aus dieser Höhe über den Würfeln die Tags der Turmwürfel lesen

# Tiefenkamera: sitzt 123 mm über dem Werkzeugpunkt, bei Gier 0 um 27 mm in x und −67 mm in y versetzt.
KAMERA_VERSATZ_MM = (27.0, -67.0)
BLICK_ABSTAND = 280.0  # Kamera so weit über der Area: dann ist die ganze Fläche im Bild (±21° hochkant)
KAMERA_UEBER_TCP = 123.0

# Greifer (Robotiq 2F-85): Die Fingerspitzen liegen beim Greifen von 75 mm etwa 32,5 mm unter dem Werkzeugpunkt
# (Werkzeugpunkt 120 mm unter dem Flansch, Spitzen 152,5 mm). Offen liegen sie gut 3 mm höher, beim Schließen
# wandern sie nach unten. Geschlossen sollen sie knapp über der Steinunterseite bleiben (sonst stoßen sie beim
# Ablegen an die Lage darunter), offen müssen sie den Stein noch mindestens 8 mm überdecken (sonst greifen sie
# ins Leere). Bei 15 mm Steinhöhe bleibt dafür nur ein schmales Fenster.
SPITZE_UNTER_TCP = 32.5
SPITZE_UEBER_UNTERSEITE = 2.0
FINGER_FREI = (4.0, 15.0, 16.0)  # vor jeder Stirnseite frei: von 4 bis 15 mm, ±16 mm quer (offene Finger: 5–13 mm)
ANFAHRT_H = 30.0  # Sicherheitsabstand über Area bzw. Turmspitze
LOSLASSEN_H = 2.0  # Stein so hoch über der Ablage loslassen
GLEICHE_RICHTUNG = 15.0  # so nah an der Lagenrichtung gilt ein Stein als vor-orientiert (°)
TEMPO = 50.0  # mm/s (Höchstwert des Servers)


def tcp_z(unterseite_z: float) -> float:
    """Werkzeugpunkt-Höhe, mit der ein Stein mit dieser Unterseite gegriffen wird."""
    return unterseite_z + SPITZE_UEBER_UNTERSEITE + SPITZE_UNTER_TCP


def gier_normiert(gier: float) -> float:
    """Stein und Lage sind symmetrisch: auf (-90°, 90°] bringen."""
    g = (gier + 90.0) % 180.0 - 90.0
    return 90.0 if g == -90.0 else g


def gier_differenz(a: float, b: float) -> float:
    """Kleinster Winkel zwischen zwei Steinrichtungen (0…90°)."""
    return abs(gier_normiert(a - b))


def greifer_gier(ziel: float, jetzt: float) -> float:
    """Der Greifer ist symmetrisch: von ziel und ziel ± 180° die Gier nehmen, die am nächsten an der jetzigen liegt.
    Sonst dreht der Arm zum Beispiel von 89° nach −89° fast eine halbe Umdrehung statt 2°."""
    kandidaten = [ziel + k * 180.0 for k in (-2, -1, 0, 1, 2) if -180.0 <= ziel + k * 180.0 <= 180.0]
    return min(kandidaten, key=lambda g: abs(g - jetzt))


# --- Turm --------------------------------------------------------------------------------------------------------


def turm_aus_sockeln(a: dict, b: dict) -> dict:
    """Turmmitte zwischen den beiden Würfeln; Lage 0 quer zur Verbindungslinie."""
    richtung = math.degrees(math.atan2(b["y"] - a["y"], b["x"] - a["x"]))
    return {"x": (a["x"] + b["x"]) / 2, "y": (a["y"] + b["y"]) / 2, "oben": max(a["oben"], b["oben"]),
            "gier": gier_normiert(richtung + 90.0)}


def turm_plaetze(lagen: int, turm: dict) -> list[tuple[float, float, float, float]]:
    """(x, y, Unterseite z, Gier) aller Turmsteine, von unten nach oben."""
    teilung = STEIN_B + STEIN_ABSTAND
    plaetze = []
    for lage in range(lagen):
        gier = gier_normiert(turm["gier"] + (90.0 if lage % 2 else 0.0))
        nx, ny = -math.sin(math.radians(gier)), math.cos(math.radians(gier))  # quer zur Längsachse
        for i in (-1, 0, 1):
            plaetze.append((turm["x"] + i * teilung * nx, turm["y"] + i * teilung * ny,
                            turm["oben"] + lage * STEIN_H, gier))
    return plaetze


def turmwuerfel_ueber_tags(r) -> list[dict]:
    """Beide Turmwürfel einmessen: Mitte aus dem Tag, Oberseite aus dem Tiefenbild rund um die Tag-Mitte (die
    Tag-Höhe allein ist auf einige Millimeter ungenau, zu viel fürs Ablegen)."""
    mx = sum(xy[0] for _, xy in TURM) / 2
    my = sum(xy[1] for _, xy in TURM) / 2
    r.fahre_zu(mx, my, TAG_BLICK_H + 30, gier_deg=0, tempo_mm_s=TEMPO)
    tags = {t["id"]: t for t in r.tags()}
    p = punkte_aus_tiefe(tiefenbild(r))
    sockel = []
    for nummer, _ in TURM:
        if nummer not in tags:
            sys.exit(f"Tag {nummer} ist nicht im Bild. Turmwürfel prüfen.")
        t = tags[nummer]
        nah = p[np.hypot(p[:, 0] - t["x_mm"], p[:, 1] - t["y_mm"]) < 15]
        if len(nah) < 20:
            sys.exit(f"Würfel {nummer}: Oberseite nicht im Tiefenbild.")
        oben = float(np.median(nah[:, 2]))
        print(f"Würfel {nummer}: x {t['x_mm']:.1f} y {t['y_mm']:.1f}, Oberseite {oben:.1f} mm")
        sockel.append({"x": t["x_mm"], "y": t["y_mm"], "oben": oben})
    if abs(sockel[0]["oben"] - sockel[1]["oben"]) > 5:
        sys.exit("Die beiden Turmwürfel sind unterschiedlich hoch. Gleiche Würfel verwenden.")
    return sockel


# --- Area: Steine im Tiefenbild finden ---------------------------------------------------------------------------


def area_blick(r, flaeche_z: float | None, min_z: float) -> None:
    """Kamera senkrecht über die Mitte der Area fahren. Die Gier bleibt, wie sie ist (Drehen kostet Zeit); der
    Kameraversatz wird dafür mitgedreht. min_z: nie tiefer als die sichere Fahrhöhe über dem Turm, sonst streifen
    die Finger auf dem schrägen Weg vom Turm hierher die Turmspitze."""
    g = r.pose()["theta_z_deg"]  # bei senkrechtem Werkzeug ist das die Gier
    c, s = math.cos(math.radians(g)), math.sin(math.radians(g))
    vx, vy = KAMERA_VERSATZ_MM
    dx, dy = vx * c - vy * s, vx * s + vy * c  # Versatz bei Gier 0 ist (vx, vy), mit der Gier gedreht
    z = max(min_z, (flaeche_z if flaeche_z is not None else 30.0) + BLICK_ABSTAND - KAMERA_UEBER_TCP)
    r.fahre_zu(AREA_MM[0] - dx, AREA_MM[1] - dy, z, gier_deg=g, tempo_mm_s=TEMPO)


def tiefenbild(r):
    """Tiefenbild holen. Direkt nach einer (auch leeren) Fahrt meldet der Server manchmal noch „Arm bewegt sich“
    und trennt die Verbindung; dann kurz warten und noch einmal fragen."""
    for versuch in range(4):
        try:
            return r.bild("tiefe")
        except (Abgelehnt, KinovaFehler, ConnectionError) as fehler:
            if versuch == 3:
                raise
            print(f"  Tiefenbild noch nicht bereit ({type(fehler).__name__}), neuer Versuch")
            time.sleep(0.5)


def punkte_aus_tiefe(bild) -> np.ndarray:
    """Alle gemessenen Bildpunkte als Punkte in Basiskoordinaten (N × 3, mm)."""
    t = bild.bild.astype(float) / 1000.0
    v, u = np.nonzero(t > 0)
    z = t[v, u]
    i = bild.intrinsik
    p = np.stack([(u - i["cx"]) * z / i["fx"], (v - i["cy"]) * z / i["fy"], z, np.ones_like(z)])
    return (bild.t_basis_kamera @ p)[:3].T * 1000.0


def steine_finden(r) -> tuple[float, list[dict]]:
    """Tiefenbild der Area auswerten: Höhe der Fläche und alle Steine (Mitte, Oberseite, Richtung, Finger frei?)."""
    p = punkte_aus_tiefe(tiefenbild(r))
    hx, hy = AREA_GROESSE_MM[0] / 2 - 5, AREA_GROESSE_MM[1] / 2 - 5
    p = p[(np.abs(p[:, 0] - AREA_MM[0]) < hx) & (np.abs(p[:, 1] - AREA_MM[1]) < hy)]
    if len(p) < 500:
        sys.exit("Area kaum im Tiefenbild. AREA_MM und Blickpose prüfen.")
    flaeche = float(np.percentile(p[:, 2], 20))  # die Fläche ist das Häufigste und das Tiefste
    hoch = p[p[:, 2] > flaeche + STEIN_H / 2]
    steine = []
    if len(hoch) < 30:
        return flaeche, steine
    zelle = 2.0
    ix = ((hoch[:, 0] - AREA_MM[0] + hx) / zelle).astype(int)
    iy = ((hoch[:, 1] - AREA_MM[1] + hy) / zelle).astype(int)
    raster = np.zeros((iy.max() + 1, ix.max() + 1), np.uint8)
    raster[iy, ix] = 255
    raster = cv2.morphologyEx(raster, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    anzahl, etiketten = cv2.connectedComponents(raster)
    for k in range(1, anzahl):
        obj = hoch[etiketten[iy, ix] == k]
        if len(obj) < 50:
            continue
        oben_z = float(np.percentile(obj[:, 2], 90))
        oben = obj[obj[:, 2] > oben_z - 5]
        rechteck = cv2.minAreaRect(oben[:, :2].astype(np.float32))
        ecken = cv2.boxPoints(rechteck)
        kanten = [ecken[(j + 1) % 4] - ecken[j] for j in range(2)]
        lang = max(kanten, key=lambda e: float(np.hypot(*e)))
        l_mm, b_mm = sorted((float(np.hypot(*e)) for e in kanten), reverse=True)
        hoehe = oben_z - flaeche
        stein = {"x": float(rechteck[0][0]), "y": float(rechteck[0][1]), "oben": float(np.median(oben[:, 2])),
                 "gier": gier_normiert(math.degrees(math.atan2(lang[1], lang[0]))), "masse": (l_mm, b_mm, hoehe)}
        if not (STEIN_L - 10 <= l_mm <= STEIN_L + 10 and STEIN_B - 8 <= b_mm <= STEIN_B + 8
                and STEIN_H - 5 <= hoehe <= STEIN_H + 5):
            stein["grund"] = f"kein einzelner Stein ({l_mm:.0f} × {b_mm:.0f} × {hoehe:.0f} mm)"
        else:
            stein["grund"] = fingerplatz(stein, p, flaeche)
        steine.append(stein)
    return flaeche, steine


def fingerplatz(stein: dict, p: np.ndarray, flaeche: float) -> str | None:
    """Ist vor beiden Stirnseiten Platz für die Finger? None = ja, sonst der Grund."""
    g = math.radians(stein["gier"])
    e, n = np.array([math.cos(g), math.sin(g)]), np.array([-math.sin(g), math.cos(g)])
    d = p[:, :2] - (stein["x"], stein["y"])
    s, q = d @ e, d @ n
    von, bis, quer = FINGER_FREI
    im_weg = (np.abs(s) > STEIN_L / 2 + von) & (np.abs(s) < STEIN_L / 2 + bis) & (np.abs(q) < quer) \
        & (p[:, 2] > flaeche + 6) & (p[:, 2] < flaeche + 80)  # darunter Rauschen, darüber der eigene Greifer
    return f"kein Platz für die Finger ({int(im_weg.sum())} Punkte im Weg)" if im_weg.sum() > 5 else None


def stein_waehlen(steine: list[dict], lagen_gier: float) -> dict | None:
    """Greifbaren Stein wählen: zuerst einen, der schon in der Lagenrichtung liegt, sonst den mit der kleinsten
    Drehung."""
    frei = [s for s in steine if s["grund"] is None]
    if not frei:
        return None
    return min(frei, key=lambda s: gier_differenz(s["gier"], lagen_gier))


def sim_mensch_legt_nach(r, steine: list[dict], richtungen: list[float] | None) -> None:
    """Simulation: wie ein Mensch Steine auf die freien der vier Plätze der Area legen, je etwas versetzt.
    richtungen: vorgegebene Richtungen (vor-orientiert), sonst zufällig längs oder quer."""
    for k, (dx, dy) in enumerate(((-50, -50), (50, -50), (-50, 50), (50, 50))):
        if any(math.hypot(s["x"] - AREA_MM[0] - dx, s["y"] - AREA_MM[1] - dy) < 45 for s in steine):
            continue  # Platz belegt
        gier = richtungen[k] if richtungen else random.choice((0.0, 90.0))
        r.sim_stein(AREA_MM[0] + dx + random.uniform(-4, 4), AREA_MM[1] + dy + random.uniform(-4, 4),
                    gier + random.uniform(-8, 8), (STEIN_L, STEIN_B, STEIN_H))


# --- Ablauf ------------------------------------------------------------------------------------------------------


def main() -> None:
    p = argparse.ArgumentParser(description="Kinova: Jenga-Turm aus Steinen in einer Area stapeln")
    p.add_argument("--lagen", type=int, default=3, help="Anzahl Lagen (je 3 Steine)")
    p.add_argument("--start", type=int, default=0, help="Index des ersten zu setzenden Steins")
    p.add_argument("--sortiert", action="store_true",
                   help="Simulation: der „Mensch“ legt die Steine schon in der Richtung der kommenden Lage hin")
    a = p.parse_args()

    with Roboter() as r:
        sim = bool(r.zustand().get("simulation"))
        try:
            if sim and a.start == 0:
                r.sim_szene(wuerfel=[{"id": n, "x_mm": xy[0], "y_mm": xy[1], "gier_deg": 0} for n, xy in TURM])
                r.sim_stein(*AREA_MM, 0.0, (*AREA_GROESSE_MM, AREA_HOEHE_SIM))  # Platte als Area
            elif not sim:
                input("Arm bewegt sich gleich. Arbeitsraum frei, Person am Not-Halt? [Enter] ")
            r.home()
            r.oeffnen()
            turm = turm_aus_sockeln(*turmwuerfel_ueber_tags(r))
            if a.start > 0:
                turm["oben"] -= (a.start // 3) * STEIN_H  # gemessen wurde die Turmspitze; nur ganze Lagen
                print("Hinweis: --start setzt einen Turm aus ganzen Lagen voraus.")
            plaetze = turm_plaetze(a.lagen, turm)

            flaeche_z = None
            gedreht = 0
            beginn = time.time()
            for i in range(a.start, len(plaetze)):
                x, y, unterseite, lagen_gier = plaetze[i]
                ablage_z = tcp_z(unterseite) + LOSLASSEN_H
                fahr_z = ablage_z + ANFAHRT_H  # sichere Fahrhöhe über der jetzigen Turmspitze

                # Stein in der Area suchen; ist keiner greifbar, legt der Mensch nach
                for versuch in range(3):
                    area_blick(r, flaeche_z, fahr_z)
                    flaeche_z, steine = steine_finden(r)
                    stein = stein_waehlen(steine, lagen_gier)
                    if stein is not None:
                        break
                    for s in steine:
                        print(f"  Objekt bei x {s['x']:.0f} y {s['y']:.0f}: {s['grund']}")
                    if sim:
                        kommende = [plaetze[min(j, len(plaetze) - 1)][3] for j in range(i, i + 4)]
                        sim_mensch_legt_nach(r, steine, kommende if a.sortiert else None)
                    else:
                        input(f"Kein greifbarer Stein in der Area. Steine nachlegen (am schnellsten mit der "
                              f"Längsachse bei {lagen_gier:.0f}°), dann [Enter] ")
                else:
                    sys.exit("Auch nach dem Nachlegen kein greifbarer Stein gefunden.")

                drehung = gier_differenz(stein["gier"], lagen_gier)
                gedreht += drehung > GLEICHE_RICHTUNG
                greif_z = tcp_z(stein["oben"] - STEIN_H)
                hoch = max(greif_z + ANFAHRT_H, fahr_z)
                print(f"Stein {i + 1}/{len(plaetze)}: greifen bei x {stein['x']:.0f} y {stein['y']:.0f}, "
                      f"Richtung {stein['gier']:.0f}° ({'passt' if drehung <= GLEICHE_RICHTUNG else 'drehen'}) ...")
                g_greif = greifer_gier(stein["gier"], r.pose()["theta_z_deg"])
                r.fahre_zu(stein["x"], stein["y"], hoch, gier_deg=g_greif, tempo_mm_s=TEMPO)
                r.fahre_zu(z_mm=greif_z, tempo_mm_s=TEMPO)
                r.schliessen()
                weite = r.greifer_weite_mm()
                if abs(weite - STEIN_L) > 5:
                    r.oeffnen()
                    r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)
                    sys.exit(f"Greifen fehlgeschlagen (Weite {weite:.1f} mm statt {STEIN_L:.0f}). "
                             f"Weiter mit --start {i}")
                r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)

                print(f"Stein {i + 1}/{len(plaetze)}: ablegen (Lage {i // 3}) ...")
                r.fahre_zu(x, y, hoch, gier_deg=greifer_gier(lagen_gier, g_greif), tempo_mm_s=TEMPO)
                r.fahre_zu(z_mm=ablage_z, tempo_mm_s=TEMPO)
                r.oeffnen()
                r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)

            r.home()
            gesetzt = len(plaetze) - a.start
            dauer = time.time() - beginn
            print(f"Turm fertig: {a.lagen} Lagen, {gesetzt} Steine in {dauer:.0f} s "
                  f"({dauer / max(1, gesetzt):.1f} s je Stein, {gedreht} davon gedreht).")
            meldung = (r.zustand().get("simulation") or {}).get("meldung")
            if meldung:
                print("Simulation meldet:", meldung)
        except Abgelehnt as fehler:
            print("abgebrochen:", fehler)
            print(f"Pose jetzt: {r.pose()}. Greifer öffnen und wegfahren, dann mit --start weiterbauen.")


if __name__ == "__main__":
    main()
