"""Jenga-Turm mit beliebig vielen Lagen: Steine an einer festen Greifposition (Magazin) holen und stapeln,
3 Steine pro Lage, jede Lage um 90° gedreht. Vorlage: jenga_stack.py für den Franka FR3.

Aufbau: Magazin und Turm stehen je auf einem Würfel als Sockel (Würfel 200 und 201). Direkt auf dem Tisch geht
es nicht: Der Server verlangt, dass die Fingerspitzen bei geschlossenem Greifer mindestens 10 mm über der
Tischgrenze bleiben, ein 15 mm hoher Stein wäre dann nicht mehr zu fassen. Die Sockel misst das Programm am Anfang
über ihre Tags genau ein (Mitte, Oberseite, Drehung).

Die Steine werden an den Stirnseiten gegriffen (Finger schließen entlang der Länge). So stoßen die Finger beim
Ablegen nicht an die Nachbarsteine derselben Lage.

Simulation: Würfel 200 und 201 werden als Sockel hingelegt, vor jedem Griff legt sim_stein() einen neuen Stein
ins Magazin. Am echten Arm: Sockel hinstellen, MAGAZIN_MM und TURM_MM auf etwa 5 cm genau eintragen, vor jedem
Stein fragt das Programm, ob er im Magazin liegt.

Aufruf (im Projektordner):
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --lagen 5
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --lagen 8 --start 9   # ab Stein 10 weiterbauen
  .venvKinova/Scripts/python kinova/beispiele/10_jenga_turm.py --plan                # nur Zielposen ausgeben
"""

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from kinova_team import Abgelehnt, Roboter

# Jengastein (Standardmaße, ggf. nachmessen), mm
STEIN_L, STEIN_B, STEIN_H = 75.0, 25.0, 15.0
STEIN_ABSTAND = 2.0  # Spalt zwischen den Steinen einer Lage

# Sockel: Würfel mit Tag, darauf liegt das Magazin bzw. steht der Turm (auf etwa 5 cm genau)
MAGAZIN_ID, MAGAZIN_MM = 200, (330.0, 160.0)
TURM_ID, TURM_MM = 201, (450.0, -60.0)
MAGAZIN_GIER = 0.0  # Längsachse des Steins im Magazin
TURM_GIER = 0.0  # Längsachse der Steine in Lage 0

# Greifer (Robotiq 2F-85): Die Fingerspitzen liegen beim Greifen von 75 mm etwa 32,5 mm unter dem Werkzeugpunkt
# (Werkzeugpunkt 120 mm unter dem Flansch, Spitzen 152,5 mm). Offen liegen sie gut 3 mm höher, beim Schließen
# wandern sie nach unten. Geschlossen sollen sie knapp über der Steinunterseite bleiben (sonst stoßen sie beim
# Ablegen an die Lage darunter), offen müssen sie den Stein noch mindestens 8 mm überdecken (sonst greifen sie
# ins Leere). Bei 15 mm Steinhöhe bleibt dafür nur ein schmales Fenster.
SPITZE_UNTER_TCP = 32.5
SPITZE_UEBER_UNTERSEITE = 2.0
ANFAHRT_H = 60.0  # Sicherheitsabstand über Magazin bzw. Turmspitze
LOSLASSEN_H = 2.0  # Stein so hoch über der Ablage loslassen
TEMPO = 50.0  # mm/s (Höchstwert des Servers)


def tcp_z(unterseite_z: float) -> float:
    """Werkzeugpunkt-Höhe, mit der ein Stein mit dieser Unterseite gegriffen wird."""
    return unterseite_z + SPITZE_UEBER_UNTERSEITE + SPITZE_UNTER_TCP


def gier_normiert(gier: float) -> float:
    """Greifer ist symmetrisch: auf (-90°, 90°] bringen, schont das Handgelenk."""
    g = (gier + 90.0) % 180.0 - 90.0
    return 90.0 if g == -90.0 else g


def turm_plaetze(lagen: int, turm: dict) -> list[tuple[float, float, float, float]]:
    """(x, y, Unterseite z, Gier) aller Turmsteine, von unten nach oben."""
    teilung = STEIN_B + STEIN_ABSTAND
    plaetze = []
    for lage in range(lagen):
        gier = turm["gier"] + (90.0 if lage % 2 else 0.0)
        nx, ny = -math.sin(math.radians(gier)), math.cos(math.radians(gier))  # quer zur Längsachse
        for i in (-1, 0, 1):
            plaetze.append((turm["x"] + i * teilung * nx, turm["y"] + i * teilung * ny,
                            turm["oben"] + lage * STEIN_H, gier))
    return plaetze


def plan_ausgeben(plaetze, magazin) -> None:
    print(f"Magazin: x {magazin['x']:.0f} y {magazin['y']:.0f}, Unterseite {magazin['oben']:.0f} mm, "
          f"Gier {magazin['gier']:.0f}°")
    for i, (x, y, z, g) in enumerate(plaetze):
        print(f"Stein {i + 1:2d} (Lage {i // 3}): x {x:6.1f} y {y:6.1f} Unterseite {z:5.1f} mm "
              f"Gier {gier_normiert(g):4.0f}°  Werkzeugpunkt z {tcp_z(z) + LOSLASSEN_H:5.1f} mm")


def sockel_vermessen(r, nummer: int, ungefaehr) -> dict:
    """Sockelwürfel anfahren und vermessen: genaue Mitte, Oberseite, Drehung."""
    w = r.wuerfel_vermessen(*ungefaehr, hinfahren=True)
    if w["stapel"] != 1:
        sys.exit(f"Am Sockel {nummer} bei {ungefaehr} liegt schon etwas ({w['stapel']} Teile). Erst freiräumen.")
    print(f"Sockel {nummer}: x {w['x_mm']:.1f} y {w['y_mm']:.1f}, Oberseite {w['oben_z_mm']:.1f} mm")
    return {"x": w["x_mm"], "y": w["y_mm"], "oben": w["oben_z_mm"]}


def main() -> None:
    p = argparse.ArgumentParser(description="Kinova: Jenga-Turm aus einem Magazin stapeln")
    p.add_argument("--lagen", type=int, default=3, help="Anzahl Lagen (je 3 Steine)")
    p.add_argument("--start", type=int, default=0, help="Index des ersten zu setzenden Steins")
    p.add_argument("--plan", action="store_true", help="nur Zielposen ausgeben (Sockel als ungefähre Lage)")
    p.add_argument("--ohne-nachfrage", action="store_true", help="echter Arm: nicht vor jedem Stein fragen")
    a = p.parse_args()

    if a.plan:
        sockel_oben = 43.0  # Simulation: 70-mm-Würfel auf dem Tisch bei z = −27 mm
        plan_ausgeben(turm_plaetze(a.lagen, {"x": TURM_MM[0], "y": TURM_MM[1], "oben": sockel_oben, "gier": TURM_GIER}),
                      {"x": MAGAZIN_MM[0], "y": MAGAZIN_MM[1], "oben": sockel_oben, "gier": MAGAZIN_GIER})
        return

    with Roboter() as r:
        sim = bool(r.zustand().get("simulation"))
        try:
            if sim and a.start == 0:
                r.sim_szene(wuerfel=[{"id": MAGAZIN_ID, "x_mm": MAGAZIN_MM[0], "y_mm": MAGAZIN_MM[1], "gier_deg": 0},
                                     {"id": TURM_ID, "x_mm": TURM_MM[0], "y_mm": TURM_MM[1], "gier_deg": 0}])
            elif not sim:
                input("Arm bewegt sich gleich. Arbeitsraum frei, Person am Not-Halt? [Enter] ")
            r.home()
            r.oeffnen()
            magazin = {**sockel_vermessen(r, MAGAZIN_ID, MAGAZIN_MM), "gier": MAGAZIN_GIER}
            turm = {**sockel_vermessen(r, TURM_ID, TURM_MM), "gier": TURM_GIER}
            if a.start > 0:
                turm["oben"] -= (a.start // 3) * STEIN_H  # vermessen wurde die Turmspitze; nur ganze Lagen
                print("Hinweis: --start setzt einen Turm aus ganzen Lagen voraus.")
            plaetze = turm_plaetze(a.lagen, turm)

            greif_z = tcp_z(magazin["oben"])
            for i in range(a.start, len(plaetze)):
                x, y, unterseite, gier = plaetze[i]
                ablage_z = tcp_z(unterseite) + LOSLASSEN_H
                hoch = max(greif_z, ablage_z) + ANFAHRT_H

                if sim:
                    r.sim_stein(magazin["x"], magazin["y"], magazin["gier"], (STEIN_L, STEIN_B, STEIN_H))
                elif not a.ohne_nachfrage:
                    input(f"Stein {i + 1}/{len(plaetze)} ins Magazin legen, dann [Enter] ")

                print(f"Stein {i + 1}/{len(plaetze)}: greifen ...")
                g_mag = gier_normiert(magazin["gier"])
                r.fahre_zu(magazin["x"], magazin["y"], hoch, gier_deg=g_mag, tempo_mm_s=TEMPO)
                r.oeffnen()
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
                r.fahre_zu(x, y, hoch, gier_deg=gier_normiert(gier), tempo_mm_s=TEMPO)
                r.fahre_zu(z_mm=ablage_z, tempo_mm_s=TEMPO)
                r.oeffnen()
                r.fahre_zu(z_mm=hoch, tempo_mm_s=TEMPO)

            r.home()
            print(f"Turm fertig: {a.lagen} Lagen, {len(plaetze) - a.start} Steine gesetzt.")
            meldung = (r.zustand().get("simulation") or {}).get("meldung")
            if meldung:
                print("Simulation meldet:", meldung)
        except Abgelehnt as fehler:
            print("abgebrochen:", fehler)
            print(f"Pose jetzt: {r.pose()}. Greifer öffnen und wegfahren, dann mit --start weiterbauen.")


if __name__ == "__main__":
    main()
