"""
Druckmodelle für Beispiel 11 (Jenga-Steine ziehen): Schiebestift und Stifthalter.
Erzeugt STEP (CAD) und STL (3D-Druck) in diesem Ordner, dazu eine Übersicht als PNG.

Ein gekauftes Vierkantholz 8 × 8 × 100 mm tut es genauso; der Halter passt für beide.

Maße wie in beispiele/11_jenga_ziehen.py:
  - Stift 8 × 8 mm (STIFT_QUER), 100 mm lang (--stift-mm)
  - Stift-Unterseite 50 mm über dem Tisch (HALTER_MASSE[2]), hinten 32 mm Überstand (STIFT_HINTEN)
Der gedruckte Halter ist länger als der Klotz in der Simulation: Er reicht vorn bis zur Stiftspitze, dort hält
eine Wand den Stift in Längsrichtung fest. Die Hinterkante liegt wie in der Simulation (x = HALTER_MM[0] + 20).
In der Nut liegt der Stift seitlich auf ±0,5 mm fest; Fasen oben führen ihn beim Ablegen hinein.

Druck: Stift flach liegend (100 mm entlang des Betts), Halter auf dem Fuß stehend, ohne Stützen.
PLA oder PETG, 4 Wände, 30 % Füllung. Den Halter mit zwei Schrauben M6 oder Zwingen auf dem Fuß befestigen.

Aufruf (im Ordner makeathon-kinova):
  .venvKinova/Scripts/python -m pip install cadquery matplotlib
  .venvKinova/Scripts/python kinova/cad/jenga_cad.py
"""

import os

import cadquery as cq

AUS = os.path.dirname(os.path.abspath(__file__))

# Stift
STIFT_QUER = 8.0
STIFT_LAENGE = 100.0
STIFT_FASE = 0.6  # alle Kanten

# Halter (alle Maße mm)
STIFT_UNTEN = 50.0  # Stift-Unterseite über dem Tisch (Oberseite des Klotzes in der Simulation)
STIFT_HINTEN = 32.0  # Überstand hinten (Platz für die Greiferfinger)
NUT_SPIEL = 0.5  # je Seite
NUT_TIEFE = 5.0
NUT_FASE = 1.5  # Einführfase oben an der Nut
WAND_VORN = 4.0  # Anschlag an der Stiftspitze
LAENGS_SPIEL = 1.0  # Spiel zwischen Stiftspitze und Anschlag
KLOTZ_BREITE = 40.0
FUSS = (80.0, 6.0, 6.5)  # Breite quer zum Stift, Dicke, Bohrung für M6


def stift() -> cq.Workplane:
    """Vierkantstift entlang x, Spitze bei x = 0."""
    s = cq.Workplane("XY").box(STIFT_LAENGE, STIFT_QUER, STIFT_QUER, centered=(False, True, False))
    return s.edges().chamfer(STIFT_FASE)


def halter() -> cq.Workplane:
    """Halter: x entlang des Stifts (Spitze bei kleinem x), z nach oben, Tisch bei z = 0, Hinterkante bei x = 0."""
    nut_laenge = STIFT_LAENGE - STIFT_HINTEN + LAENGS_SPIEL
    laenge = nut_laenge + WAND_VORN
    hoehe = STIFT_UNTEN + NUT_TIEFE
    klotz = cq.Workplane("XY").box(laenge, KLOTZ_BREITE, hoehe, centered=(False, True, False)).translate((-laenge, 0, 0))
    fb, fd, bohrung = FUSS
    fuss = cq.Workplane("XY").box(laenge, fb, fd, centered=(False, True, False)).translate((-laenge, 0, 0))
    koerper = klotz.union(fuss).edges("|Z").fillet(2.0)

    nut_b = STIFT_QUER + 2 * NUT_SPIEL
    nut = (cq.Workplane("XY").box(nut_laenge + 1, nut_b, NUT_TIEFE + 1, centered=(False, True, False))
           .translate((-nut_laenge, 0, STIFT_UNTEN)))
    # Einführfase: Keil über der Nut, oben NUT_FASE breiter je Seite
    keil = (cq.Workplane("YZ").workplane(offset=-nut_laenge)
            .polyline([(-nut_b / 2, hoehe - NUT_FASE), (nut_b / 2, hoehe - NUT_FASE),
                       (nut_b / 2 + NUT_FASE, hoehe + 0.01), (-nut_b / 2 - NUT_FASE, hoehe + 0.01)]).close()
            .extrude(nut_laenge + 1))
    koerper = koerper.cut(nut).cut(keil)

    # Bohrungen im Fuß, beidseits des Klotzes
    y = KLOTZ_BREITE / 2 + (fb - KLOTZ_BREITE) / 4
    for x in (-laenge * 0.2, -laenge * 0.8):
        for s in (-1, 1):
            koerper = koerper.cut(cq.Workplane("XY").circle(bohrung / 2).extrude(fd + 2).translate((x, s * y, -1)))
    return koerper


def uebersicht(teile: dict, datei: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(12, 4.5))
    for i, (titel, teil) in enumerate(teile.items()):
        ecken, dreiecke = teil.val().tessellate(0.1)
        p = [[(ecken[k].x, ecken[k].y, ecken[k].z) for k in d] for d in dreiecke]
        ax = fig.add_subplot(1, len(teile), i + 1, projection="3d")
        ax.add_collection3d(Poly3DCollection(p, facecolor=(0.35, 0.5, 0.62), edgecolor=(0.2, 0.3, 0.4, 0.3),
                                             linewidth=0.2))
        bb = teil.val().BoundingBox()
        m = max(bb.xlen, bb.ylen, bb.zlen) / 2
        c = bb.center
        ax.set_xlim(c.x - m, c.x + m); ax.set_ylim(c.y - m, c.y + m); ax.set_zlim(c.z - m, c.z + m)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=28, azim=-55)
        ax.set_axis_off()
        ax.set_title(f"{titel}\n{bb.xlen:.0f} × {bb.ylen:.0f} × {bb.zlen:.0f} mm", fontsize=10)
    fig.tight_layout()
    fig.savefig(datei, dpi=110)


def main() -> None:
    teile = {"stift": stift(), "stifthalter": halter()}
    for name, teil in teile.items():
        for ext in ("step", "stl"):
            cq.exporters.export(teil, os.path.join(AUS, f"{name}.{ext}"))
        bb = teil.val().BoundingBox()
        print(f"{name:12s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm  -> {name}.step/.stl")
    try:
        uebersicht({"Schiebestift": teile["stift"], "Stifthalter (Stift mit eingelegt)": halter().union(
            stift().translate((-(STIFT_LAENGE - STIFT_HINTEN), 0, STIFT_UNTEN)))},
                   os.path.join(AUS, "uebersicht.png"))
        print("uebersicht.png")
    except ImportError:
        print("matplotlib fehlt: keine Übersicht")


if __name__ == "__main__":
    main()
