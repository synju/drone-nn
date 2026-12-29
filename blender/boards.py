"""Draws the circuit board textures: colour, metal/roughness and height for each board.

A board is described in millimetres. The same description places the parts in
build_drone.py, so every pad on a texture sits under the part soldered to it.
"""

import math
import random
import subprocess
from pathlib import Path

OUT = Path(__file__).parent / "textures"
PX = 44                                     # pixels per millimetre, unless a board says otherwise
FONT = "DejaVu Sans"


class Board:
    """``size`` is the area the texture covers, centred on ``centre``; both in mm."""

    def __init__(self, name, size, centre=(0, 0), seed=1, inside=None, fine=PX, back="#07090b", trace="#0e1317"):
        self.fine, self.back, self.trace = fine, back, trace
        self.name, self.size, self.centre = name, size, centre
        self.rng = random.Random(seed)
        self.inside = inside or (lambda x, y: True)
        self.shapes = []                    # (kind, svg text)
        self.taken = []                     # (x, y, half width, half height)
        self.passives = []                  # (x, y, turn, length, width, height, kind)

    def add(self, kind, svg):
        self.shapes.append((kind, svg))

    def rect(self, kind, x, y, w, h, turn=0, r=0.05):
        self.add(kind, f'<rect x="{-w/2:.3f}" y="{-h/2:.3f}" width="{w:.3f}" height="{h:.3f}" '
                       f'rx="{r}" transform="translate({x:.3f} {-y:.3f}) rotate({-turn})" '
                       'fill="{c}"/>')

    def frame(self, x, y, w, h, turn=0, line=0.12):
        self.add("silk", f'<rect x="{-w/2:.3f}" y="{-h/2:.3f}" width="{w:.3f}" height="{h:.3f}" '
                         f'transform="translate({x:.3f} {-y:.3f}) rotate({-turn})" fill="none" '
                         f'stroke="{{c}}" stroke-width="{line}"/>')

    def ring(self, x, y, outer, inner):
        self.add("pad", f'<circle cx="{x:.3f}" cy="{-y:.3f}" r="{outer}" fill="{{c}}"/>')
        self.add("hole", f'<circle cx="{x:.3f}" cy="{-y:.3f}" r="{inner}" fill="{{c}}"/>')

    def text(self, x, y, words, size, turn=0, weight="bold", anchor="middle"):
        self.add("silk", f'<text transform="translate({x:.3f} {-y:.3f}) rotate({-turn})" '
                         f'font-family="{FONT}" font-weight="{weight}" font-size="{size}" '
                         f'text-anchor="{anchor}" dominant-baseline="central" '
                         f'fill="{{c}}">{words}</text>')

    def line(self, kind, points, width):
        path = " ".join(f"{x:.3f},{-y:.3f}" for x, y in points)
        self.add(kind, f'<polyline points="{path}" fill="none" stroke="{{c}}" '
                       f'stroke-width="{width}" stroke-linejoin="round" '
                       'stroke-linecap="round"/>')

    def keep(self, x, y, w, h):
        self.taken.append((x, y, w / 2, h / 2))

    def free(self, x, y, w, h):
        if any(abs(x - a) < w / 2 + c and abs(y - b) < h / 2 + d for a, b, c, d in self.taken):
            return False
        return all(self.inside(x + i * (w / 2 + 0.4), y + j * (h / 2 + 0.4))
                   for i in (-1, 0, 1) for j in (-1, 0, 1))

    def traces(self, count):
        """Bundles of copper tracks that run straight and turn by 45 degrees."""
        rng, (w, h), (cx, cy) = self.rng, self.size, self.centre
        for _ in range(count):
            x, y = cx + rng.uniform(-w, w) / 2, cy + rng.uniform(-h, h) / 2
            way, lanes = rng.randrange(8), rng.choice((1, 1, 2, 3, 4, 6))
            wide, points = rng.choice((0.13, 0.15, 0.2, 0.3)), [(x, y)]
            for _ in range(rng.randint(2, 5)):
                step = rng.uniform(1.0, 7.0)
                x += step * math.cos(way * math.pi / 4)
                y += step * math.sin(way * math.pi / 4)
                points.append((x, y))
                way += rng.choice((-1, 1))
            for lane in range(lanes):
                shift = lane * wide * 2.1
                moved = [(px + shift, py + shift * 0.4) for px, py in points]
                self.line("trace", moved, wide)
                for px, py in (moved[0], moved[-1]):
                    self.ring(px, py, 0.24, 0.12)

    def chip(self, x, y, w, h, pins=0, turn=0, pad=0.3):
        """Pads around a chip, its outline and the first-pin dot."""
        self.keep(x, y, w + 1.4, h + 1.4)
        for k in range(pins):
            t = (k + 0.5) / pins - 0.5
            for s in (-1, 1):
                self.rect("pad", x + t * w * 0.88, y + s * (h / 2 + 0.12), 0.24, pad * 2)
                self.rect("pad", x + s * (w / 2 + 0.12), y + t * h * 0.88, pad * 2, 0.24)
        self.frame(x, y, w + 1.1, h + 1.1)
        self.add("silk", f'<circle cx="{x - w/2 - 0.9:.3f}" cy="{-(y + h/2 + 0.9):.3f}" r="0.2" '
                         'fill="{c}"/>')

    def passive(self, x, y, turn, long, wide, high, kind):
        self.keep(x, y, *((long + 0.9, wide + 0.7) if turn % 180 == 0
                          else (wide + 0.7, long + 0.9)))
        a = math.radians(turn)
        for s in (-1, 1):
            off = s * long * 0.46
            self.rect("pad", x + off * math.cos(a), y + off * math.sin(a),
                      long * 0.42, wide * 1.25, turn)
        self.frame(x, y, long + 0.75, wide + 0.55, turn, 0.09)
        self.passives.append((x, y, turn, long, wide, high, kind))

    def scatter(self, count):
        """Small resistors and capacitors wherever there is room, with their labels."""
        rng, (w, h), (cx, cy) = self.rng, self.size, self.centre
        sizes = ((1.0, 0.5, 0.45), (1.0, 0.5, 0.45), (1.6, 0.8, 0.7), (2.0, 1.25, 0.95))
        placed = 0
        for _ in range(count * 60):
            if placed == count:
                break
            x, y = cx + rng.uniform(-w, w) / 2, cy + rng.uniform(-h, h) / 2
            long, wide, high = rng.choice(sizes)
            turn, kind = rng.choice((0, 90)), rng.choice("CCCRRL" if long > 1.5 else "CCRR")
            span = (long + 0.9, wide + 0.7) if turn == 0 else (wide + 0.7, long + 0.9)
            if not self.free(x, y, *span):
                continue
            self.passive(x, y, turn, long, wide, high, kind)
            placed += 1
            tx, ty = x, y + span[1] / 2 + 0.45
            if self.free(tx, ty, 1.4, 0.5):
                self.text(tx, ty, f"{kind}{rng.randint(1, 48)}", 0.75)
                self.keep(tx, ty, 1.6, 0.7)

    def pin_row(self, y, x0=-9.0, count=10, pitch=2.0, name="P1"):
        for k in range(count):
            self.ring(x0 + k * pitch, y, 0.72, 0.42)
        self.keep(0, y, count * pitch + 0.6, 2.4)

    def save(self):
        """Write name_color.png, name_metal.png (metal in blue, roughness in green) and
        name_height.png."""
        looks = {
            "color": dict(back=self.back, trace=self.trace, pour=self.back, pad="#d8b46c",
                          tin="#c9c8c2", silk="#dfe0dc", hole="#020202"),
            "metal": dict(back="#005200", trace="#004c00", pour="#005000", pad="#0040ff",
                          tin="#0050ff", silk="#00a800", hole="#00ff00"),
            "height": dict(back="#606060", trace="#8a8a8a", pour="#707070", pad="#787878",
                           tin="#a0a0a0", silk="#9a9a9a", hole="#000000"),
        }
        order = ("pour", "trace", "pad", "tin", "silk", "hole")
        (w, h), (cx, cy) = self.size, self.centre
        jobs = []
        for look, colours in looks.items():
            body = "".join(svg.replace("{c}", colours[kind]) for want in order
                           for kind, svg in self.shapes if kind == want)
            svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{int(w*self.fine)}" '
                   f'height="{int(h*self.fine)}" viewBox="{cx-w/2} {-cy-h/2} {w} {h}">'
                   f'<rect x="{cx-w/2}" y="{-cy-h/2}" width="{w}" height="{h}" '
                   f'fill="{colours["back"]}"/>{body}</svg>')
            jobs.append(render(svg, f"{self.name}_{look}"))
        for job in jobs:
            assert job.wait() == 0


def render(svg, name):
    OUT.mkdir(exist_ok=True)
    source = OUT / f"{name}.svg"
    source.write_text(svg)
    return subprocess.Popen(["rsvg-convert", "--unlimited", str(source), "-o",
                             str(OUT / f"{name}.png")])


def dot_code(rng, x, y, size, cells=16, colour="#111"):
    """A square code like the ones printed on chips and batteries (it says nothing)."""
    cell = size / cells
    out = []
    for i in range(cells):
        for j in range(cells):
            edge = i == 0 or j == cells - 1
            if edge or (rng.random() < 0.5 and i < cells - 1 and j > 0):
                out.append(f'<rect x="{x + i*cell:.3f}" y="{y + j*cell:.3f}" '
                           f'width="{cell*1.03:.3f}" height="{cell*1.03:.3f}" fill="{colour}"/>')
    return "".join(out)
