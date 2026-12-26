from pathlib import Path
import numpy as np
from manim import (Scene, Text, Line, Dot, VGroup, ValueTracker,
                   linear, config, LEFT)

config.background_color = "#0B1729"
paper, muted, grid = "#F1F6FA", "#B5C9DD", "#33465D"
blue, amber, mint = "#5BC7FF", "#FFAD63", "#68E4B9"


def label(text, x, y, size=23, color=paper, weight="NORMAL"):
    return Text(text, font="DejaVu Sans", font_size=size, color=color,
                weight=weight).move_to([x, y, 0], aligned_edge=LEFT)


def load(name):
    return np.loadtxt(Path("build") / (name + ".csv"), delimiter=",", skiprows=1)


class Playback(Scene):
    def title(self, name, detail):
        self.add(label(name, -6.42, 3.36, 32, weight="BOLD"),
                 label(detail, -6.4, 2.84, 18, muted),
                 Line([-6.4, 2.47, 0], [6.4, 2.47, 0], color=grid, stroke_width=2))

    def play_samples(self, times, duration, draw, unit):
        glyphs = {ch: Text(ch, font="DejaVu Sans Mono", font_size=24,
                           color=mint) for ch in "0123456789."}
        self.add(label("t =", 4.12, 3.28, 22), label(unit, 5.94, 3.28, 21, muted))
        index = ValueTracker(0)
        group = VGroup()

        def update(mob):
            i = round(index.get_value())
            digits = [glyphs[ch].copy().move_to([4.91 + j * .19, 3.28 - .10 * (ch == "."), 0])
                      for j, ch in enumerate(f"{times[i]:05.2f}")]
            mob.submobjects = digits + draw(i)

        group.add_updater(update)
        self.add(index, group)
        self.play(index.animate.set_value(len(times) - 1), run_time=duration, rate_func=linear)
        self.wait(.5)


class Cradle(Playback):
    def construct(self):
        self.title("Con lắc Newton", "Năm viên bi cùng khối lượng    /    Phát chậm 2 lần")
        trials = [load(name)[::10] for name in ("one", "two")]
        pivots = []
        balls = []
        self.add(Line([0, 1.96, 0], [0, -3.46, 0], color=grid, stroke_width=2))
        for center, title in [(-3.42, "Thả một viên"), (3.42, "Thả hai viên")]:
            heading = label(title, 0, 0, 23, weight="BOLD")
            self.add(heading.move_to([center, 1.87, 0]))
            self.add(Line([center-1.25, 1.14, 0], [center+1.25, 1.14, 0],
                          stroke_width=8, color=muted))
            for j in range(5):
                pivot = np.array([center+(j-2)*.43, 1.14, 0])
                pivots.append(pivot)
                self.add(Dot(pivot, .057, color=paper))
                tone = [blue, blue, muted, amber, amber][j]
                ball = VGroup(Dot(radius=.215, color=tone),
                              Text(str(j+1), font="DejaVu Sans", font_size=17,
                                   weight="BOLD", color=config.background_color))
                balls.append(ball)

        def draw(i):
            objects = []
            for j, pivot in enumerate(pivots):
                angle = trials[j//5][i, 1+j%5]
                pos = pivot + 4.30*np.array([np.sin(angle), -np.cos(angle), 0])
                objects.extend([Line(pivot, pos, color=muted, stroke_width=2),
                                balls[j].move_to(pos)])
            return objects

        self.play_samples(trials[0][:, 0], 12, draw, "s")
