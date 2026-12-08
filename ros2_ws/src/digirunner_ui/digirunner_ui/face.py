"""Animated face for the robot's screen (ported from eyes.py): dot eyes and a line mouth."""

import math
import random
import time

TEAL = (0, 128, 128)          # face colour, matches the robot's legs
RED = (255, 70, 60)           # fallen / fault
FURIOUS_RED = (255, 25, 15)   # tapped too much
INK = (30, 30, 32)            # eyes and mouth

# How much each mood lowers (+) or raises (-) the gaze.
LOOK_Y = {'happy': -0.05, 'surprised': -0.05, 'worried': 0.05, 'sad': 0.15, 'sleepy': 0.10}


class Face:
    """The face's animation state (colour, gaze, blinking) and drawing."""

    def __init__(self, width, height):
        self.width, self.height = width, height
        self.mood = 'neutral'
        self.color = list(TEAL)
        self.target_color = TEAL
        self.look = [0.0, 0.0]
        self.look_target = [0.0, 0.0]
        self.blink = 0.0
        self.blink_start = None
        self.next_blink = time.monotonic() + random.uniform(2, 5)
        self.next_glance = time.monotonic() + random.uniform(1.5, 4)
        self.spin = 0.0

    def set_mood(self, mood, color=TEAL):
        """Switch mood (with a quick blink) and fade towards a colour."""
        if mood != self.mood:
            self.mood = mood
            self.blink_start = time.monotonic()
        self.target_color = color

    def look_at(self, x, y):
        """Look towards a point; x and y from -1 (left/top) to 1 (right/bottom)."""
        self.look_target = [max(-1.0, min(1.0, x)), max(-1.0, min(1.0, y))]

    def update(self, dt, idle):
        """Advance blinking, glancing and colour fades by dt seconds."""
        now = time.monotonic()
        k = min(1.0, dt * 8.0)
        for i in range(3):
            self.color[i] += (self.target_color[i] - self.color[i]) * k
        for i in range(2):
            self.look[i] += (self.look_target[i] - self.look[i]) * min(1.0, dt * 10.0)
        if self.blink_start is None and now >= self.next_blink and self.mood != 'dizzy':
            self.blink_start = now
        if self.blink_start is not None:
            t = (now - self.blink_start) / 0.15
            self.blink = math.sin(math.pi * min(t, 1.0))
            if t >= 1.0:
                self.blink_start, self.blink = None, 0.0
                gap = (4, 9) if self.mood == 'sleepy' else (2, 6)
                self.next_blink = now + random.uniform(*gap)
        if idle and now >= self.next_glance:
            self.look_target = [random.uniform(-0.7, 0.7), random.uniform(-0.4, 0.4)]
            if random.random() < 0.4:
                self.look_target = [0.0, 0.0]
            self.next_glance = now + random.uniform(1.5, 4)
        self.spin += dt * 3.0

    def draw(self, surface, pg, top=0.0):
        """Draw the face; `top` moves it up (fraction of height) to leave room below."""
        surface.fill(tuple(int(c) for c in self.color))
        w, h, mood = self.width, self.height, self.mood
        shake = h * 0.012 if mood == 'furious' else 0.0
        cx = w / 2 + random.uniform(-1, 1) * shake
        cy = h * (0.40 - top) + random.uniform(-1, 1) * shake
        r = h * 0.032
        thick = max(int(h * 0.011), 3)
        gx = self.look[0] * r * 1.2
        gy = (self.look[1] + LOOK_Y.get(mood, 0.0)) * r * 1.2
        for side in (-1, 1):
            self._eye(surface, pg, cx + side * w * 0.18 + gx, cy + gy, r, side, thick)
        self._mouth(surface, pg, cx, cy + h * 0.21, w * 0.14, thick)

    def _eye(self, surface, pg, x, y, r, side, thick):
        mood = self.mood
        if mood == 'happy':
            rect = pg.Rect(int(x - r * 1.6), int(y - r), int(r * 3.2), int(r * 2.4))
            pg.draw.arc(surface, INK, rect, 0.3, math.pi - 0.3, thick)
        elif mood == 'sleepy':
            pg.draw.line(surface, INK, (x - r * 1.4, y + r * 0.4), (x + r * 1.4, y + r * 0.4),
                         thick)
            if side > 0:
                bob = math.sin(self.spin) * r * 0.4
                surface.blit(pg.font.Font(None, int(r * 3)).render('z', True, INK),
                             (x + r * 2.5, y - r * 3 + bob))
        elif mood == 'unimpressed':
            lid, t = r * 10.5, int(thick * 1.6)
            pg.draw.line(surface, INK, (x - lid / 2, y - r * 1.25), (x + lid / 2, y - r * 1.25), t)
            pg.draw.line(surface, INK, (x - lid * 0.44, y + r * 1.25),
                         (x + lid * 0.44, y + r * 1.25), t)
            dx = max(-0.38, min(0.38, -0.22 + self.look[0] * 0.3)) * lid
            pg.draw.circle(surface, INK, (int(x + dx), int(y)), int(r * 1.05))
        elif mood == 'dizzy':
            arm, a = r * 1.35, self.spin * side
            for k in (0, 1):
                ang = a + math.pi / 4 + k * math.pi / 2
                dx, dy = math.cos(ang) * arm, math.sin(ang) * arm
                pg.draw.line(surface, INK, (x - dx, y - dy), (x + dx, y + dy), max(thick, 4))
        else:
            size = {'surprised': 1.45, 'furious': 0.75}.get(mood, 1.0)
            ew = r * 1.8 * size
            eh = max(r * 2 * size * (1 - 0.92 * self.blink), 2)
            rect = pg.Rect(int(x - ew / 2), int(y - eh / 2), int(ew), int(eh))
            pg.draw.ellipse(surface, INK, rect)
            tilt = {'angry': 1, 'furious': 1, 'worried': -1, 'sad': -1}.get(mood)
            if tilt:
                by = y - r * 2.6
                pg.draw.line(surface, INK, (x - side * r * 1.8, by + tilt * r * 0.7),
                             (x + side * r * 1.8, by - tilt * r * 0.7), thick)

    def _mouth(self, surface, pg, x, y, half, thick):
        mood = self.mood

        def curve(depth, width=1.0, wobble=0.0):
            pts = []
            for i in range(25):
                t = i / 24 * 2 - 1
                pts.append((x + t * half * width,
                            y + depth * (1 - t * t) + wobble * math.sin(t * 9 + self.spin * 4)))
            pg.draw.lines(surface, INK, False, pts, thick)

        if mood == 'surprised':
            rect = pg.Rect(int(x - half * 0.18), int(y - half * 0.1),
                           int(half * 0.36), int(half * 0.44))
            pg.draw.ellipse(surface, INK, rect, thick)
        elif mood == 'furious':
            pts = [(x - half * 0.8 + i * half * 0.2, y + (half * 0.08 if i % 2 else -half * 0.08))
                   for i in range(9)]
            pg.draw.lines(surface, INK, False, pts, thick)
        else:
            depth, width, wobble = {
                'happy': (0.45, 1.15, 0), 'focused': (0, 0.6, 0), 'worried': (0, 0.7, 0.04),
                'sad': (-0.3, 0.8, 0), 'angry': (-0.12, 0.7, 0), 'unimpressed': (-0.55, 0.6, 0),
                'sleepy': (0, 0.25, 0), 'dizzy': (0, 0.8, 0.07),
            }.get(mood, (0.25, 1.0, 0))
            curve(half * depth, width, half * wobble)


def draw_speech_bubble(surface, pg, text, now):
    """White speech bubble with big red pulsing text (used when tapped too much)."""
    w, h = surface.get_size()
    font = pg.font.Font(None, int(h * 0.16 * (1 + 0.05 * math.sin(now * 18))))
    font.set_bold(True)
    words = font.render(text, True, FURIOUS_RED)
    box = words.get_rect().inflate(int(h * 0.1), int(h * 0.05))
    box.midtop = (w // 2 + int(w * 0.18), int(h * 0.03))
    tail = [(box.left + box.width * 0.25, box.bottom - 2),
            (box.left + box.width * 0.42, box.bottom - 2),
            (box.left + box.width * 0.12, box.bottom + h * 0.09)]
    pg.draw.polygon(surface, (255, 255, 255), tail)
    pg.draw.rect(surface, (255, 255, 255), box, border_radius=int(box.height * 0.35))
    surface.blit(words, words.get_rect(center=box.center))
