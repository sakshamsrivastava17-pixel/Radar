#!/usr/bin/env python3
"""
Dual-Turret Ultrasonic Radar - tactical HUD
Reads   angL,distL,angR,distR,tx,ty,locked\r\n   from the STM32 (USART2, 115200).

    pip install pygame pyserial

    python radar_tracker.py                 # auto-detects the ST-LINK COM port
    python radar_tracker.py --port COM5
    python radar_tracker.py --demo          # built-in simulator (no hardware)

Keys:  D = demo on/off   R = reconnect   F11 = fullscreen   ESC = quit
"""
import argparse, collections, math, os, random, sys, threading, time

import pygame
import pygame.gfxdraw as gfx

try:
    import serial
    import serial.tools.list_ports as list_ports
except ImportError:                       # the HUD still runs in demo mode
    serial = None
    list_ports = None

# ----------------------------------------------------------------------------- config
W, H = 1280, 760
SIDEBAR_X = 900
BAUD = 115200
BASE_HALF = 8.0                           # cm, turrets at X = -8 and +8
RANGE_RINGS = (20, 40, 60, 80)            # cm
R_MAX = 80.0
LOCK_R = 20.0                             # lock zone radius (firmware limit)
BEAM_HALF = 12.0                          # drawn beam half-width, degrees
BLIP_LIFE = 2.0                           # s
ANG_LO, ANG_HI = 25.0, 155.0

BG        = (6, 13, 11)                   # #060D0B
GRID      = (16, 38, 32)
GRID_HI   = (26, 66, 54)
TXT       = (176, 222, 206)
TXT_DIM   = (88, 128, 114)
EMERALD   = (36, 232, 150)
CYAN      = (40, 214, 232)
CRIMSON   = (255, 58, 72)
AMBER     = (255, 184, 48)
PANEL     = (10, 22, 19)
PANEL_EDGE = (28, 64, 54)

OX, OY = 450, 716                         # screen position of world (0, 0)
SCALE = 5.2                               # px per cm


def w2s(x, y):
    return OX + x * SCALE, OY - y * SCALE


def lerp(a, b, t):
    return a + (b - a) * t


def mix(c1, c2, t):
    return tuple(int(lerp(c1[i], c2[i], t)) for i in range(3))


# ----------------------------------------------------------------------------- data link
class Packet:
    __slots__ = ("angL", "dL", "angR", "dR", "tx", "ty", "locked", "t")


def parse_line(line):
    p = line.strip().split(",")
    if len(p) != 7:
        return None
    try:
        k = Packet()
        k.angL, k.dL, k.angR, k.dR, k.tx, k.ty = (float(v) for v in p[:6])
        k.locked = int(float(p[6])) != 0
    except ValueError:
        return None
    k.t = time.time()
    return k


class Link:
    """Serial reader. Everything waiting in the port is drained every call, so the
    scope never lags behind the servos. Reconnects automatically."""

    def __init__(self, port, baud):
        self.port_arg, self.baud = port, baud
        self.ser = None
        self.buf = b""
        self.status = "NO PORT"
        self.port_name = port or "-"
        self.next_try = 0.0
        self.total = 0
        self.stamps = collections.deque(maxlen=200)
        self.bad = 0

    def find_port(self):
        if self.port_arg:
            return self.port_arg
        if list_ports is None:
            return None
        ports = list(list_ports.comports())
        for p in ports:                   # prefer the Nucleo's ST-LINK virtual COM port
            s = ((p.description or "") + (p.manufacturer or "") + (p.hwid or "")).lower()
            if "stlink" in s or "st-link" in s or "stmicro" in s or "0483" in s:
                return p.device
        return ports[0].device if ports else None

    def close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def poll(self):
        out = []
        if serial is None:
            self.status = "PYSERIAL MISSING"
            return out
        if self.ser is None:
            now = time.time()
            if now >= self.next_try:
                self.next_try = now + 1.5
                dev = self.find_port()
                if dev is None:
                    self.status = "NO PORT FOUND"
                else:
                    try:
                        self.ser = serial.Serial(dev, self.baud, timeout=0)
                        self.port_name = dev
                        self.status = "LINK UP"
                        self.buf = b""
                    except Exception:
                        self.status = "CANNOT OPEN " + str(dev)
            return out
        try:
            n = self.ser.in_waiting                     # flush everything pending
            data = self.ser.read(n) if n else b""
        except Exception:
            self.close()
            self.status = "DISCONNECTED"
            self.next_try = time.time() + 1.0
            return out
        if data:
            self.buf += data
            if len(self.buf) > 8192:                    # never let a backlog build up
                self.buf = self.buf[-2048:]
            *lines, self.buf = self.buf.split(b"\n")
            for ln in lines:
                pk = parse_line(ln.decode("ascii", "ignore"))
                if pk is None:
                    if ln.strip():
                        self.bad += 1
                    continue
                self.total += 1
                self.stamps.append(pk.t)
                out.append(pk)
        return out

    def fps(self):
        now = time.time()
        return sum(1 for t in self.stamps if now - t < 1.0)

    def age(self):
        return (time.time() - self.stamps[-1]) if self.stamps else 99.0


class Demo:
    """Mimics the firmware (same sweep / lock / dither rules) with a moving object."""

    def __init__(self):
        self.t0 = time.time()
        self.acc = 0.0
        self.last = self.t0
        self.angL = self.angR = 30.0
        self.sweep, self.sdir = 30.0, 1.0
        self.locked = False
        self.tx = self.ty = 0.0
        self.miss = 0
        self.ph = 0
        self.total = 0
        self.stamps = collections.deque(maxlen=200)
        self.status = "DEMO MODE"
        self.port_name = "SIMULATOR"
        self.bad = 0

    def target(self, t):
        # object drifts in and out of the 20 cm zone
        return (7.0 * math.sin(t * 0.35), 11.0 + 2.0 * math.sin(t * 0.21) + 0.4 * math.sin(t * 1.3))

    def poll(self):
        now = time.time()
        self.acc += now - self.last
        self.last = now
        out = []
        while self.acc >= 0.07:
            self.acc -= 0.07
            out.append(self.step(now - self.t0))
        return out

    def step(self, t):
        px, py = self.target(t)
        if (t % 40) > 24:                              # object removed for a while
            px, py = 200.0, 200.0
        aL, aR = self.angL, self.angR
        d = []
        for xk, a in ((-BASE_HALF, aL), (BASE_HALF, aR)):
            dx, dy = px - xk, py
            r = math.hypot(dx, dy)
            b = math.degrees(math.atan2(dy, dx))
            v = 0.0
            if 2.5 <= r <= 20.0 and abs(b - a) < BEAM_HALF:
                v = max(2.6, r - 1.5 + random.uniform(-0.15, 0.15))
            if random.random() < 0.01:
                v = 0.0
            d.append(v)
        dL, dR = d
        hL, hR = dL > 0, dR > 0
        if hL or hR:
            pts = []
            if hL:
                pts.append((-BASE_HALF + dL * math.cos(math.radians(aL)), dL * math.sin(math.radians(aL))))
            if hR:
                pts.append((BASE_HALF + dR * math.cos(math.radians(aR)), dR * math.sin(math.radians(aR))))
            nx = sum(p[0] for p in pts) / len(pts)
            ny = sum(p[1] for p in pts) / len(pts)
            if not self.locked:
                self.locked, self.tx, self.ty = True, nx, ny
            else:
                self.tx = 0.65 * self.tx + 0.35 * nx
                self.ty = 0.65 * self.ty + 0.35 * ny
            self.miss = 0
            self.ph = 0
        elif self.locked:
            self.miss += 1
            if self.miss > 12:
                self.locked = False
                self.sweep = min(150.0, max(30.0, 0.5 * (self.angL + self.angR)))
        if not self.locked:
            self.sweep += self.sdir * 2.0
            if self.sweep >= 150.0:
                self.sweep, self.sdir = 150.0, -1.0
            if self.sweep <= 30.0:
                self.sweep, self.sdir = 30.0, 1.0
            self.angL = self.angR = self.sweep
        else:
            dith = 0.0
            if self.miss > 0:
                dith = -5.0 if (self.ph & 1) else 5.0
                self.ph += 1
            self.angL = min(155.0, max(25.0, math.degrees(math.atan2(self.ty, self.tx + BASE_HALF)) + dith))
            self.angR = min(155.0, max(25.0, math.degrees(math.atan2(self.ty, self.tx - BASE_HALF)) + dith))
        k = Packet()
        k.angL, k.dL, k.angR, k.dR = aL, dL, aR, dR
        k.tx, k.ty = (self.tx, self.ty) if self.locked else (0.0, 0.0)
        k.locked = self.locked
        k.t = time.time()
        self.total += 1
        self.stamps.append(k.t)
        return k

    def fps(self):
        now = time.time()
        return sum(1 for t in self.stamps if now - t < 1.0)

    def age(self):
        return 0.0

    def close(self):
        pass


# ----------------------------------------------------------------------------- HUD
class App:
    def __init__(self, args):
        pygame.init()
        pygame.display.set_caption("DUAL-TURRET RADAR // TACTICAL CONSOLE")
        flags = pygame.RESIZABLE | pygame.SCALED
        self.screen = pygame.display.set_mode((W, H), flags)
        self.clock = pygame.time.Clock()
        mono = "consolas,dejavusansmono,menlo,couriernew,monospace"
        self.f_s = pygame.font.SysFont(mono, 12)
        self.f_m = pygame.font.SysFont(mono, 15)
        self.f_b = pygame.font.SysFont(mono, 15, bold=True)
        self.f_l = pygame.font.SysFont(mono, 22, bold=True)
        self.f_xl = pygame.font.SysFont(mono, 30, bold=True)

        self.demo_mode = args.demo
        self.link = Link(args.port, args.baud)
        self.demo = Demo()
        self.shot = args.shot
        self.shot_after = args.shot_after
        self.t_start = time.time()

        # persistent state
        self.pk = None
        self.trail = pygame.Surface((W, H), pygame.SRCALPHA)       # phosphor afterglow
        self.blips = collections.deque(maxlen=400)                  # (x, y, t, turret)
        self.hist = collections.deque(maxlen=90)                    # target trail
        self.dh = [collections.deque(maxlen=160), collections.deque(maxlen=160)]
        self.lock_color = 0.0                                       # 0 = scanning, 1 = locked
        self.lock_since = 0.0
        self.prev_locked = False
        self.sm_ang = [90.0, 90.0]
        self.static = self.build_static()
        self.glow_cache = {}
        self.scan = self.make_scanlines()

    # ----- static layer: grid, arcs, ticks, labels ---------------------------------
    def build_static(self):
        s = pygame.Surface((SIDEBAR_X, H))
        s.fill(BG)
        # subtle cartesian grid every 10 cm
        for cm in range(-80, 81, 10):
            x, _ = w2s(cm, 0)
            pygame.draw.line(s, (9, 22, 19), (int(x), 70), (int(x), OY))
        for cm in range(0, 81, 10):
            _, y = w2s(0, cm)
            pygame.draw.line(s, (9, 22, 19), (20, int(y)), (SIDEBAR_X - 20, int(y)))
        # range arcs
        for r in RANGE_RINGS:
            rp = int(r * SCALE)
            rect = pygame.Rect(OX - rp, OY - rp, 2 * rp, 2 * rp)
            col = GRID_HI if r else GRID
            pygame.draw.arc(s, col, rect, math.radians(14), math.radians(166), 1)
            lx, ly = w2s(0, r)
            t = self.f_s.render("%d cm" % r, True, TXT_DIM)
            s.blit(t, (lx + 6, ly - 15))
        # radial ticks + labels every 15 deg (30..150)
        for a in range(30, 151, 15):
            rad = math.radians(a)
            x0, y0 = w2s(0, 0)
            x1, y1 = OX + math.cos(rad) * R_MAX * SCALE, OY - math.sin(rad) * R_MAX * SCALE
            pygame.draw.aaline(s, GRID, (x0, y0), (x1, y1))
            xa, ya = OX + math.cos(rad) * (R_MAX * SCALE + 10), OY - math.sin(rad) * (R_MAX * SCALE + 10)
            xb, yb = OX + math.cos(rad) * (R_MAX * SCALE - 9), OY - math.sin(rad) * (R_MAX * SCALE - 9)
            pygame.draw.aaline(s, GRID_HI, (xb, yb), (OX + math.cos(rad) * R_MAX * SCALE,
                                                       OY - math.sin(rad) * R_MAX * SCALE))
            t = self.f_s.render("%d°" % a, True, TXT)
            s.blit(t, t.get_rect(center=(xa + math.cos(rad) * 8, ya - math.sin(rad) * 6)))
        # baseline
        pygame.draw.line(s, GRID_HI, (OX - int(R_MAX * SCALE), OY), (OX + int(R_MAX * SCALE), OY), 1)
        # title strip
        pygame.draw.rect(s, PANEL, (0, 0, SIDEBAR_X, 46))
        pygame.draw.line(s, PANEL_EDGE, (0, 46), (SIDEBAR_X, 46))
        s.blit(self.f_l.render("DUAL-TURRET STEREO RADAR", True, EMERALD), (20, 10))
        s.blit(self.f_s.render("BASELINE 16.0 CM  //  L(-8,0)  R(+8,0)  //  LOCK ZONE 20 CM", True, TXT_DIM), (400, 17))
        return s

    def make_scanlines(self):
        s = pygame.Surface((W, H), pygame.SRCALPHA)
        for y in range(0, H, 3):
            pygame.draw.line(s, (0, 0, 0, 34), (0, y), (W, y))
        return s

    def glow(self, color, r):
        key = (color, r)
        sp = self.glow_cache.get(key)
        if sp is None:
            sp = pygame.Surface((r * 2 + 2, r * 2 + 2), pygame.SRCALPHA)
            for i in range(r, 0, -1):
                a = int(255 * (1 - i / r) ** 2)
                gfx.filled_circle(sp, r + 1, r + 1, i, color + (min(255, a // 2),))
            self.glow_cache[key] = sp
        return sp

    # ----- helpers ----------------------------------------------------------------
    def text(self, surf, s, font, color, pos, anchor="topleft"):
        t = font.render(s, True, color)
        r = t.get_rect(**{anchor: pos})
        surf.blit(t, r)
        return r

    def beam_poly(self, ox_cm, ang, length_cm):
        pts = [w2s(ox_cm, 0)]
        n = 10
        for i in range(n + 1):
            a = math.radians(ang - BEAM_HALF + 2 * BEAM_HALF * i / n)
            pts.append(w2s(ox_cm + math.cos(a) * length_cm, math.sin(a) * length_cm))
        return [(int(x), int(y)) for x, y in pts]

    # ----- data ingest ------------------------------------------------------------
    def ingest(self, packets):
        now = time.time()
        for pk in packets:
            self.pk = pk
            for k, (ang, d, ox) in enumerate(((pk.angL, pk.dL, -BASE_HALF), (pk.angR, pk.dR, BASE_HALF))):
                self.dh[k].append(d)
                if d > 0:
                    a = math.radians(ang)
                    self.blips.append((ox + d * math.cos(a), d * math.sin(a), now, k))
            if pk.locked:
                self.hist.append((pk.tx, pk.ty, now))
            if pk.locked and not self.prev_locked:
                self.lock_since = now
            self.prev_locked = pk.locked
        while self.blips and now - self.blips[0][2] > BLIP_LIFE:
            self.blips.popleft()
        while self.hist and now - self.hist[0][2] > 4.0:
            self.hist.popleft()

    # ----- drawing ----------------------------------------------------------------
    def draw_scope(self, surf, dt, now):
        locked = self.pk.locked if self.pk else False
        self.lock_color += ((1.0 if locked else 0.0) - self.lock_color) * min(1.0, dt * 8)
        pri = mix(EMERALD, CRIMSON, self.lock_color)
        sec = mix(CYAN, AMBER, self.lock_color)

        surf.blit(self.static, (0, 0))

        # lock perimeter: dashed glowing 20 cm ring
        rp = LOCK_R * SCALE
        pulse = 0.5 + 0.5 * math.sin(now * 3.0)
        ring_col = mix(AMBER, CRIMSON, self.lock_color)
        ov = pygame.Surface((SIDEBAR_X, H), pygame.SRCALPHA)
        for i in range(0, 360, 6):
            a0, a1 = math.radians(i), math.radians(i + 3.2)
            if not (10 <= i <= 170):
                continue
            p0 = (OX + math.cos(a0) * rp, OY - math.sin(a0) * rp)
            p1 = (OX + math.cos(a1) * rp, OY - math.sin(a1) * rp)
            pygame.draw.line(ov, ring_col + (min(255, int(120 + 100 * pulse * (0.4 + self.lock_color))),), p0, p1, 3)
            pygame.draw.line(ov, ring_col + (36,), p0, p1, 9)
        surf.blit(ov, (0, 0))
        self.text(surf, "LOCK ZONE 20 CM", self.f_s, ring_col, (OX - int(rp) - 8, OY - 8), "bottomright")

        # phosphor afterglow: decay everything, then paint the current beams
        self.trail.fill((255, 255, 255, 244), special_flags=pygame.BLEND_RGBA_MULT)
        if self.pk:
            for k, (ang, d, ox) in enumerate(((self.pk.angL, self.pk.dL, -BASE_HALF),
                                              (self.pk.angR, self.pk.dR, BASE_HALF))):
                a = ang
                self.sm_ang[k] += (a - self.sm_ang[k]) * min(1.0, dt * 20)
                col = pri if k == 0 else sec
                length = d if d > 0 else R_MAX * 0.92
                poly = self.beam_poly(ox, a, length)
                gfx.filled_polygon(self.trail, poly, col + (46,))
                # leading edge
                x0, y0 = w2s(ox, 0)
                x1, y1 = w2s(ox + math.cos(math.radians(a)) * length, math.sin(math.radians(a)) * length)
                pygame.draw.aaline(self.trail, col + (255,), (x0, y0), (x1, y1))
        surf.blit(self.trail, (0, 0), area=pygame.Rect(0, 46, SIDEBAR_X, H - 46))

        # current beam outlines + turret bases
        if self.pk:
            for k, (ang, d, ox) in enumerate(((self.pk.angL, self.pk.dL, -BASE_HALF),
                                              (self.pk.angR, self.pk.dR, BASE_HALF))):
                col = pri if k == 0 else sec
                poly = self.beam_poly(ox, ang, d if d > 0 else R_MAX * 0.92)
                pygame.draw.aalines(surf, mix(col, (255, 255, 255), 0.15), False, poly[:1] + poly[1:], 1)
        for k, ox in enumerate((-BASE_HALF, BASE_HALF)):
            x, y = w2s(ox, 0)
            gfx.filled_circle(surf, int(x), int(y), 6, (14, 40, 33))
            gfx.aacircle(surf, int(x), int(y), 6, pri if k == 0 else sec)
            self.text(surf, "L" if k == 0 else "R", self.f_b, TXT, (x, y + 18), "midtop")

        # blips: glow + alpha/size decay over 2 s
        add = pygame.Surface((SIDEBAR_X, H), pygame.SRCALPHA)
        for (x, y, t, k) in self.blips:
            age = (now - t) / BLIP_LIFE
            if age >= 1.0:
                continue
            fade = 1.0 - age
            r = int(5 + 13 * fade)
            col = (AMBER if self.lock_color > 0.5 else EMERALD) if k == 0 else (CRIMSON if self.lock_color > 0.5 else CYAN)
            sp = self.glow(col, r + 4)
            sp.set_alpha(int(255 * fade))
            sx, sy = w2s(x, y)
            add.blit(sp, (sx - sp.get_width() / 2, sy - sp.get_height() / 2), special_flags=pygame.BLEND_RGBA_ADD)
            gfx.filled_circle(add, int(sx), int(sy), max(1, int(2 + 2 * fade)), col + (int(255 * fade),))
        surf.blit(add, (0, 0))

        # target trail + reticle
        if self.pk and self.pk.locked:
            pts = [w2s(x, y) for (x, y, t) in self.hist]
            if len(pts) > 1:
                for i in range(1, len(pts)):
                    f = i / len(pts)
                    pygame.draw.aaline(surf, mix(BG, AMBER, f), pts[i - 1], pts[i])
            self.draw_reticle(surf, self.pk.tx, self.pk.ty, now)

    def draw_reticle(self, surf, x, y, now):
        sx, sy = w2s(x, y)
        sx, sy = int(sx), int(sy)
        pulse = 0.5 + 0.5 * math.sin((now - self.lock_since) * 6.0)
        r = int(24 + 5 * pulse)
        rot = (now - self.lock_since) * 1.6
        col = mix(CRIMSON, AMBER, 0.25 + 0.5 * pulse)
        sp = self.glow(CRIMSON, 34)
        surf.blit(sp, (sx - sp.get_width() // 2, sy - sp.get_height() // 2), special_flags=pygame.BLEND_RGB_ADD)
        # rotating diamond ring
        for i in range(4):
            a0 = rot + i * math.pi / 2
            p0 = (sx + math.cos(a0 - 0.35) * (r + 8), sy + math.sin(a0 - 0.35) * (r + 8))
            p1 = (sx + math.cos(a0 + 0.35) * (r + 8), sy + math.sin(a0 + 0.35) * (r + 8))
            pygame.draw.line(surf, col, p0, p1, 2)
        # corner brackets
        L = 9
        for sxn, syn in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
            cx, cy = sx + sxn * r, sy + syn * r
            pygame.draw.line(surf, col, (cx, cy), (cx - sxn * L, cy), 2)
            pygame.draw.line(surf, col, (cx, cy), (cx, cy - syn * L), 2)
        # crosshair with gap
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            pygame.draw.line(surf, col, (sx + dx * 5, sy + dy * 5), (sx + dx * (r - 4), sy + dy * (r - 4)), 1)
        gfx.filled_circle(surf, sx, sy, 3, col)
        # callout tag
        rng = math.hypot(x, y)
        lines = ["X %+6.1f cm" % x, "Y %+6.1f cm" % y, "R %6.1f cm" % rng]
        tw = max(self.f_s.size(s)[0] for s in lines) + 14
        th = 3 * 15 + 10
        bx, by = sx + r + 22, sy - r - th - 6
        if bx + tw > SIDEBAR_X - 6:
            bx = sx - r - 22 - tw
        if by < 54:
            by = sy + r + 8
        pygame.draw.line(surf, col, (sx + r * 0.7, sy - r * 0.7), (bx, by + th), 1)
        tag = pygame.Surface((tw, th), pygame.SRCALPHA)
        tag.fill((20, 6, 8, 215))
        surf.blit(tag, (bx, by))
        pygame.draw.rect(surf, col, (bx, by, tw, th), 1)
        for i, s in enumerate(lines):
            self.text(surf, s, self.f_s, TXT, (bx + 7, by + 5 + i * 15))

    # ----- sidebar ----------------------------------------------------------------
    def card(self, surf, x, y, w, h, title):
        pygame.draw.rect(surf, PANEL, (x, y, w, h))
        pygame.draw.rect(surf, PANEL_EDGE, (x, y, w, h), 1)
        pygame.draw.line(surf, EMERALD, (x, y), (x + 18, y), 2)
        self.text(surf, title, self.f_s, TXT_DIM, (x + 10, y + 7))

    def gauge(self, surf, x, y, w, ang, col, label, dist):
        self.text(surf, label, self.f_b, col, (x, y))
        self.text(surf, "%5.1f°" % ang, self.f_b, TXT, (x + w, y), "topright")
        by = y + 24
        pygame.draw.rect(surf, (4, 10, 8), (x, by, w, 8))
        pygame.draw.rect(surf, PANEL_EDGE, (x, by, w, 8), 1)
        f = (min(max(ang, ANG_LO), ANG_HI) - ANG_LO) / (ANG_HI - ANG_LO)
        pygame.draw.rect(surf, mix(BG, col, 0.5), (x + 1, by + 1, int((w - 2) * f), 6))
        pygame.draw.rect(surf, col, (x + int((w - 4) * f), by - 2, 3, 12))
        self.text(surf, "25°", self.f_s, TXT_DIM, (x, by + 12))
        self.text(surf, "155°", self.f_s, TXT_DIM, (x + w, by + 12), "topright")
        self.text(surf, "DIST", self.f_s, TXT_DIM, (x, by + 32))
        if dist > 0:
            self.text(surf, "%5.1f cm" % dist, self.f_l, col, (x + w, by + 26), "topright")
        else:
            self.text(surf, "--- cm", self.f_l, TXT_DIM, (x + w, by + 26), "topright")

    def draw_sidebar(self, surf, now):
        x0, w = SIDEBAR_X + 12, W - SIDEBAR_X - 24
        pygame.draw.rect(surf, (7, 16, 14), (SIDEBAR_X, 0, W - SIDEBAR_X, H))
        pygame.draw.line(surf, PANEL_EDGE, (SIDEBAR_X, 0), (SIDEBAR_X, H), 1)
        pk = self.pk
        src = self.demo if self.demo_mode else self.link
        locked = bool(pk and pk.locked)

        # mode badge
        self.card(surf, x0, 12, w, 84, "SYSTEM MODE")
        if locked:
            flash = int(now * 3) % 2 == 0
            col = CRIMSON if flash else (150, 30, 40)
            pygame.draw.rect(surf, mix(BG, CRIMSON, 0.18 if flash else 0.07), (x0 + 10, 34, w - 20, 50))
            pygame.draw.rect(surf, col, (x0 + 10, 34, w - 20, 50), 2)
            self.text(surf, "[ TARGET LOCKED ]", self.f_l, col, (x0 + w // 2, 59), "center")
        else:
            pygame.draw.rect(surf, mix(BG, EMERALD, 0.10), (x0 + 10, 34, w - 20, 50))
            pygame.draw.rect(surf, EMERALD, (x0 + 10, 34, w - 20, 50), 2)
            self.text(surf, "[ SCANNING ]", self.f_l, EMERALD, (x0 + w // 2, 59), "center")

        # turrets
        self.card(surf, x0, 106, w, 150, "LEFT TURRET  //  X = -8.0 CM")
        self.gauge(surf, x0 + 12, 128, w - 24, pk.angL if pk else 0.0, mix(EMERALD, CRIMSON, self.lock_color),
                   "SERVO 1  PA1", pk.dL if pk else 0.0)
        self.card(surf, x0, 266, w, 150, "RIGHT TURRET  //  X = +8.0 CM")
        self.gauge(surf, x0 + 12, 288, w - 24, pk.angR if pk else 0.0, mix(CYAN, AMBER, self.lock_color),
                   "SERVO 2  PB10", pk.dR if pk else 0.0)

        # target coordinates
        self.card(surf, x0, 426, w, 118, "TARGET SOLUTION")
        if locked:
            vals = (("X", pk.tx), ("Y", pk.ty), ("RANGE", math.hypot(pk.tx, pk.ty)))
        else:
            vals = (("X", None), ("Y", None), ("RANGE", None))
        for i, (n, v) in enumerate(vals):
            yy = 448 + i * 28
            self.text(surf, n, self.f_m, TXT_DIM, (x0 + 14, yy + 3))
            self.text(surf, ("%+7.1f cm" % v) if v is not None else "  ---.- cm", self.f_l,
                      (AMBER if locked else TXT_DIM), (x0 + w - 12, yy), "topright")

        # range sparkline
        self.card(surf, x0, 554, w, 82, "ECHO HISTORY  L / R  (0-20 CM)")
        gx, gy, gw, gh = x0 + 10, 574, w - 20, 54
        pygame.draw.rect(surf, (4, 10, 8), (gx, gy, gw, gh))
        for k, col in enumerate((EMERALD, CYAN)):
            pts = []
            data = list(self.dh[k])
            for i, d in enumerate(data):
                if d > 0:
                    px = gx + gw * (i / 160.0) + gw * (1 - len(data) / 160.0)
                    pts.append((px, gy + gh - 2 - (gh - 4) * min(d, 20.0) / 20.0))
                else:
                    if len(pts) > 1:
                        pygame.draw.aalines(surf, col, False, pts)
                    pts = []
            if len(pts) > 1:
                pygame.draw.aalines(surf, col, False, pts)
            elif len(pts) == 1:
                gfx.pixel(surf, int(pts[0][0]), int(pts[0][1]), col)

        # link status
        self.card(surf, x0, 646, w, 102, "SERIAL LINK")
        st = src.status
        up = (self.demo_mode) or (st == "LINK UP" and src.age() < 1.5)
        if not self.demo_mode and st == "LINK UP" and src.age() >= 1.5:
            st = "NO DATA"
        col = (EMERALD if up else CRIMSON) if not self.demo_mode else AMBER
        gfx.filled_circle(surf, x0 + 18, 677, 5, col)
        gfx.aacircle(surf, x0 + 18, 677, 5, col)
        self.text(surf, st, self.f_b, col, (x0 + 32, 669))
        self.text(surf, "PORT  %s @ %d" % (src.port_name, BAUD), self.f_s, TXT_DIM, (x0 + 12, 692))
        self.text(surf, "RATE %3d pkt/s   RX %d   ERR %d" % (src.fps(), src.total, src.bad),
                  self.f_s, TXT, (x0 + 12, 708))
        self.text(surf, "[D] demo  [R] reconnect  [ESC] quit", self.f_s, TXT_DIM, (x0 + 12, 726))

    # ----- main loop --------------------------------------------------------------
    def run(self):
        last = time.time()
        frame = 0
        running = True
        while running:
            now = time.time()
            dt = min(0.1, now - last)
            last = now
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    if e.key == pygame.K_ESCAPE:
                        running = False
                    elif e.key == pygame.K_d:
                        self.demo_mode = not self.demo_mode
                        self.pk = None
                        self.blips.clear()
                        self.hist.clear()
                    elif e.key == pygame.K_r:
                        self.link.close()
                        self.link.next_try = 0.0
                    elif e.key == pygame.K_F11:
                        pygame.display.toggle_fullscreen()

            src = self.demo if self.demo_mode else self.link
            self.ingest(src.poll())            # drains the whole serial buffer

            scr = self.screen
            scr.fill(BG)
            self.draw_scope(scr, dt, now)
            self.draw_sidebar(scr, now)
            scr.blit(self.scan, (0, 0))
            pygame.display.flip()
            self.clock.tick(60)
            frame += 1

            if self.shot and (now - self.t_start) >= self.shot_after:
                pygame.image.save(scr, self.shot)
                running = False
        self.link.close()
        pygame.quit()


def main():
    ap = argparse.ArgumentParser(description="Dual-turret radar tactical HUD")
    ap.add_argument("--port", help="serial port (default: auto-detect ST-LINK)")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--demo", action="store_true", help="run the built-in simulator")
    ap.add_argument("--shot", help="save a screenshot to this file and exit")
    ap.add_argument("--shot-after", type=float, default=6.0, help="seconds before --shot")
    args = ap.parse_args()
    App(args).run()


if __name__ == "__main__":
    main()