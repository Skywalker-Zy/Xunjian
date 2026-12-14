"""Anti-burn-in Chrome Dino Runner screensaver (Auto-pilot + Tap-to-Play) for 1024x600 screen.

Designed for 24/7 reliability on capacitive touchscreens:
- Smooth full-spectrum HSV color cycling across ALL text, sprites, horizon, and button borders
- Continuous gentle spatial drift to eliminate static pixel burn-in
- Debounced, re-entrancy-safe real QPushButton touch controls + guard zones
- Bounded counters/allocations and guaranteed timer cleanup in done()/closeEvent()
"""

from datetime import datetime
import math
import random
import time

from PyQt5.QtCore import QRect, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import QDialog, QPushButton


DINO_BODY = (
    "        ########",
    "       ## ######",
    "       #########",
    "       #########",
    "       #####    ",
    "       ######## ",
    "      ######    ",
    "#    ########   ",
    "#   ########### ",
    "## #########  # ",
    "############    ",
    "###########     ",
    " ##########     ",
    "  ########      ",
    "   ######       ",
)

DINO_LEGS_A = (
    "   ##   ##      ",
    "   #     ##     ",
    "   ##           ",
)

DINO_LEGS_B = (
    "   ##   ##      ",
    "    ##   #      ",
    "         ##     ",
)

DINO_LEGS_JUMP = (
    "   ##   ##      ",
    "   ##   ##      ",
    "                ",
)

CACTUS_SMALL = (
    "   ##   ",
    "   ##   ",
    "#  ##   ",
    "#  ##  #",
    "#  ##  #",
    "#####  #",
    "   #####",
    "   ##   ",
    "   ##   ",
    "   ##   ",
    "   ##   ",
)

CACTUS_TALL = (
    "    ##    ",
    "    ##    ",
    " #  ##    ",
    " #  ##  # ",
    " #  ##  # ",
    " #  ##  # ",
    " #####  # ",
    "    ##### ",
    "    ##    ",
    "    ##    ",
    "    ##    ",
    "    ##    ",
    "    ##    ",
    "    ##    ",
)

BIRD_FRAME_A = (
    "    ##      ",
    "   ####     ",
    "  ######    ",
    "#########   ",
    "  ##########",
    "      ####  ",
    "       ##   ",
)

BIRD_FRAME_B = (
    "      ##    ",
    "  #######   ",
    "############",
    "   ######   ",
    "    ####    ",
    "     ##     ",
    "            ",
)

CLOUD_SPRITE = (
    "     #####      ",
    "   #########    ",
    " #############  ",
    "################",
)

MAX_OBSTACLES = 10
MAX_SCORE = 99999
TWO_PI = 2.0 * math.pi


def _draw_sprite(painter: QPainter, sprite, x: int, y: int, px: int, color: QColor):
    painter.setPen(Qt.NoPen)
    painter.setBrush(color)
    for row_idx, row in enumerate(sprite):
        ry = y + row_idx * px
        for col_idx, ch in enumerate(row):
            if ch == "#":
                painter.drawRect(x + col_idx * px, ry, px, px)


class DinoScreensaverDialog(QDialog):
    """Fullscreen anti-burn-in Dino Runner screensaver with auto-pilot & interactive play."""

    def __init__(self, fullscreen: bool = True, parent=None):
        super().__init__(parent)
        self.setModal(True)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setFixedSize(1024, 600)

        self._fullscreen = fullscreen
        self._auto_mode = True
        self._game_over = False
        self._px = 4

        # Monotonic touch guards (immune to NTP wall-clock jumps & touch bounce)
        now = time.monotonic()
        self._ignore_canvas_until = now + 0.40
        self._last_mode_toggle_at = 0.0
        self._last_style_refresh_at = 0.0
        self._last_style_key = None
        self._last_clock_text = datetime.now().strftime("%H:%M:%S")
        self._last_clock_check_at = now
        self._press_on_canvas = False

        # Pre-allocated fonts (zero per-frame QFont allocation over 24/7 runs)
        self._font_clock = QFont("Noto Sans Mono CJK SC", 24, QFont.Bold)
        self._font_hint = QFont("Noto Sans CJK SC", 13, QFont.Bold)
        self._font_score = QFont("Noto Sans Mono CJK SC", 18, QFont.Bold)
        self._font_gameover = QFont("Noto Sans CJK SC", 24, QFont.Bold)
        self._font_gameover_sub = QFont("Noto Sans CJK SC", 14, QFont.Bold)

        # Physics & game state (all bounded so long runs never overflow)
        self._dino_x = 130.0
        self._dino_y = 0.0
        self._dino_vy = 0.0
        self._gravity = 0.85
        self._jump_vel = 16.5
        self._speed = 8.5
        self._score = 0.0
        self._best_score = 0
        self._anim_step = 0

        # Smooth bounded phase accumulators for anti-burn-in drift & full-spectrum color cycling
        self._hue = 0.36  # starts in retro green, rotates smoothly through full HSV wheel
        self._ground_phase = 0.0
        self._clock_phase = 0.0
        self._btn_phase = 0.0
        self._star_phase = 0.0
        self._base_ground_y = 415.0
        self._ground_y = self._base_ground_y

        self._obstacles = []
        self._next_spawn = 45
        self._ground_bumps = [
            [float(random.randint(0, 1024)), random.randint(2, 10), random.randint(4, 16)]
            for _ in range(28)
        ]
        self._clouds = [
            [float(random.randint(80, 1000)), random.randint(90, 230), random.uniform(0.5, 1.3)]
            for _ in range(4)
        ]
        self._stars = [
            (random.randint(20, 1000), random.randint(30, 280), random.uniform(0.0, TWO_PI))
            for _ in range(22)
        ]

        # Real QPushButtons inset comfortably from capacitive bezel edges
        self.btn_exit = QPushButton("✕ 退出屏保", self)
        self.btn_exit.setFocusPolicy(Qt.NoFocus)
        self.btn_exit.setFixedSize(156, 50)
        self.btn_exit.move(838, 24)
        self.btn_exit.clicked.connect(self._on_exit_clicked)

        self.btn_mode = QPushButton("🎮 自己玩一局", self)
        self.btn_mode.setFocusPolicy(Qt.NoFocus)
        self.btn_mode.setFixedSize(216, 56)
        self.btn_mode.move(770, 512)
        self.btn_mode.clicked.connect(self._on_toggle_mode_clicked)

        self._apply_button_styles(force=True)

        self._timer = QTimer(self)
        self._timer.setInterval(25)  # ~40 FPS
        self._timer.timeout.connect(self._step)
        self._timer.start()

        if self._fullscreen:
            self.showFullScreen()

    def _primary_color(self) -> QColor:
        """Primary rotating color (full HSV spectrum in auto mode for even RGB subpixel wear)."""
        return QColor.fromHsvF(self._hue, 0.72, 0.92)

    def _secondary_color(self) -> QColor:
        """Harmonious secondary rotating color for hints, exit button, and subtle accents."""
        if self._auto_mode:
            # Opposite/triadic hue also smoothly rotates so NO text or border stays one static color
            return QColor.fromHsvF((self._hue + 0.16) % 1.0, 0.58, 0.86)
        return QColor("#f87171")

    def _apply_button_styles(self, force: bool = False):
        now = time.monotonic()
        if not force and (now - self._last_style_refresh_at) < 0.45:
            return

        primary = self._primary_color()
        secondary = self._secondary_color()
        # Quantize key to avoid redundant QSS re-parsing
        style_key = (
            self._auto_mode,
            primary.name(),
            secondary.name(),
        )
        if not force and style_key == self._last_style_key:
            return

        self._last_style_refresh_at = now
        self._last_style_key = style_key

        p_hex = primary.name()
        p_bg = f"rgba({primary.red() // 6}, {primary.green() // 6}, {primary.blue() // 6}, 215)"
        p_pressed = f"rgba({primary.red() // 3}, {primary.green() // 3}, {primary.blue() // 3}, 240)"

        s_hex = secondary.name()
        s_bg = f"rgba({secondary.red() // 6}, {secondary.green() // 6}, {secondary.blue() // 6}, 215)"
        s_pressed = f"rgba({secondary.red() // 3}, {secondary.green() // 3}, {secondary.blue() // 3}, 240)"

        self.btn_mode.setText("🎮 自己玩一局" if self._auto_mode else "🤖 切回自动屏保")
        self.btn_mode.setStyleSheet(
            f"QPushButton {{"
            f"  background-color: {p_bg};"
            f"  color: {p_hex};"
            f"  border: 2px solid {p_hex};"
            f"  border-radius: 12px;"
            f"  font-size: 16px;"
            f"  font-weight: bold;"
            f"}}"
            f"QPushButton:pressed {{"
            f"  background-color: {p_pressed};"
            f"}}"
        )
        self.btn_exit.setStyleSheet(
            f"QPushButton {{"
            f"  background-color: {s_bg};"
            f"  color: {s_hex};"
            f"  border: 2px solid {s_hex};"
            f"  border-radius: 10px;"
            f"  font-size: 15px;"
            f"  font-weight: bold;"
            f"}}"
            f"QPushButton:pressed {{"
            f"  background-color: {s_pressed};"
            f"}}"
        )

    def _on_exit_clicked(self):
        self.accept()

    def _on_toggle_mode_clicked(self):
        now = time.monotonic()
        # Debounce capacitive double-fire on button
        if now - self._last_mode_toggle_at < 0.30:
            return
        self._last_mode_toggle_at = now
        self._auto_mode = not self._auto_mode
        self._ignore_canvas_until = now + 0.40
        self._press_on_canvas = False
        self._reset_run()
        self._apply_button_styles(force=True)
        self.update()

    def _reset_run(self):
        self._dino_y = 0.0
        self._dino_vy = 0.0
        self._speed = 8.5
        self._score = 0.0
        self._game_over = False
        self._obstacles.clear()
        self._next_spawn = 35

    def _jump(self):
        if self._dino_y <= 0.1:
            self._dino_vy = self._jump_vel

    def _dino_hitbox(self) -> QRect:
        w = 16 * self._px
        h = 18 * self._px
        top = int(self._ground_y - h - self._dino_y)
        return QRect(int(self._dino_x) + 10, top + 8, w - 22, h - 14)

    def _spawn_obstacle(self):
        if len(self._obstacles) >= MAX_OBSTACLES:
            return
        kind = random.choices(("small", "tall", "double", "bird"), weights=(38, 32, 16, 14))[0]
        if kind == "small":
            w, h, y_off = 8 * self._px, 11 * self._px, 0
        elif kind == "tall":
            w, h, y_off = 10 * self._px, 14 * self._px, 0
        elif kind == "double":
            w, h, y_off = 17 * self._px, 11 * self._px, 0
        else:
            w, h = 12 * self._px, 7 * self._px
            y_off = random.choice((24, 96))
        self._obstacles.append({
            "kind": kind,
            "x": 1060.0,
            "w": w,
            "h": h,
            "y_off": y_off,
        })

    def _step(self):
        self._anim_step = (self._anim_step + 1) % 280

        # Smooth bounded phase progression (never overflows even after months of uptime)
        self._ground_phase = (self._ground_phase + 0.004) % TWO_PI
        self._clock_phase = (self._clock_phase + 0.006) % TWO_PI
        self._btn_phase = (self._btn_phase + 0.005) % TWO_PI
        self._star_phase = (self._star_phase + 0.05) % TWO_PI

        # Continuous full-spectrum color rotation in auto screensaver mode (~40s per full rainbow)
        if self._auto_mode:
            self._hue = (self._hue + 0.00062) % 1.0
            self._apply_button_styles(force=False)

        self._ground_y = self._base_ground_y + math.sin(self._ground_phase) * 48.0

        # Refresh clock string at ~2 Hz instead of every frame
        now = time.monotonic()
        if now - self._last_clock_check_at >= 0.5:
            self._last_clock_check_at = now
            self._last_clock_text = datetime.now().strftime("%H:%M:%S")

        # Gentle periodic drift of button positions (safe inset from edges, avoids static pixel burn-in)
        if self._anim_step % 40 == 0:
            dx = int(14 * math.sin(self._btn_phase))
            dy = int(6 * math.cos(self._btn_phase))
            self.btn_mode.move(766 + dx, 510 + dy)
            self.btn_exit.move(836 - dx // 2, 22 + abs(dy))

        for cloud in self._clouds:
            cloud[0] -= cloud[2]
            if cloud[0] < -90.0:
                cloud[0] = 1080.0
                cloud[1] = random.randint(85, 230)

        if self._game_over:
            self.update()
            return

        self._score += 0.22
        if self._score > MAX_SCORE:
            self._best_score = MAX_SCORE
            self._score = 0.0
        self._speed = min(14.5, 8.5 + (self._score % 3000.0) * 0.0025)

        if self._auto_mode and self._dino_y <= 0.1:
            dino_front = self._dino_x + 16 * self._px
            trigger_dist = 82.0 + self._speed * 8.5
            for obs in self._obstacles:
                dist = obs["x"] - dino_front
                if 0.0 < dist < trigger_dist:
                    if obs["kind"] == "bird" and obs["y_off"] >= 80:
                        continue
                    self._jump()
                    break

        if self._dino_y > 0.0 or self._dino_vy > 0.0:
            self._dino_y += self._dino_vy
            self._dino_vy -= self._gravity
            if self._dino_y <= 0.0:
                self._dino_y = 0.0
                self._dino_vy = 0.0

        for bump in self._ground_bumps:
            bump[0] -= self._speed
            if bump[0] + bump[2] < 0.0:
                bump[0] = float(1024 + random.randint(10, 80))
                bump[1] = random.randint(3, 12)
                bump[2] = random.randint(4, 18)

        self._next_spawn -= 1
        if self._next_spawn <= 0:
            self._spawn_obstacle()
            self._next_spawn = random.randint(36, 76)

        dino_box = self._dino_hitbox()
        kept = []
        collided = False
        for obs in self._obstacles:
            obs["x"] -= self._speed
            if obs["x"] + obs["w"] < -20.0:
                continue
            obs_top = int(self._ground_y - obs["h"] - obs["y_off"])
            obs_box = QRect(int(obs["x"]) + 4, obs_top + 4, obs["w"] - 8, obs["h"] - 8)
            if not collided and dino_box.intersects(obs_box):
                collided = True
                self._best_score = min(MAX_SCORE, max(self._best_score, int(self._score)))
                if self._auto_mode:
                    self._reset_run()
                    kept = []
                    break
                self._game_over = True
            kept.append(obs)
        if not (collided and self._auto_mode):
            self._obstacles = kept

        self.update()

    def _in_button_guard_zone(self, pos) -> bool:
        # Generous non-exit safety buffer around buttons so edge touches never misfire
        mode_guard = self.btn_mode.geometry().adjusted(-44, -44, 44, 44)
        exit_guard = self.btn_exit.geometry().adjusted(-20, -20, 20, 20)
        return mode_guard.contains(pos) or exit_guard.contains(pos)

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            event.ignore()
            return
        if time.monotonic() < self._ignore_canvas_until:
            event.accept()
            return

        pos = event.pos()
        if self._in_button_guard_zone(pos):
            self._press_on_canvas = False
            event.accept()
            return

        if self._auto_mode:
            # Mark press and wake on release so stray partial touches/slides near buttons don't misfire
            self._press_on_canvas = True
            event.accept()
            return

        # Interactive Play mode: immediate jump response on press for snappy feel
        self._press_on_canvas = False
        if self._game_over:
            self._reset_run()
        else:
            self._jump()
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        if event.button() != Qt.LeftButton:
            event.ignore()
            return
        if self._auto_mode and self._press_on_canvas:
            self._press_on_canvas = False
            if time.monotonic() >= self._ignore_canvas_until and not self._in_button_guard_zone(event.pos()):
                self.accept()
                return
        self._press_on_canvas = False
        event.accept()

    def mouseDoubleClickEvent(self, event):
        # Handle rapid double-taps gracefully as normal taps in play mode; ignore in auto mode
        if not self._auto_mode and event.button() == Qt.LeftButton:
            self.mousePressEvent(event)
        else:
            event.accept()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape:
            self.accept()
        elif event.key() in (Qt.Key_Space, Qt.Key_Up):
            if self._auto_mode:
                self._on_toggle_mode_clicked()
            elif self._game_over:
                self._reset_run()
            else:
                self._jump()
        else:
            super().keyPressEvent(event)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        primary = self._primary_color()
        secondary = self._secondary_color()

        # Pure black background
        painter.fillRect(self.rect(), QColor("#000000"))

        # Subtle twinkling stars in rotating primary/secondary tints
        for idx, (sx, sy, phase) in enumerate(self._stars):
            base = primary if idx % 2 == 0 else secondary
            alpha = 40 + int(60 * (0.5 + 0.5 * math.sin(self._star_phase + phase)))
            painter.fillRect(sx, sy, 3, 3, QColor(base.red(), base.green(), base.blue(), alpha))

        # Drifting pixel clouds
        cloud_color = QColor(primary.red(), primary.green(), primary.blue(), 42)
        for cx, cy, _ in self._clouds:
            _draw_sprite(painter, CLOUD_SPRITE, int(cx), int(cy), 3, cloud_color)

        # Floating clock & mode subtitle (both smoothly shift position AND rotate color!)
        clock_x = 34 + int(34 * (0.5 + 0.5 * math.sin(self._clock_phase)))
        clock_y = 20 + int(14 * (0.5 + 0.5 * math.cos(self._clock_phase * 0.85)))
        painter.setPen(QColor(primary.red(), primary.green(), primary.blue(), 220))
        painter.setFont(self._font_clock)
        painter.drawText(clock_x, clock_y + 28, self._last_clock_text)

        mode_tag = "自动屏保模式 · 轻触画面唤醒或点右下角试玩" if self._auto_mode else "手动试玩模式 · 点击画面跳跃"
        painter.setPen(QColor(secondary.red(), secondary.green(), secondary.blue(), 205))
        painter.setFont(self._font_hint)
        painter.drawText(clock_x, clock_y + 54, mode_tag)

        # Score display (also shifts slightly and rotates color)
        score_text = f"HI {self._best_score:05d}   {int(self._score):05d}"
        score_dy = int(6 * math.sin(self._clock_phase))
        painter.setPen(QColor(primary.red(), primary.green(), primary.blue(), 215))
        painter.setFont(self._font_score)
        painter.drawText(QRect(430, 26 + score_dy, 370, 36), Qt.AlignRight | Qt.AlignVCenter, score_text)

        # Horizon ground line & scrolling pebbles
        gy = int(self._ground_y)
        painter.setPen(QPen(QColor(primary.red(), primary.green(), primary.blue(), 150), 2))
        painter.drawLine(0, gy, 1024, gy)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(secondary.red(), secondary.green(), secondary.blue(), 110))
        for bx, by, bw in self._ground_bumps:
            painter.drawRect(int(bx), gy + by, bw, 2)

        # Obstacles
        obs_color = QColor(primary.red(), primary.green(), primary.blue(), 220)
        for obs in self._obstacles:
            ox = int(obs["x"])
            oy = int(self._ground_y - obs["h"] - obs["y_off"])
            kind = obs["kind"]
            if kind == "small":
                _draw_sprite(painter, CACTUS_SMALL, ox, oy, self._px, obs_color)
            elif kind == "tall":
                _draw_sprite(painter, CACTUS_TALL, ox, oy, self._px, obs_color)
            elif kind == "double":
                _draw_sprite(painter, CACTUS_SMALL, ox, oy, self._px, obs_color)
                _draw_sprite(painter, CACTUS_SMALL, ox + 9 * self._px, oy, self._px, obs_color)
            else:
                bird = BIRD_FRAME_A if (self._anim_step // 7) % 2 == 0 else BIRD_FRAME_B
                _draw_sprite(painter, bird, ox, oy, self._px, obs_color)

        # Dino
        if self._dino_y > 1.0:
            legs = DINO_LEGS_JUMP
        else:
            legs = DINO_LEGS_A if (self._anim_step // 4) % 2 == 0 else DINO_LEGS_B
        dino_sprite = DINO_BODY + legs
        dino_top = int(self._ground_y - len(dino_sprite) * self._px - self._dino_y)
        _draw_sprite(painter, dino_sprite, int(self._dino_x), dino_top, self._px, primary)

        # Game Over overlay (all borders & text tinted with current palette)
        if self._game_over:
            box = QRect(312, 185, 400, 120)
            painter.setPen(QPen(primary, 2))
            painter.setBrush(QColor(8, 12, 20, 232))
            painter.drawRoundedRect(box, 12, 12)
            painter.setPen(primary)
            painter.setFont(self._font_gameover)
            painter.drawText(QRect(312, 198, 400, 44), Qt.AlignCenter, "GAME OVER")
            painter.setPen(secondary)
            painter.setFont(self._font_gameover_sub)
            painter.drawText(QRect(312, 248, 400, 38), Qt.AlignCenter, "轻触画面再来一局 · 或点右上角退出")

        painter.end()

    def _stop_timer(self):
        if self._timer.isActive():
            self._timer.stop()

    def done(self, result):
        self._stop_timer()
        super().done(result)

    def hideEvent(self, event):
        self._stop_timer()
        super().hideEvent(event)

    def closeEvent(self, event):
        self._stop_timer()
        super().closeEvent(event)
