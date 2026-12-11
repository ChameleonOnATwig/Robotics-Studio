"""
Show the robot's face on the touchscreen, with a Start/Stop button for /walk.

Non-critical by design: it only sends /walk goals and listens, so if this node crashes the
robot keeps doing what it was doing.

Subscribes: servos/status (ServoStatus, low battery), robot_mode (String: 'walking',
            'fallen' or 'fault' change the face).
Action client: walk (digirunner_interfaces/action/Walk). Start sends a goal, Stop cancels
            it (the controller returns to standing).
Run on a laptop in a window:  ros2 run digirunner_ui screen_ui_node --ros-args -p fullscreen:=false
"""

import os
import threading
import time

from action_msgs.msg import GoalStatus
from digirunner_interfaces.action import Walk
from digirunner_interfaces.msg import ServoStatus
from digirunner_ui.face import draw_speech_bubble, Face
from digirunner_ui.mood import choose_face, UiState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

TAP_HAPPY = 2.5              # seconds of happy face after a tap
FURIOUS_TAPS, FURIOUS_WINDOW, FURIOUS_SECONDS = 6, 3.0, 6.0
NOT_READY_SECONDS = 3.0
BUTTON_TOP = 0.80            # touches below this fraction of the height hit the button


class ScreenUi(Node):
    """Owns the ROS side; the pygame loop in main() reads and updates self.ui."""

    def __init__(self):
        super().__init__('screen_ui_node')
        self.fps = self.declare_parameter('fps', 20.0).value
        self.fullscreen = self.declare_parameter('fullscreen', True).value
        self.rotate = self.declare_parameter('rotate', 0).value          # 0, 90, 180 or 270
        self.walk_steps = self.declare_parameter('walk_steps', 20).value
        self.low_volts = self.declare_parameter('low_battery_volts', 10.5).value
        self.status_timeout = self.declare_parameter('status_timeout', 5.0).value
        if self.rotate not in (0, 90, 180, 270) or self.fps <= 0:
            raise ValueError('rotate must be 0, 90, 180 or 270, and fps > 0')

        self.ui = UiState(last_activity=time.monotonic())
        self.lock = threading.Lock()
        self.voltages = {}           # servo id -> (volts, time, responding)
        self.mode = ''
        self.goal = None             # active goal handle
        self.sending = False         # goal sent, waiting to hear if it was accepted
        self.taps = []

        self.walk = ActionClient(self, Walk, 'walk')
        self.create_subscription(ServoStatus, 'servos/status', self.on_status, 10)
        self.create_subscription(String, 'robot_mode', self.on_mode, 10)

    # ---- ROS callbacks (executor thread) ----
    def on_status(self, msg):
        now = time.monotonic()
        with self.lock:
            self.voltages[msg.id] = (msg.voltage, now, msg.responding)
            fresh = [v for v, t, ok in self.voltages.values()
                     if ok and v > 0 and now - t < self.status_timeout]
            self.ui.battery_low = bool(fresh) and min(fresh) < self.low_volts

    def on_mode(self, msg):
        with self.lock:
            self.mode = msg.data
            if msg.data in ('fallen', 'fault'):
                if self.ui.fallen_since is None:
                    self.ui.fallen_since = time.monotonic()
            else:
                self.ui.fallen_since = None
            self._update_walking()

    def on_feedback(self, msg):
        with self.lock:
            self.ui.step = msg.feedback.current_step

    def on_goal_response(self, future):
        handle = future.result()
        with self.lock:
            self.sending = False
            if not handle.accepted:
                self.get_logger().warn('/walk goal rejected')
                self._finished(False)
                return
            self.goal = handle
            self._update_walking()
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        res = future.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED and res.result.success
        self.get_logger().info(f'walk ended: status {res.status}, '
                               f'{res.result.steps_taken} steps')
        with self.lock:
            self.goal = None
            self._finished(ok)

    def _finished(self, ok):
        self.ui.finished_at, self.ui.finished_ok = time.monotonic(), ok
        self.ui.last_activity = time.monotonic()
        self._update_walking()

    def _update_walking(self):
        self.ui.walking = self.goal is not None or self.sending or self.mode == 'walking'

    # ---- Button and touches (pygame thread) ----
    def server_ready(self):
        return self.walk.server_is_ready()

    def press_button(self):
        """Start a walk, or stop the one that's running."""
        now = time.monotonic()
        with self.lock:
            self.ui.last_activity = now
            if self.goal is not None:
                self.get_logger().info('Stop pressed: cancelling /walk')
                self.goal.cancel_goal_async()
                return
            if self.sending:
                return
            if not self.server_ready():
                self.ui.not_ready_until = now + NOT_READY_SECONDS
                self.get_logger().warn('Start pressed but no /walk server is running')
                return
            self.sending = True
            self.ui.step = 0
            self._update_walking()
        self.get_logger().info(f'Start pressed: /walk goal for {self.walk_steps} steps')
        goal = Walk.Goal(steps=int(self.walk_steps))
        self.walk.send_goal_async(goal, feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_goal_response)

    def tap_face(self):
        """React to a tap on the face: happy, or furious after too many taps."""
        now = time.monotonic()
        with self.lock:
            self.ui.last_activity = now
            self.taps = [t for t in self.taps if now - t < FURIOUS_WINDOW] + [now]
            if len(self.taps) >= FURIOUS_TAPS or now < self.ui.furious_until:
                self.ui.furious_until = now + FURIOUS_SECONDS
            else:
                self.ui.tap_until = now + TAP_HAPPY

    def touch(self, x, y):
        """Handle a touch at picture position x, y (0..1)."""
        if y >= BUTTON_TOP:
            self.press_button()
        else:
            self.tap_face()

    def snapshot(self):
        with self.lock:
            return choose_face(self.ui, time.monotonic()), self.goal is not None


def to_picture(x, y, rotate):
    """Map a touch on the physical screen (0..1) to the drawn picture, allowing for rotation."""
    return {90: (1 - y, x), 180: (1 - x, 1 - y), 270: (y, 1 - x)}.get(rotate, (x, y))


def draw_button(surface, pg, font, walking, ready):
    w, h = surface.get_size()
    if walking:
        text, color = 'STOP', (200, 40, 40)
    elif ready:
        text, color = 'START', (20, 90, 90)
    else:
        text, color = 'NOT READY', (110, 110, 110)
    box = pg.Rect(int(w * 0.30), int(h * (BUTTON_TOP + 0.02)), int(w * 0.40), int(h * 0.15))
    pg.draw.rect(surface, color, box, border_radius=int(box.height * 0.4))
    label = font.render(text, True, (255, 255, 255))
    surface.blit(label, label.get_rect(center=box.center))


def run_screen(node, pg, frames=None):
    """Run the pygame loop: input, face choice, drawing. `frames` limits it (for tests)."""
    if node.fullscreen:
        window = pg.display.set_mode((0, 0), pg.FULLSCREEN)
        pg.mouse.set_visible(False)
    else:
        window = pg.display.set_mode((800, 480))
    pg.display.set_caption('DigiRunner')
    win_w, win_h = window.get_size()
    size = (win_h, win_w) if node.rotate in (90, 270) else (win_w, win_h)
    canvas = pg.Surface(size)
    face = Face(*size)
    big, small = pg.font.Font(None, size[1] // 9), pg.font.Font(None, size[1] // 14)
    clock, count, errors = pg.time.Clock(), 0, 0
    touch_start = None
    while rclpy.ok() and (frames is None or count < frames):
        dt = clock.tick(node.fps) / 1000.0
        for e in pg.event.get():
            if e.type == pg.QUIT or (e.type == pg.KEYDOWN and e.key in (pg.K_ESCAPE, pg.K_q)):
                return
            if e.type == pg.FINGERDOWN:
                touch_start = to_picture(e.x, e.y, node.rotate)
                face.look_at(touch_start[0] * 2 - 1, touch_start[1] * 2 - 1)
            elif e.type == pg.MOUSEBUTTONDOWN and not getattr(e, 'touch', False):
                touch_start = to_picture(e.pos[0] / win_w, e.pos[1] / win_h, node.rotate)
            elif e.type in (pg.FINGERUP, pg.MOUSEBUTTONUP) and touch_start is not None:
                if e.type == pg.FINGERUP or not getattr(e, 'touch', False):
                    node.touch(*touch_start)
                    touch_start = None
                    face.look_at(0, 0)
        (mood, color, caption), has_goal = node.snapshot()
        face.set_mood(mood, color)
        try:
            face.update(dt, idle=touch_start is None)
            face.draw(canvas, pg, top=0.05)
            if mood == 'furious':
                draw_speech_bubble(canvas, pg, 'STOP!!', time.monotonic())
            if caption:
                img = small.render(caption, True, (235, 235, 235))
                canvas.blit(img, img.get_rect(midbottom=(size[0] // 2, int(size[1] * 0.78))))
            draw_button(canvas, pg, big, node.ui.walking or has_goal, node.server_ready())
            shown = pg.transform.rotate(canvas, node.rotate) if node.rotate else canvas
            window.blit(shown, (0, 0))
            pg.display.flip()
            errors = 0
        except Exception as ex:      # a drawing glitch: skip the frame, give up after ~5 s
            errors += 1
            if errors == 1:
                node.get_logger().warn(f'drawing problem, skipping frames: {ex}')
            if errors > node.fps * 5:
                raise
        count += 1


def main(args=None):
    rclpy.init(args=args)
    node = ScreenUi()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
    import pygame as pg
    try:
        pg.init()
        run_screen(node, pg)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except pg.error as e:
        node.get_logger().error(f'could not open the screen: {e}')
    finally:
        pg.quit()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
