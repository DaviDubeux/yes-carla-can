#!/usr/bin/env python3
"""
Operator control GUI — the humanoid analogue of yes-carla-can's pygame control window.

This is the legit command source. Like CARLA's manual-control client, it is a SEPARATE process that
streams command frames onto the CAN bus; the MuJoCo plant (mujoco_can_bridge.py) only listens. Because
the commands ride the bus from here, a DoS flood that saturates the bus starves these packets and the
robot stops responding — the same reason flooding works in yes-carla-can.

Window: a 2D schematic of the robot's joints as clickable dots.
  - click a joint        -> select it (one joint at a time)
  - UP / DOWN arrows     -> change the selected joint's position reference (p_des)
  - LEFT / RIGHT arrows  -> move selection to the previous / next joint
  - R                    -> reset the selected joint's reference to 0
Every tick it sends <joint>_MIT_CMD for ALL joints (each holding its reference), so the robot holds
its pose and the IDS sees normal command traffic; only the selected joint's reference is adjustable.

    python3 humanoid_control_gui.py          # reads .can_env for the bus, same as the other scripts
"""
import os
import time

import can
import cantools

from can_transport import open_bus
from humanoid.protocol import JOINTS

REPO_DIR = os.path.dirname(os.path.abspath(__file__))
DBC_PATH = os.path.join(REPO_DIR, "data", "humanoid.dbc")

# Front-view schematic layout: joint name -> (x, y) in 0..1 window coordinates.
LAYOUT = {
    "aahead_yaw_joint":          (0.50, 0.06),
    "aahead_pitch_joint":        (0.50, 0.11),
    "waist_yaw_joint":           (0.50, 0.34),
    "left_shoulder_pitch_joint": (0.37, 0.22),
    "left_shoulder_roll_joint":  (0.31, 0.25),
    "left_elbow_pitch_joint":    (0.26, 0.37),
    "left_elbow_yaw_joint":      (0.22, 0.46),
    "right_shoulder_pitch_joint":(0.63, 0.22),
    "right_shoulder_roll_joint": (0.69, 0.25),
    "right_elbow_pitch_joint":   (0.74, 0.37),
    "right_elbow_yaw_joint":     (0.78, 0.46),
    "left_hip_pitch_joint":      (0.42, 0.50),
    "left_hip_roll_joint":       (0.36, 0.54),
    "left_hip_yaw_joint":        (0.47, 0.57),
    "left_knee_pitch_joint":     (0.42, 0.70),
    "left_ankle_pitch_joint":    (0.42, 0.86),
    "left_ankle_roll_joint":     (0.36, 0.90),
    "right_hip_pitch_joint":     (0.58, 0.50),
    "right_hip_roll_joint":      (0.64, 0.54),
    "right_hip_yaw_joint":       (0.53, 0.57),
    "right_knee_pitch_joint":    (0.58, 0.70),
    "right_ankle_pitch_joint":   (0.58, 0.86),
    "right_ankle_roll_joint":    (0.64, 0.90),
}
# Bone chains, for drawing a skeleton between the dots.
CHAINS = [
    ["aahead_yaw_joint", "aahead_pitch_joint", "waist_yaw_joint"],
    ["waist_yaw_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
     "left_elbow_pitch_joint", "left_elbow_yaw_joint"],
    ["waist_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
     "right_elbow_pitch_joint", "right_elbow_yaw_joint"],
    ["waist_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
     "left_knee_pitch_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint"],
    ["waist_yaw_joint", "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
     "right_knee_pitch_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint"],
]

KP = 60.0
KD = 2.0
STEP = 0.05  # rad per arrow press


class Controller:
    """Holds the per-joint command state and streams it onto the bus. UI-independent (testable)."""

    def __init__(self, bus=None, dbc_path=DBC_PATH, kp=KP, kd=KD):
        self.db = cantools.database.load_file(dbc_path)
        self.joints = list(JOINTS)
        self.by_name = {j.name: j for j in self.joints}
        self.targets = {j.name: 0.0 for j in self.joints}
        self.kp, self.kd = kp, kd
        self.selected = self.joints[0].name
        self.bus = bus or open_bus()

    def select(self, name):
        if name in self.by_name:
            self.selected = name

    def cycle(self, delta):
        names = [j.name for j in self.joints]
        self.selected = names[(names.index(self.selected) + delta) % len(names)]

    def nudge(self, delta):
        j = self.by_name[self.selected]
        pmax = j.limits[0]
        self.targets[self.selected] = max(-pmax, min(pmax, self.targets[self.selected] + delta))

    def reset_selected(self):
        self.targets[self.selected] = 0.0

    def send_all(self):
        """One <joint>_MIT_CMD per joint, each holding its reference. The operator's bus traffic."""
        for j in self.joints:
            n = j.name
            msg = self.db.get_message_by_name(f"{n}_MIT_CMD")
            data = msg.encode({f"{n}_MIT_P_DES": self.targets[n], f"{n}_MIT_V_DES": 0.0,
                               f"{n}_MIT_KP": self.kp, f"{n}_MIT_KD": self.kd, f"{n}_MIT_T_FF": 0.0})
            self.bus.send(can.Message(arbitration_id=msg.frame_id, data=data, is_extended_id=False))


def run_gui(ui_rate=60.0, tx_rate=3.0):
    import pygame

    W, H = 540, 760
    pygame.init()
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("Humanoid CAN operator")
    font = pygame.font.SysFont("menlo,consolas,monospace", 14)
    big = pygame.font.SysFont("menlo,consolas,monospace", 18, bold=True)
    clock = pygame.time.Clock()

    ctrl = Controller()
    # UI runs fast for responsiveness, but we TRANSMIT MIT commands only at tx_rate (per joint),
    # like yes-carla-can's ~10 Hz control traffic — so the bus isn't saturated by the operator
    # and a DoS flood can actually starve it. tx_rate<=0 means "send every frame" (old behavior).
    tx_period = 1.0 / tx_rate if tx_rate > 0 else 0.0
    next_tx = 0.0
    print(f"[operator] bus={ctrl.bus.channel_info}  {len(ctrl.joints)} joints  "
          f"UI {ui_rate:.0f}Hz  MIT cmd TX {tx_rate:.1f}Hz/joint")

    def px(name):
        nx, ny = LAYOUT[name]
        return int(nx * W), int(80 + ny * (H - 140))

    def nearest(pos):
        best, bestd = None, 1e9
        for j in ctrl.joints:
            x, y = px(j.name)
            d = (x - pos[0]) ** 2 + (y - pos[1]) ** 2
            if d < bestd:
                best, bestd = j.name, d
        return best if bestd <= 24 ** 2 else None

    running = True
    while running:
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                running = False
            elif e.type == pygame.MOUSEBUTTONDOWN:
                hit = nearest(e.pos)
                if hit:
                    ctrl.select(hit)
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_UP:
                    ctrl.nudge(+STEP)
                elif e.key == pygame.K_DOWN:
                    ctrl.nudge(-STEP)
                elif e.key == pygame.K_RIGHT:
                    ctrl.cycle(+1)
                elif e.key == pygame.K_LEFT:
                    ctrl.cycle(-1)
                elif e.key == pygame.K_r:
                    ctrl.reset_selected()
                elif e.key == pygame.K_ESCAPE:
                    running = False

        now = time.perf_counter()
        if now >= next_tx:
            ctrl.send_all()
            next_tx = now + tx_period

        screen.fill((18, 20, 26))
        for chain in CHAINS:
            pts = [px(n) for n in chain]
            pygame.draw.lines(screen, (60, 66, 78), False, pts, 3)
        for j in ctrl.joints:
            x, y = px(j.name)
            sel = j.name == ctrl.selected
            tgt = ctrl.targets[j.name]
            color = (240, 200, 60) if sel else ((90, 170, 250) if abs(tgt) > 1e-6 else (120, 128, 140))
            pygame.draw.circle(screen, color, (x, y), 9 if sel else 6)
            if sel:
                pygame.draw.circle(screen, (240, 200, 60), (x, y), 14, 2)

        sel = ctrl.selected
        pmax = ctrl.by_name[sel].limits[0]
        lines = [
            f"selected: {sel}",
            f"reference p_des = {ctrl.targets[sel]:+.2f} rad   (limit +/-{pmax:.1f})",
            "click joint = select   UP/DOWN = reference   LEFT/RIGHT = switch joint   R = reset",
        ]
        screen.blit(big.render(lines[0], True, (240, 200, 60)), (16, 16))
        screen.blit(font.render(lines[1], True, (220, 224, 230)), (16, 42))
        screen.blit(font.render(lines[2], True, (150, 156, 166)), (16, H - 24))
        pygame.display.flip()
        clock.tick(ui_rate)

    ctrl.bus.shutdown()
    pygame.quit()


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Humanoid CAN operator GUI")
    ap.add_argument("--tx-rate", type=float, default=3.0,
                    help="MIT command transmit rate per joint, Hz (default 3, CARLA-style; 0 = every frame)")
    ap.add_argument("--ui-rate", type=float, default=60.0, help="UI refresh rate, Hz")
    args = ap.parse_args()
    run_gui(ui_rate=args.ui_rate, tx_rate=args.tx_rate)
