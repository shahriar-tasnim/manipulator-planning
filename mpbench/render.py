"""Offscreen rendering helpers (MP4 via ffmpeg, PNG stills)."""
from __future__ import annotations

import shutil
import subprocess

import cv2
import mujoco
import numpy as np

TRAIL_RGBA = np.array([1.0, 0.75, 0.1, 1.0], dtype=np.float32)
START_RGBA = np.array([0.2, 0.85, 0.3, 0.9], dtype=np.float32)
GOAL_RGBA = np.array([0.95, 0.25, 0.25, 0.9], dtype=np.float32)


def make_camera(cam: dict) -> mujoco.MjvCamera:
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = cam.get("lookat", (0.4, 0, 0.4))
    c.distance = cam.get("distance", 2.0)
    c.azimuth = cam.get("azimuth", 200)
    c.elevation = cam.get("elevation", -25)
    return c


def _add_sphere(scn, pos, radius, rgba):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([radius, 0, 0]),
                        np.asarray(pos, float), np.eye(3).flatten(), rgba)
    scn.ngeom += 1


def _add_segment(scn, a, b, width, rgba):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                        np.eye(3).flatten(), rgba)
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width,
                         np.asarray(a, float), np.asarray(b, float))
    scn.ngeom += 1


def draw_overlay(scn, trail=None, start=None, goal=None, trail_rgba=TRAIL_RGBA, upto=None):
    """Add the tool-point trail and start/goal markers to an mjvScene."""
    if start is not None:
        _add_sphere(scn, start, 0.02, START_RGBA)
    if goal is not None:
        _add_sphere(scn, goal, 0.02, GOAL_RGBA)
    if trail is not None and len(trail) > 1:
        n = len(trail) if upto is None else max(2, min(upto, len(trail)))
        stride = max(1, n // 400)
        pts = trail[:n:stride]
        if (n - 1) % stride:
            pts = np.vstack([pts, trail[n - 1]])
        for a, b in zip(pts[:-1], pts[1:]):
            _add_segment(scn, a, b, 0.006, trail_rgba)


def put_label(img, lines, org=(10, 10), scale=0.55):
    """Text lines on a translucent dark box in the top-left corner."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    sizes = [cv2.getTextSize(t, font, scale if i == 0 else scale * 0.85, 1)[0] for i, t in enumerate(lines)]
    line_h = int(24 * scale / 0.55)
    w = max(s[0] for s in sizes) + 16
    h = line_h * len(lines) + 10
    x0, y0 = org
    roi = img[y0:y0 + h, x0:x0 + w]
    img[y0:y0 + h, x0:x0 + w] = cv2.addWeighted(roi, 0.35, np.zeros_like(roi), 0.65, 0)
    y = y0 + line_h - 4
    for i, t in enumerate(lines):
        s = scale if i == 0 else scale * 0.85
        cv2.putText(img, t, (x0 + 8, y), font, s, (255, 255, 255), 1, cv2.LINE_AA)
        y += line_h
    return img


class VideoWriter:
    """Pipe RGB frames into ffmpeg (H.264, yuv420p: plays everywhere)."""

    def __init__(self, path, width, height, fps=30, crf=23):
        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg is None:
            import imageio_ffmpeg
            ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
        self.proc = subprocess.Popen(
            [ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{width}x{height}", "-r", str(fps), "-i", "-",
             "-c:v", "libx264", "-preset", "veryfast", "-crf", str(crf),
             "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)],
            stdin=subprocess.PIPE)

    def write(self, frame):
        self.proc.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class ExecutionPlayer:
    """Renders frames of a recorded Execution with the tool-point trail."""

    def __init__(self, scene, execution, renderer, camera, trail_rgba=TRAIL_RGBA):
        self.scene, self.ex, self.r, self.cam = scene, execution, renderer, camera
        self.data = mujoco.MjData(scene.model)
        env = scene.env
        self.start = env.fk(scene.q_start)[0]
        self.goal = env.fk(scene.q_goal)[0]
        self.trail = np.array([env.fk(q[env.qadr])[0] for q in execution.qpos])
        self.trail_rgba = trail_rgba

    @property
    def n_frames(self):
        return len(self.ex.t)

    def frame(self, i):
        i = min(i, self.n_frames - 1)
        self.data.qpos[:] = self.ex.qpos[i]
        mujoco.mj_kinematics(self.scene.model, self.data)
        self.r.update_scene(self.data, self.cam)
        draw_overlay(self.r.scene, self.trail, self.start, self.goal, self.trail_rgba, upto=i + 1)
        return self.r.render().copy()


def still(scene, q, renderer, camera, trail=None):
    d = mujoco.MjData(scene.model)
    d.qpos[:] = scene.env.qpos_default
    d.qpos[scene.env.qadr] = q
    mujoco.mj_kinematics(scene.model, d)
    renderer.update_scene(d, camera)
    env = scene.env
    draw_overlay(renderer.scene, trail, env.fk(scene.q_start)[0], env.fk(scene.q_goal)[0])
    return renderer.render().copy()
