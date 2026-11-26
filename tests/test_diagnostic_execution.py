"""Diagnostics must describe the controller that actually executed."""

import importlib.util
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts import build_submission, replay_offline


def road_image():
    image = np.full((480, 640, 3), (75, 74, 168), np.uint8)
    image[220:, 180:460] = (86, 77, 67)
    return image


def save_pair(frame_dir, token):
    for side in ("left", "right"):
        assert cv2.imwrite(str(frame_dir / f"frame_{token}_{side}.png"), road_image())


def test_replay_records_real_commands(tmp_path):
    frame_dir = tmp_path / "frames"
    frame_dir.mkdir()
    save_pair(frame_dir, "000010_000")
    save_pair(frame_dir, "000010_032")
    output = tmp_path / "replay.jsonl"
    replay_offline.replay_frames(frame_dir, output)
    rows = [json.loads(line) for line in output.read_text().splitlines()]
    assert len(rows) == 2
    assert all(row["mode"] != "exception" for row in rows)
    assert all(row["obs_points"] > 0 and row["speed"] > 0 for row in rows)


def test_replay_resets_perception_between_sessions(tmp_path, monkeypatch):
    frame_dir = tmp_path / "frames"
    frame_dir.mkdir()
    save_pair(frame_dir, "000010_000")
    calls = []
    original = replay_offline.reset_perception_state

    def reset():
        calls.append(True)
        original()

    monkeypatch.setattr(replay_offline, "reset_perception_state", reset)
    first, second = tmp_path / "first.jsonl", tmp_path / "second.jsonl"
    replay_offline.replay_frames(frame_dir, first)
    replay_offline.replay_frames(frame_dir, second)
    assert len(calls) == 2
    assert first.read_bytes() == second.read_bytes()


def test_debug_build_records_each_executed_command(tmp_path):
    output = tmp_path / "debug.jsonl"
    artifact = tmp_path / "controller.py"
    artifact.write_text(build_submission.build_source("with_other_cars", debug_log=str(output)))
    spec = importlib.util.spec_from_file_location("diagnostic_controller", artifact)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    try:
        spec.loader.exec_module(module)
        image = road_image()
        commands = [module.control(image, image, t) for t in (10.0, 10.032)]
        module._DBG_FH.close()
        rows = [json.loads(line) for line in output.read_text().splitlines()]
        assert len(rows) == len(commands)
        for row, (steering, speed) in zip(rows, commands):
            assert row["mode"] != "exception"
            assert row["obs_points"] > 0
            assert row["steering"] == round(steering, 4)
            assert row["speed"] == round(speed, 4)
    finally:
        if hasattr(module, "_DBG_FH") and module._DBG_FH is not None:
            module._DBG_FH.close()
        sys.modules.pop(spec.name, None)
