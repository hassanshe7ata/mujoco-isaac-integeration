"""twin_episode_v1 checker (offline)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
from episode_check import problems  # noqa: E402


def make(tmp_path, **over):
    n = 10
    d = dict(t=np.arange(n) / 30.0, q=np.zeros((n, 7)), fingers=np.full((n, 1), 0.04), seed=np.array(0))
    d.update(over)
    path = tmp_path / "e.npz"
    np.savez(path, **d)
    return path


def test_valid(tmp_path):
    assert problems(make(tmp_path)) == []


def test_bad_shapes_and_stamps(tmp_path):
    assert any("q shape" in p for p in problems(make(tmp_path, q=np.zeros((10, 8)))))
    assert any("increasing" in p for p in problems(make(tmp_path, t=np.zeros(10))))
    assert any("cannot read" in p for p in problems(tmp_path / "none.npz"))


def test_parts_pair(tmp_path):
    assert any("go together" in p for p in problems(make(tmp_path, part_names=np.array(["peg"]))))
