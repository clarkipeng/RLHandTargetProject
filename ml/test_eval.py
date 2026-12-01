"""eval.run_params gives the player the run's own environment parameters: constants, and each curriculum's last lesson.
Run: uv run python test_eval.py"""
import tempfile
from pathlib import Path
import eval as ev

CONFIG = """
environment_parameters:
  pose_relative:
    curriculum:
    - value: {sampler_type: constant, sampler_parameters: {seed: 1, value: 1.0}}
      name: pose_relative
      completion_criteria: null
  gravity_scale:
    curriculum:
    - value: {sampler_type: constant, sampler_parameters: {seed: 2, value: 1.5}}
      name: g1.5
    - value: {sampler_type: constant, sampler_parameters: {seed: 3, value: 27.0}}
      name: g27
  froude: 1.0
  jitter:
    sampler_type: uniform
    sampler_parameters: {min_value: 0, max_value: 1}
"""

with tempfile.TemporaryDirectory() as d:
    run = Path(d) / "run"
    (run / "Throw").mkdir(parents=True)
    onnx = run / "Throw" / "Throw-10.onnx"
    assert ev.run_params(onnx) == {}, "no config: no parameters"
    (run / "configuration.yaml").write_text(CONFIG)
    got = ev.run_params(onnx)
    assert got == {"pose_relative": 1.0, "gravity_scale": 27.0, "froude": 1.0}, got
    (run / "configuration.yaml").write_text("")   # a resume interrupted mid-write leaves it empty
    try: ev.run_params(onnx); raise AssertionError("empty config must refuse, not fall back to defaults")
    except SystemExit: pass
print("ok")
