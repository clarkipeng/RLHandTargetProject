"""eval.run_params gives the player the run's own environment parameters: constants, and each curriculum's last lesson.
eval.parse_log reads a real player line with and without the energy field that ThrowAgent.cs appends.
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
    assert ev.run_params(onnx) == {}, "a policy outside a run: no parameters"
    (run / "run_logs").mkdir()
    try: ev.run_params(onnx); raise AssertionError("a run without its config must refuse (a yield used to lose it)")
    except SystemExit: pass
    (run / "configuration.yaml").write_text(CONFIG)
    got = ev.run_params(onnx)
    assert got == {"pose_relative": 1.0, "gravity_scale": 27.0, "froude": 1.0}, got
    (run / "configuration.yaml").write_text("")   # a resume interrupted mid-write leaves it empty
    try: ev.run_params(onnx); raise AssertionError("empty config must refuse, not fall back to defaults")
    except SystemExit: pass
LINE = ("[eval] target 5 hit 0 grasp 1 lift 1 throw 1 gap 28.00 dist 30.0 thrown 12.42 vrel 42.59 backswing 0.0 windup 0.150 "
        "share -0.004,0.778,0.663,-0.437 speed 584,781,1718,2957 accel 17598,16280,67169,115255 torque 13500,6750,2700,1934 "
        "pkc 1,1,1,1 pkp 1,1,1,1 pkt -27,-9,-10,-81 over 0,0,9,20 fwd 77.3 sspeed 542,774,1725,3400 wspeed 584,781,1718,1919 gov 0,0,0,0")
with tempfile.TemporaryDirectory() as d:
    log = Path(d) / "player.log"
    log.write_text(LINE + "\n" + LINE + " energy 0.0123\n")
    old, new = ev.parse_log(log)
    assert "energy" not in old and old["gov"] == [0, 0, 0, 0], old
    assert new["energy"] == 0.0123 and new["gov"] == [0, 0, 0, 0], new
    assert ev.summarize([new])["energy"] == 0.0123
print("ok")
