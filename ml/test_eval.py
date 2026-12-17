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
  world_scale: 0.037037037
  jitter:
    sampler_type: uniform
    sampler_parameters: {min_value: 0, max_value: 1}
"""

with tempfile.TemporaryDirectory() as d:
    run = Path(d) / "run"
    (run / "Throw").mkdir(parents=True)
    onnx = run / "Throw" / "Throw-10.onnx"
    try: ev.run_params(onnx); raise AssertionError("a policy without its run's config must refuse (a yield used to lose it)")
    except SystemExit: pass
    (run / "configuration.yaml").write_text(CONFIG)
    got = ev.run_params(onnx)
    assert got == {"pose_relative": 1.0, "gravity_scale": 27.0, "froude": 1.0, "world_scale": 0.037037037}, got   # world_scale reaches the player like any parameter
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
    hit = LINE.replace("hit 0", "hit 1")
    direct = hit.replace("target 5", "target 4") + " energy 0.0140 shaping 0.0000 drop 0.0000 centred 0.8000"
    log.write_text(LINE + "\n" + hit + " centred 0.0000\n" + direct + "\n")
    rows = ev.parse_log(log)
    summary = ev.summarize(rows)
    assert summary["hits"] == 2 and summary["episodes"] == 3 and summary["hit_rate"] == 2 / 3
    assert summary["hit_centred"] == summary["bands"]["30"]["hit_centred"] == 0.4
    assert summary["targets"]["5"]["hit_rate"] == 0.5 and summary["targets"]["5"]["hit_centred"] == 0.0
    assert summary["targets"]["4"]["hit_centred"] == 0.8
    assert "hit_centred" not in ev.summarize([old])
    assert "hit_centred" not in ev.summarize([dict(old, hit=1), *rows])

# real_size.yaml is gravity_energy.yaml in a scene at real size: 1/27 m per arm unit and real gravity (the arm 0.77 m), nothing else changed.
import yaml
cfg = Path(__file__).parent / "config"
base, real = (yaml.safe_load((cfg / f"{n}.yaml").read_text()) for n in ("gravity_energy", "real_size"))
be, re_ = base["environment_parameters"], real["environment_parameters"]
assert be["gravity_scale"] == 27.0 and "world_scale" not in be
assert abs(re_["world_scale"] - 1 / 27) < 1e-8 and re_["gravity_scale"] == 1.0 and re_["froude"] == 1.0, re_
assert abs(re_["gravity_scale"] / re_["world_scale"] - be["gravity_scale"]) < 1e-5, "gravity in arm units must stay 27 (9.81 m/s^2 at 1/27 m per unit)"
assert {k: v for k, v in re_.items() if k not in ("world_scale", "gravity_scale")} == {k: v for k, v in be.items() if k != "gravity_scale"}
assert {k: v for k, v in real.items() if k != "environment_parameters"} == {k: v for k, v in base.items() if k != "environment_parameters"}
# far_g05.yaml: far_wide's scene (real size, froude 1) with gravity rising from gravity_scale 0.5 (where far_wide still hits far targets)
# to real (1, which eval.py takes) on a fixed schedule: lessons end at training progress, since far_wide's reward never reaches a reward threshold.
fg = yaml.safe_load((cfg / "far_g05.yaml").read_text())["environment_parameters"]
lessons = fg["gravity_scale"]["curriculum"]
gs = [l["value"] for l in lessons]
assert abs(fg["world_scale"] - 1 / 27) < 1e-8 and fg["froude"] == 1.0 and fg["reach_start"] == 80.0 and fg["gap_scale"] == 25.0
assert gs[0] == 0.5 and gs[-1] == 1.0 and gs == sorted(gs), gs
ps = [l["completion_criteria"]["threshold"] for l in lessons[:-1]]
assert all(l["completion_criteria"]["measure"] == "progress" for l in lessons[:-1]) and ps == sorted(ps) and ps[-1] < 1 and "completion_criteria" not in lessons[-1]
print("ok")
