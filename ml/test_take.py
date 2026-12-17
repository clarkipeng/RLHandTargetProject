"""take.load reads both take versions: 1 (no gravity, recorded at 9.81) and 2 (gravity after the policy name).
stray_hits tells a hit from a graze.
Run: uv run python test_take.py"""
import struct, tempfile, os
import take


def header(version, gravity=None):
    b = bytes([8]) + b"SHOWTAKE" + struct.pack("<ifi", version, 1 / 240, 0) + bytes([1]) + b"p"
    if gravity is not None: b += struct.pack("<f", gravity)
    return b + struct.pack("<iii", 0, 0, 0)   # no episodes, no hits, no actors


def load(b):
    with tempfile.NamedTemporaryFile(suffix=".take", delete=False) as f: f.write(b)
    try: return take.load(f.name)
    finally: os.unlink(f.name)


assert load(header(1))["gravity"] == 9.81
assert abs(load(header(2, 264.87))["gravity"] - 264.87) < 1e-3
assert load(header(2, 264.87))["policy"] == "p"

# A hit ends its episode: hits on an episode's last step are real, one mid-episode is a graze (the old recorder's flags).
t = {"episodes": [0, 100, 200], "steps": 300}
assert take.stray_hits({**t, "hits": [99, 299]}) == []
assert take.stray_hits({**t, "hits": [99, 150, 372 - 100]}) == [150, 272]
assert take.completed_episodes({**t, "hits": [99]}) == 2
assert take.completed_episodes({**t, "hits": [99, 299]}) == 3
assert take.completed_episodes({"episodes": [0], "hits": []}) == 0


def fall_take(header_gravity, g=264.87, n=60):
    """A v2 take with one ball in free fall at g, its header saying header_gravity."""
    dt = 1 / 240
    y = [100 - 0.5 * g * (k * dt) ** 2 for k in range(n)]
    b = bytes([8]) + b"SHOWTAKE" + struct.pack("<ifi", 2, dt, n) + bytes([1]) + b"p" + struct.pack("<f", header_gravity)
    b += struct.pack("<iii", 0, 0, 1)
    b += struct.pack("<i", 1) + bytes([1]) + struct.pack("<i", 1) + bytes([0]) + struct.pack("<iiBi", 0, -1, 0, n)
    for v in y: b += struct.pack("<10f", 0, v, 0, 0, 0, 0, 1, 1, 1, 1)
    return load(b)


take.check_gravity(fall_take(264.87))   # honest header passes
try: take.check_gravity(fall_take(9.81))   # the recorder read gravity before the agents set it
except ValueError: pass
else: raise AssertionError("a take whose balls fall at 264.87 but whose header says 9.81 passed")
try: take.check_gravity(fall_take(264.87, n=10))   # too short to measure: refuse, never pass unchecked
except ValueError: pass
else: raise AssertionError("a take with too few free-fall samples passed its gravity check unchecked")
print("ok")
