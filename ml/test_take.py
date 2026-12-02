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
print("ok")
