from pathlib import Path

root = Path(__file__).parent
modes = ("wireframe", "flat_shading", "pv_shading")
images = [(root / (name + ".png")).read_bytes() for name in ("simple", *modes)]
assert len(set(images)) == 4
for name in modes:
    gif = (root / (name + ".gif")).read_bytes()
    assert gif.endswith(b";") and gif.count(b"\x21\xf9\x04") == 120, name
