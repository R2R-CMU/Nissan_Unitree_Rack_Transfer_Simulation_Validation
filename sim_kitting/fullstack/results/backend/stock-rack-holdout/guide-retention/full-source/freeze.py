"""Isolate the matched D02 and D05 support-block comparison from the full original rack."""

import os
import shutil
import tempfile
from pathlib import Path

root = Path.home() / ".local/share/reel-to-real"
base = root / "onboard-frozen-stock-pilot-am"
clone = root / "onboard-frozen-stock-supports-aw"
if clone.exists():
    raise SystemExit(f"Frozen study already present at {clone}")
with tempfile.TemporaryDirectory(dir=root) as temporary:
    staging = Path(temporary) / "source"
    shutil.copytree(
        base,
        staging,
        symlinks=True,
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "backend"),
    )
    source = staging / "sim_kitting/fullstack/compact_job.py"
    text = source.read_text()
    entry = "        return scene(self.stock,seed,arm_body_contact,recipe=self.pocket_part_types)"
    assert text.count(entry) == 1
    replacement = """        import copy
        import xml.etree.ElementTree as ET
        xml = scene(self.stock,seed,arm_body_contact,recipe=self.pocket_part_types)
        root = ET.fromstring(xml)
        cart = root.find(".//body[@name='target_cart']")
        # The D07 family supports the back door. D08 supports the B-pillar.
        templates = {2:8, 5:7}
        for destination in sorted({order["target"] + 1 for order in self.orders} & templates.keys()):
            prefix = f"target_cell{destination:02d}_"
            reference = f"target_cell{templates[destination]:02d}_"
            def geom(name):
                item = cart.find(f"geom[@name='{name}']")
                if item is None or item.get("type") != "box":
                    raise ValueError(f"Missing stock receiver solid {name}")
                return item
            def pos(item):
                return np.fromstring(item.get("pos"),sep=" ")
            offset = pos(geom(prefix+"shelf"))-pos(geom(reference+"shelf"))
            for n in (0, 1):
                cart.remove(geom(prefix+"dunnage"+str(n)))
                name = prefix+"saddle"+str(n)
                assert cart.find(f"geom[@name='{name}']") is None
                block = copy.deepcopy(geom(reference+"saddle"+str(n)))
                block.set("name", name)
                block.set("pos", " ".join(f"{v:.10f}" for v in pos(block)+offset))
                cart.append(block)
        return ET.tostring(root,encoding="unicode")"""
    source.write_text(text.replace(entry, replacement))
    (source.parent / "results/onboard-audit.json").unlink()
    os.rename(staging, clone)
print(clone)
