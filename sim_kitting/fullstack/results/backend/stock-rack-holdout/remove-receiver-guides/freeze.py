"""Create the single-slot guide-removal variant from the untouched AM rack."""
import os
import shutil
import tempfile
from pathlib import Path

root = Path.home() / ".local/share/reel-to-real"
original = root / "onboard-frozen-stock-pilot-am"
clone = root / "onboard-frozen-no-rails-av"
if not clone.exists():
    with tempfile.TemporaryDirectory(dir=root) as temp:
        staging = Path(temp) / "tree"
        shutil.copytree(original, staging, symlinks=True,
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "backend"))
        src = staging / "sim_kitting/fullstack/compact_job.py"
        old = "        return scene(self.stock,seed,arm_body_contact,recipe=self.pocket_part_types)"
        new = '''        xml = scene(self.stock,seed,arm_body_contact,recipe=self.pocket_part_types)
        # A removable insert is omitted only in the commissioned test pocket.
        # The floor, rear wall, steel dividers and family supports stay in place.
        import xml.etree.ElementTree as ET
        root = ET.fromstring(xml)
        cart = root.find(".//body[@name='target_cart']")
        for slot in sorted({order["target"] for order in self.orders} & {1, 2, 4}):
            for strip in (0, 1):
                name = f"target_cell{slot+1:02d}_dunnage{strip}"
                geom = cart.find(f"geom[@name='{name}']")
                if geom is None or geom.get("type") != "box":
                    raise ValueError(f"Original guide missing: {name}")
                cart.remove(geom)
        return ET.tostring(root,encoding="unicode")'''
        content = src.read_text()
        assert content.count(old) == 1
        src.write_text(content.replace(old,new))
        (src.parent / "results/onboard-audit.json").unlink()
        os.rename(staging, clone)
print(clone)
