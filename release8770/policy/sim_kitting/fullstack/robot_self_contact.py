"""Enable physical contact on nonadjacent arm and torso collision envelopes."""


def enable_arm_body_contacts(root):
    trunk = {"torso_link", "pelvis"}
    for side in ("left", "right"):
        trunk.update(
            side + "_" + joint + "_link" for joint in ("hip_roll", "hip_yaw", "knee")
        )
    for body in root.find("worldbody").iter("body"):
        name = body.get("name", "")
        side = next((s for s in ("left", "right") if name.startswith(s + "_")), None)
        limb = side and (
            name.startswith((side + "_hand_", side + "_wrist_"))
            or name == side + "_elbow_link"
        )
        if name not in trunk and not limb:
            continue
        for geom in body.findall("geom"):
            c = int(geom.get("contype", "1"))
            if not c:
                continue
            a = int(geom.get("conaffinity", "1"))
            if name in trunk:
                c |= 32
            else:
                # Original robot/fixture/part contact masks stay active. Add only
                # nonadjacent trunk and opposite-arm contacts; fingers can close.
                c |= 64 if side == "left" else 128
                a |= 32 | (128 if side == "left" else 64)
            geom.set("contype", str(c))
            geom.set("conaffinity", str(a))
