"""Walks through the assembly order: every part must reach its place and every screw must take its 2.0 mm hex key."""
import pytest

from rc_cad import assembly as asm, car, front_corner as fc, params as p, suspension as sus

TOUCH = .05


def bounds(s):
    b = s.val().BoundingBox()
    return b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax


def hits(shape, fitted, skip=()):
    """name -> overlap volume with the parts already in place."""
    a, out = bounds(shape), {}
    for n, (s, b) in fitted.items():
        if n in skip or any(a[i] > b[i + 3] or b[i] > a[i + 3] for i in range(3)):
            continue
        v = sum(q.Volume() for q in shape.intersect(s).solids().vals())
        if v > TOUCH:
            out[n] = round(v, 2)
    return out


def walk(steps, items):
    """Problems met on the way, and the names in the order they were fitted."""
    units, problems, order = {}, [], []
    for st in steps:
        fitted = units.setdefault(st.unit, {})
        names = [m for n in st.parts for m in (units.pop(n) if n in units else [n])]
        moving = {n: items[n] for n in names}
        if isinstance(st.path, list):
            partner, bend = st.snap or (None, 0)
            for i, pose in enumerate(st.path):
                skip = (partner,) if st.snap and i < len(asm.REACH) and asm.REACH[i] <= bend else ()
                for n, s in moving.items():
                    if bad := hits(pose(s), fitted, skip):
                        problems.append(f"{st.title}: {n} on its way, position {i}: {bad}")
        fitted |= {n: (s, bounds(s)) for n, s in moving.items()}
        for n in st.screws:
            entry, key = asm.screw_tools(n, items[n])
            for what, s in (("screw", entry), ("key", key)):
                if bad := hits(s, fitted):
                    problems.append(f"{st.title}: no path for the {what} of {n}: {bad}")
        fitted |= {n: (items[n], bounds(items[n])) for n in st.screws}
        order += [*(n for n in st.parts if n in items), *st.screws]
    return problems, order, units


def test_front_axle_goes_together_in_this_order():
    items = asm.front_axle_items()
    problems, order, units = walk(asm.front_axle_steps(), items)
    assert not problems, problems
    assert set(units) == {"axle"}, "a front unit was built but never fitted"
    assert sorted(order) == sorted(n for n in items if n != "screw_M3x12_lock")


def test_rear_axle_goes_together_in_this_order():
    items = asm.rear_axle_items()
    problems, order, units = walk(asm.rear_axle_steps(), items)
    assert not problems, problems
    assert set(units) == {"axle"}, "a rear unit was built but never fitted"
    assert sorted(order) == sorted(n for n in items if n != "screw_M3x12_lock")


def test_body_goes_together_in_this_order():
    items = asm.body_items()
    problems, order, units = walk(asm.body_steps(), items)
    assert not problems, problems
    assert set(units) == {"axle"}
    assert sorted(order) == sorted(items)


def _moved(steps, title, before):
    """The same steps with one group moved in front of another."""
    group = [s for s in steps if s.title == title]
    rest = [s for s in steps if s.title != title]
    i = next(i for i, s in enumerate(rest) if s.title == before)
    return rest[:i] + group + rest[i:]


@pytest.mark.parametrize("title, before, blocked", [
    ("Front upper arms and deck", "Inner tie-rod screws", "tie_inner"),
    ("Front lower arms and skid", "Front bumper", "bumper"),
])
def test_the_walk_finds_the_known_wrong_orders(title, before, blocked):
    problems, _, _ = walk(_moved(asm.front_axle_steps(), title, before), asm.front_axle_items())
    assert any(blocked in x for x in problems)


def test_kingpins_cannot_go_in_after_the_wheel():
    items = asm.front_axle_items()
    fitted = {n: (items[n], bounds(items[n])) for n in ("left/front_rim", "left/tire")}
    entry, _ = asm.screw_tools("screw_M3x12_", items["left/screw_M3x12_kingpin0"])
    assert hits(entry, fitted)


# --- Service on the finished car ------------------------------------------------------

def test_gearbox_cover_comes_off_without_removing_wheels_or_tub():
    """Undo the 4 cover screws + layshaft bolt: cover slides +8.5 mm in +Y and lifts straight out (+Z)
    with both rear wheels, both trailing arms, both shocks, rear_module, rear_shock_deck and tub still fitted.
    """
    items = {n: s for n, _, s in car.build(0.0, 0.0, 0.0, shell=False, detail=False)}
    removed = {
        "rear/rear_gearbox_cover",
        "rear/screw_M3x30_layshaft",
        "rear/screw_M3x12_cover0",
        "rear/screw_M3x12_cover1",
        "rear/screw_M3x12_cover2",
        "rear/screw_M3x12_cover3",
    }
    fitted = {n: (s, bounds(s)) for n, s in items.items() if n not in removed}
    cover = items["rear/rear_gearbox_cover"]
    for dy, dz in asm.COVER_SERVICE_PATH:
        assert not hits(cover.translate((0.0, dy, dz)), fitted), (dy, dz)


@pytest.mark.parametrize("rack", [0, p.RACK_TRAVEL, -p.RACK_TRAVEL])
def test_kingpins_can_be_tightened_with_the_wheel_on(rack):
    """Through the radial key hole in front_rim and tire; turn the wheel by half a turn for the lower one."""
    parts = {n: s for n, _, s in sus.front_axle(0.0, rack) if n.startswith("left/")}
    pose = sus.solve_pose(0.0, rack)
    for i, turn in ((0, 0), (1, 180)):
        for n in ("front_rim", "tire"):
            parts[f"left/{n}"] = sus.place_corner(fc.turn(fc.PRINTED[n](), turn), pose)
        screw = dict(car.front_screws(0.0, rack))[f"left/screw_M3x12_kingpin{i}"]
        _, key = asm.screw_tools("screw_M3x12_", screw)
        assert not hits(key, {n: (s, bounds(s)) for n, s in parts.items()}), i


@pytest.mark.parametrize("bump", [-p.TRAVEL_DROOP, 0])
def test_inner_tie_rod_screws_can_be_tightened_with_the_deck_on(bump):
    """Steer until the inner tie-rod screw lies directly under the service slot in the upper arm."""
    fitted = {n: s for n, _, s in sus.front_axle(bump, asm.SERVICE_RACK)}
    fitted |= {
        n: s for n, s in asm.front_axle_items().items()
        if n in ("front_module", "front_shock_deck", "servo_lid", "bumper")
    }
    screw = dict(car.front_screws(bump, asm.SERVICE_RACK))["left/screw_M3x12_tie_inner"]
    _, key = asm.screw_tools("screw_M3x12_", screw)
    assert not hits(key, {n: (s, bounds(s)) for n, s in fitted.items()})


# Screws covered by another part on the finished car, and what has to come off first. Everything else must take a 60 mm key.
COVERED = {
    "screw_M3x12_spindle": "front_hub_cap",
    "screw_M3x12_kingpin0": "key hole in front_rim/tire",
    "screw_M3x12_kingpin1": "key hole in front_rim/tire",
    "screw_M3x12_tie_inner": "key slot in upper_arm at SERVICE_RACK",
    "screw_M3x12_tie_outer": "front wheel",
    "front/screw_M3x12_deck0": "servo_lid",
    "front/screw_M3x12_deck1": "servo_lid",
    "rear/screw_M3x30_layshaft": "left rear shock (1 upper screw) or short leg of L-key",
    "rear/left/screw_M3x20_pivot": "left rear wheel (1 center screw)",
    "rear/right/screw_M3x20_pivot": "right rear wheel (1 center screw)",
    "rear/left/screw_M3x20_shock_lower": "left rear wheel (1 center screw)",
    "rear/right/screw_M3x20_shock_lower": "right rear wheel (1 center screw)",
}


def test_other_screws_take_a_key_on_the_finished_car():
    items = asm.body_items()
    fitted = {n: (s, bounds(s)) for n, s in items.items() if n != "shell"}
    bad = {}
    for n, s in items.items():
        if "screw" in n and car.base(n) not in COVERED and n not in COVERED:
            _, key = asm.screw_tools(n, s)
            if h := hits(key, fitted):
                bad[n] = h
    assert not bad, bad
