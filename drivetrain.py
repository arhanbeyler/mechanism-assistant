"""
Drive trains: several modules in one power path (motor -> gearbox -> chain -> coupling ...), and the outside size of
a transmission so that alternatives can be compared.

Stages change speed and torque, ends (coupling, clutch, spline, press fit) only carry the torque that reaches them.
The total ratio is n_motor / n_load.  Ratios that the user did not give are split here: a chain or belt takes 2 (or an
equal share if the whole ratio is small), the gear stages share the rest equally.  Every split is reported.
Between the stages T_out = T_in i (losses neglected, so the later stages are on the safe side); a worm set hands
over the output torque of its own efficiency.  Units: mm, N*m, rpm.
"""

import math

FLEX = ("chain_drive", "belt_drive")
GEARS = ("reducer", "spur_gear", "helical_gear", "bevel_gear", "worm_gear", "planetary")
STAGES = GEARS + FLEX
ENDS = ("coupling", "clutch", "spline", "press_fit")
FLEX_SHARE = 2.0


def split_ratios(kinds, given, total=None):
    """Ratio of every stage. given: one ratio or None per stage; total: the whole ratio or None.
    Returns (ratios, note or None); raises ValueError with the reason when they cannot be settled."""
    open_ = [i for i, r in enumerate(given) if not r]
    known = math.prod(r for r in given if r)
    if not open_:
        if total and abs(known / total - 1) > 0.03:
            raise ValueError(f"the stage ratios give {known:.3g} in total, but the speeds ask for {total:.3g}")
        return list(given), None
    if not total:
        raise ValueError("the total ratio, or the motor speed and the speed wanted at the load")
    rest = total / known
    if rest < 1:
        raise ValueError(f"the given stage ratios ({known:.3g}) already exceed the total of {total:.3g}")
    ratios = list(given)
    flex = [i for i in open_ if kinds[i] in FLEX]
    gears = [i for i in open_ if i not in flex]
    equal = rest ** (1 / len(open_))
    for i in flex:
        ratios[i] = min(FLEX_SHARE, equal) if gears else equal
        rest /= ratios[i]
    for i in gears:
        ratios[i] = rest ** (1 / len(gears))
    if len(open_) == 1 and len(given) == 1:
        return ratios, None
    return ratios, (f"Total ratio {total:.3g} split between the stages: "
                    + " × ".join(f"{r:.3g}" for r in ratios) + (" (only the total was given)." if len(open_) > 1 else "."))


def output(result, torque_Nm, rpm):
    """(torque, speed) handed over by a designed stage, with the ratio it really has."""
    kind = result["mechanism_type"]
    if kind == "worm_gear":
        return result["worm"]["T_out"] / 1000, result["worm"]["rpm_out"]
    d = next(result[k] for k in ("reducer2", "reducer", "gear", "helical", "bevel", "planetary", "drive") if result.get(k))
    ratio = d["gear"]["ratio"] if "gear" in d else d["ratio"]
    return torque_Nm * ratio, (rpm / ratio if rpm else None)


def envelope(result):
    """Outside size (length, width, height) in mm of a transmission or coupling, or None when it is not defined here."""
    def pair(d1, d2, centre, depth):
        return centre + (d1 + d2) / 2, max(d1, d2), depth

    if result.get("gear"):
        g = result["gear"]
        return pair(g["d1"] + 2 * g["module"], g["d2"] + 2 * g["module"], g["center_distance"], g["face_width"])
    if result.get("helical"):
        g = result["helical"]
        return pair(g["d1"] + 2 * g["module"], g["d2"] + 2 * g["module"], g["center_distance"], g["face_width"])
    if result.get("planetary"):
        p = result["planetary"]
        return 2 * p["R_out"], 2 * p["R_out"], p["face_width"]
    if result.get("worm"):
        w = result["worm"]
        return w["C"] + (w["dG"] + w["dW"]) / 2 + 2 * w["module"], w["dG"] + 2 * w["module"], w["dW"] + 2 * w["module"]
    if result.get("drive"):
        d = result["drive"]
        if result["mechanism_type"] == "belt_drive":
            return pair(d["d"], d["D"], d["C"], d["width"])
        return pair(d["D1"] + d["p"], d["D2"] + d["p"], d["C"], d["W"] + (d["strands"] - 1) * d["pt"])
    if result.get("coupling"):
        c = result["coupling"]
        return c["D_flange"], c["D_flange"], 2 * c["L_hub"]
    return None
