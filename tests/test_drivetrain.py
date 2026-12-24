"""Drive trains (several stages in one power path), comparisons, and requirements that no module field can take."""

import pytest

import drivetrain
import llm_extract
import pipeline


def test_split_ratios():
    r, note = drivetrain.split_ratios(["reducer", "chain_drive"], [None, None], 1400 / 60)
    assert r[1] == 2 and r[0] * r[1] == pytest.approx(1400 / 60) and "split" in note
    assert drivetrain.split_ratios(["reducer", "belt_drive"], [None, 2.5], 10)[0] == [4, 2.5]
    r, _ = drivetrain.split_ratios(["spur_gear", "helical_gear"], [None, None], 9)
    assert r == [pytest.approx(3), pytest.approx(3)]
    assert drivetrain.split_ratios(["reducer"], [4]) == ([4], None)


@pytest.mark.parametrize("given, total, says", [([None, None], None, "total ratio"), ([4, 2], 10, "in total"),
                                                ([8, None], 4, "exceed")])
def test_split_ratios_refuses(given, total, says):
    with pytest.raises(ValueError, match=says):
        drivetrain.split_ratios(["reducer", "chain_drive"], given, total)


def test_envelope_of_a_gear_pair():
    r = pipeline.design_from_params(kind="spur_gear", gear_ratio=3, torque_Nm=2)
    g = r["gear"]                                                # tip circles: m (z + 2)
    L, W, H = drivetrain.envelope(r)
    assert W == pytest.approx(g["module"] * (g["z2"] + 2)) and H == g["face_width"]
    assert L == pytest.approx(g["center_distance"] + g["module"] * (g["z1"] + g["z2"] + 4) / 2)


@pytest.fixture
def llm(monkeypatch):
    """Replaces the LLM: route, system and per-module answers given by the test."""
    def use(route, system=None, **specs):
        monkeypatch.setattr(llm_extract, "route", lambda t: route)
        monkeypatch.setattr(llm_extract, "extract_system", lambda t: system)
        monkeypatch.setattr(pipeline, "extract_spec",
                            lambda t, kind=None: dict(llm_extract.ALL_FIELDS, mechanism_type=kind, **specs.get(kind, {})))
    return use


SYS = {"power_kW": 0.75, "torque_Nm": None, "speed_rpm": 1400, "output_speed_rpm": 60, "total_ratio": None,
       "stages": [{"kind": "reducer", "gear_ratio": None}, {"kind": "chain_drive", "gear_ratio": None}]}


def test_drive_train_hands_on_torque_and_speed(llm):
    llm({"kind": "reducer", "also": ["chain_drive"], "compare": False}, SYS)
    r = pipeline.design_from_text("0.75 kW 1400 rpm motor, drum at 60 rpm, gearbox and chain")
    assert r["status"] == "ok" and [p["kind"] for p in r["parts"]] == ["reducer", "chain_drive"]
    red, ch = r["parts"]
    assert red["torque_in"] == pytest.approx(9550 * 0.75 / 1400)
    assert ch["rpm_in"] == pytest.approx(1400 / red["reducer2"]["ratio"])
    assert ch["torque_in"] * ch["rpm_in"] == pytest.approx(red["torque_in"] * 1400)     # power is conserved
    out = ch["drive"]["rpm_out"]
    assert out == pytest.approx(60, rel=0.05) and r["checks"][0]["ok"] and "unused" not in r
    assert r["fusion"]["factors"] == [1.0, pytest.approx(ch["rpm_in"] / 1400)]


def test_drive_train_names_the_stage_that_fails(llm):
    system = dict(SYS, stages=[{"kind": "spur_gear", "gear_ratio": 4}, {"kind": "coupling", "gear_ratio": None}],
                  power_kW=500, output_speed_rpm=None)
    llm({"kind": "spur_gear", "also": ["coupling"], "compare": False}, system)
    r = pipeline.design_from_text("500 kW 1400 rpm, 1:4 gears and a coupling")
    assert r["status"] == "failed" and "Stage 1 (spur gear pair" in r["message"] and "fusion" not in r


def test_comparison_ranks_passing_and_smaller_first(llm):
    gear = {"gear_ratio": 3, "torque_Nm": 20, "speed_rpm": 300}
    llm({"kind": "chain_drive", "also": ["helical_gear"], "compare": True}, chain_drive=gear, helical_gear=gear)
    r = pipeline.design_from_text("which is better for 20 N·m at 1:3 and 300 rpm, a chain or helical gears?")
    assert r["status"] == "compared" and [p["kind"] for p in r["parts"]] == ["helical_gear", "chain_drive"]
    assert "helical gear pair is the more compact" in r["message"] and "fusion" not in r


def test_a_requirement_without_a_field_is_reported(llm):
    llm({"kind": "spur_gear", "also": [], "compare": False}, spur_gear={"gear_ratio": 3, "torque_Nm": 2})
    r = pipeline.design_from_text("1:3 dişli çifti 2 N·m, ama en fazla 60 mm genişliğinde bir yere sığsın")
    assert r["status"] == "ok" and r["unused"] == ["60 mm"] and not r["checks"][0]["ok"]
    assert r["message"].startswith("NOT taken into account") and "All checks passed" not in r["message"]
    assert "148 × 112 × 16 mm" in r["message"]


@pytest.mark.parametrize("text, spec, unused", [
    ("two-stage gearbox, 1:20, 0.75 kW motor at 1400 rpm", {"gear_ratio": 20, "power_kW": 0.75, "speed_rpm": 1400}, []),
    ("V kayış, 1400 devir, fan devri 560", {"speed_rpm": 1400, "gear_ratio": 2.5}, []),
    ("DIN 5480 evolvent kamalı mil, 400 Nm", {"torque_Nm": 400}, []),
    ("(0,0), (40,10)", {"path_points": [[0, 0], [40, 10]]}, []),
    ("iki 20 mm sac, 10.9 cıvata", {"grip_mm": 40, "bolt_class": "10.9"}, []),
    ("5 kg, 4 cm", {"max_load_N": 49.05, "crank_length_mm": 40}, []),
    ("1:4 gearbox that lasts 20000 hours", {"gear_ratio": 4}, ["20000 hours"]),
    ("M8 cıvata, 10 kN, 25 mm", {"force_N": 10000, "grip_mm": 25}, ["M8 cıvata"]),
    ("gear 1:3, weight under 0,5 kg", {"gear_ratio": 3}, ["0,5 kg"]),
])
def test_unused_numbers(text, spec, unused):
    assert pipeline.unused_numbers(text, spec) == unused


def test_ratio_from_the_two_speeds():
    r = pipeline.design_from_spec({"mechanism_type": "reducer", "power_kW": 0.75, "speed_rpm": 1400, "output_speed_rpm": 350})
    assert r["status"] == "ok" and r["spec"]["gear_ratio"] == 4 and "Ratio from the speeds" in r["message"]


def test_lid_gives_the_spring_moment():
    lid = {"mechanism_type": "torsion_spring", "spring_angle_deg": 90, "lid_mass_kg": 0.5}
    r = pipeline.design_from_spec(lid)
    assert r["status"] == "missing" and "how long the lid is" in r["message"]
    r = pipeline.design_from_spec(dict(lid, lid_length_mm=200))
    assert r["target"]["M"] == pytest.approx(0.5 * 9.81 * 100) and "Moment from the lid" in r["notes"][0]


def test_a_belt_ratio_is_divided_by_the_code():
    r = pipeline.design_from_spec({"mechanism_type": "belt_drive", "power_kW": 7.5, "speed_rpm": 1460, "output_speed_rpm": 730})
    assert r["status"] == "ok" and r["spec"]["gear_ratio"] == 2 and r["drive"]["rpm_out"] == pytest.approx(730, rel=0.03)
