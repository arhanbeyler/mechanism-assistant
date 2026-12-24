"""
LLM evaluation set: run it whenever a prompt changes, so that fixing one case does not break another
(example: fixing "45° cevirince" once broke "30 mm krank, 60° salinim").
The sentences are mostly Turkish (the user's language) plus a few English ones (the panel examples).

Usage (in the project folder, with Ollama running):  python -u tools/llm_eval.py
The LLM output and the code safety nets (pipeline.input_turn_backstop, force_backstop, output_torque_backstop) are tested together.
"""

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import llm_extract  # noqa: E402
from pipeline import spec_from_text, unused_numbers  # noqa: E402

# (sentence, expected fields)
CASES = [
    ("30 mm krank, 60° salınım", dict(mechanism_type="crank_rocker", crank_length_mm=30, output_swing_deg=60)),
    ("30 mm krank, 60 derece salınım", dict(mechanism_type="crank_rocker", crank_length_mm=30, output_swing_deg=60)),
    ("4 cm krank, 50°, hızlı dönüşlü", dict(mechanism_type="crank_rocker", crank_length_mm=40, quick_return=True)),
    ("30 mm krank tam tur dönsün, kol 60 derece sallansın", dict(mechanism_type="crank_rocker", output_swing_deg=60)),
    ("30 mm krank, 60 derece salınım, uçta 5 kg yük, PETG", dict(mechanism_type="crank_rocker", material="PETG")),
    ("4 cm kolu 45° çevirince diğer kol 120° dönsün, PETG, 2 kg",
     dict(mechanism_type="rocker_rocker", crank_length_mm=40, input_swing_deg=45, output_swing_deg=120)),
    ("4 cm kolu 45 derece çevirince diğer kol 120 derece dönsün",
     dict(mechanism_type="rocker_rocker", input_swing_deg=45, output_swing_deg=120)),
    ("40 mm giriş kolu 60° dönünce çıkış kolu 90° dönsün",
     dict(mechanism_type="rocker_rocker", crank_length_mm=40, input_swing_deg=60, output_swing_deg=90)),
    ("kolu 30° itince diğer taraf 75° açılsın, kol 50 mm",
     dict(mechanism_type="rocker_rocker", input_swing_deg=30, output_swing_deg=75)),
    ("bana bir dört çubuk yap, 40 derece sallansın", dict(crank_length_mm=None, output_swing_deg=40)),
    ("1:3 dişli çifti, giriş torku 2 N·m, PLA", dict(mechanism_type="spur_gear", gear_ratio=3, torque_Nm=2, material="PLA")),
    ("devri 3 kat düşüren bir redüktör, 5 Nm tork, 1500 rpm, çelik",
     dict(mechanism_type="reducer", gear_ratio=3, torque_Nm=5, speed_rpm=1500, material="steel")),
    ("1.5 kW 1450 devirli motora bağlı 1:4 dişli kutusu",
     dict(mechanism_type="reducer", gear_ratio=4, power_kW=1.5, speed_rpm=1450, torque_Nm=None)),
    ("devri 12 kat düşüren iki kademeli redüktör, 10 Nm, 1450 rpm",
     dict(mechanism_type="reducer", gear_ratio=12, torque_Nm=10, speed_rpm=1450)),
    ("two-stage gearbox, 1:20, 0.75 kW motor at 1400 rpm",
     dict(mechanism_type="reducer", gear_ratio=20, power_kW=0.75, speed_rpm=1400)),
    ("60 mm stroklu, pistona 500 N gelen krank-biyel mekanizması",
     dict(mechanism_type="slider_crank", stroke_mm=60, max_load_N=500)),
    ("strok 80 mm, 10 mm kaçıklık, 1200 devir piston", dict(mechanism_type="slider_crank", stroke_mm=80, offset_mm=10,
                                                            speed_rpm=1200)),
    ("25 mm krank ile ileri geri giden bir piston", dict(mechanism_type="slider_crank", crank_length_mm=25)),
    ("krankla dönen, bir noktası 100 mm düz bir çizgide giden mekanizma",
     dict(mechanism_type="straight_line", stroke_mm=100)),
    ("500 kg kaldıracak trapez vidalı kriko, 300 mm kaldırma", dict(mechanism_type="power_screw", force_N=4905,
                                                                    travel_mm=300, screw_ends="jack")),
    ("lead screw moving a 2 kN load over 400 mm at 300 rpm, bronze nut",
     dict(mechanism_type="power_screw", force_N=2000, travel_mm=400, speed_rpm=300, nut_material="bronze")),
    ("30 mm krank, 60° salınım, 600 devirde dönsün, uçta 5 kg, alüminyum",
     dict(mechanism_type="crank_rocker", crank_length_mm=30, output_swing_deg=60, speed_rpm=600, max_load_N=49.05,
          material="aluminum")),
    ("kutunun kapağı 180 derece katlanan canlı menteşe ile açılsın, sık açılıp kapanacak",
     dict(mechanism_type="flexure", spring_angle_deg=180, repeated=True)),
    ("living hinge for a PLA lid that opens 90 degrees", dict(mechanism_type="flexure", spring_angle_deg=90,
                                                             material="PLA")),
    ("PETG kutu kapağı için 1.5 mm tırnaklı geçme, sökülebilir olsun", dict(mechanism_type="snap_fit", undercut_mm=1.5,
                                                                          material="PETG", releasable=True)),
    ("snap-fit clip with a 1 mm undercut that holds 20 N", dict(mechanism_type="snap_fit", undercut_mm=1, hold_force_N=20)),
    ("100 Nm iletecek kamalı mil, göbek yük altında kayacak", dict(mechanism_type="spline", torque_Nm=100,
                                                                  spline_use="sliding_loaded")),
    ("DIN 5480 evolvent kamalı mil, 400 Nm", dict(mechanism_type="spline", torque_Nm=400, spline_profile="involute")),
    ("20 mm uzayınca 50 N çeken bir çekme yayı", dict(mechanism_type="extension_spring", spring_force_N=50,
                                                     spring_deflection_mm=20)),
    ("5 kN'da 2 mm çökecek tabak yay paketi", dict(mechanism_type="disc_spring", spring_force_N=5000,
                                                  spring_deflection_mm=2)),
    ("30 mm milleri bağlayacak flanşlı kaplin, 150 Nm", dict(mechanism_type="coupling", torque_Nm=150,
                                                           shaft_diameter_mm=30)),
    ("30 mm krank, çıkış kolu 180 derece sallansın", dict(mechanism_type="crank_rocker", crank_length_mm=30,
                                                        output_swing_deg=180)),
    ("bir nokta (0,0), (40,10) ve (80,0) noktalarından geçsin", dict(mechanism_type="path_synthesis",
                                                                   path_points=[[0, 0], [40, 10], [80, 0]])),
    ("design a linkage whose point passes through (0,0), (30,15), (60,20), (90,10)",
     dict(mechanism_type="path_synthesis", path_points=[[0, 0], [30, 15], [60, 20], [90, 10]])),
    ("20 kN'luk eksantrik pres, 60 mm strok, son 6 mm'de kesme yapıyor, dakikada 40 vuruş",
     dict(mechanism_type="press", force_N=20000, stroke_mm=60, working_stroke_mm=6, speed_rpm=40)),
    ("300 devirde dönen pres volanı, zımba her vuruşta 1500 J iş yapıyor, devrin %10'unda",
     dict(mechanism_type="flywheel", work_J=1500, work_fraction=0.1, speed_rpm=300, application="press")),
    ("flywheel for 500 J energy fluctuation at 1000 rpm with 2 % speed variation",
     dict(mechanism_type="flywheel", energy_J=500, speed_rpm=1000, speed_fluctuation=0.02)),
    ("100 Nm aktaracak kuru disk kavrama, dış çapı en fazla 200 mm", dict(mechanism_type="clutch", torque_Nm=100,
                                                                        outer_diameter_max_mm=200)),
    ("90 derece kurulunca 0.5 Nm veren burulma yayı, 8 mm milin üstünde",
     dict(mechanism_type="torsion_spring", torque_Nm=0.5, spring_angle_deg=90, arbor_mm=8)),
    ("50 ile 200 N arasında sürekli çalışan basma yayı, 20 mm sıkışsın",
     dict(mechanism_type="spring", spring_force_N=200, spring_force_min_N=50, spring_deflection_mm=20)),
    ("40 mm mile sıkı geçme ile dişli takılacak, 200 Nm tork", dict(mechanism_type="press_fit", torque_Nm=200,
                                                                   shaft_diameter_mm=40)),
    ("shrink fit a 100 mm hub, 60 mm long, on a 50 mm shaft for 800 N·m",
     dict(mechanism_type="press_fit", torque_Nm=800, shaft_diameter_mm=50, hub_diameter_mm=100, hub_length_mm=60)),
    ("duvara kaynatılmış 40x20 lama, ucunda 150 mm'de 300 kg yük, etrafı kaynaklı",
     dict(mechanism_type="welded_joint", force_N=2943, arm_mm=150, bar_height_mm=40, bar_width_mm=20,
          weld_pattern="all_around")),
    ("fillet weld for a bracket carrying 5 kN at 100 mm from the wall", dict(mechanism_type="welded_joint", force_N=5000,
                                                                          arm_mm=100)),
    ("50 kN değişken yükü taşıyacak cıvatalı flanş, iki 20 mm çelik sac, 6 cıvata",
     dict(mechanism_type="bolted_joint", force_N=50000, grip_mm=40, bolts=6, fluctuating=True)),
    ("how many 10.9 bolts to hold a 2 ton cast iron cover", dict(mechanism_type="bolted_joint", force_N=19620,
                                                                 bolt_class="10.9", member_material="cast_iron")),
    ("konik dişli çifti, oran 2, 10 Nm giriş torku", dict(mechanism_type="bevel_gear", gear_ratio=2, torque_Nm=10)),
    ("mitre gears transmitting 15 N·m at 600 rpm through a right angle",
     dict(mechanism_type="bevel_gear", gear_ratio=1, torque_Nm=15, speed_rpm=600)),
    ("1:30 sonsuz vida, çıkışta 50 Nm, 1400 devir, kendini kilitlesin",
     dict(mechanism_type="worm_gear", gear_ratio=30, output_torque_Nm=50, speed_rpm=1400, self_locking=True)),
    ("worm gear 1:30, 50 N·m output at 1400 rpm, self-locking", dict(mechanism_type="worm_gear", gear_ratio=30,
                                                                    output_torque_Nm=50, speed_rpm=1400, self_locking=True)),
    ("worm drive, ratio 40, 0.37 kW motor at 1400 rpm", dict(mechanism_type="worm_gear", gear_ratio=40, power_kW=0.37,
                                                            speed_rpm=1400, self_locking=False)),
    ("helis dişli çifti, oran 3, 10 Nm, 25 derece helis açısı", dict(mechanism_type="helical_gear", gear_ratio=3,
                                                                     torque_Nm=10, helix_deg=25)),
    ("helical gears 1:4 with 50 N·m input at 900 rpm", dict(mechanism_type="helical_gear", gear_ratio=4, torque_Nm=50,
                                                           speed_rpm=900)),
    ("1:5 planet dişli, giriş torku 20 Nm, 3 planetli", dict(mechanism_type="planetary", gear_ratio=5, torque_Nm=20,
                                                              planets=3)),
    ("epicyclic gear set, ratio 6, 0.75 kW at 1400 rpm", dict(mechanism_type="planetary", gear_ratio=6, power_kW=0.75,
                                                              speed_rpm=1400)),
    ("1450 devirli 3 kW motordan zincirle 1:3 aktarma, konveyör", dict(mechanism_type="chain_drive", power_kW=3,
                                                                     speed_rpm=1450, gear_ratio=3, shock="moderate")),
    ("roller chain drive, 200 N·m at 100 rpm, eksenler arası 600 mm, ratio 2",
     dict(mechanism_type="chain_drive", torque_Nm=200, speed_rpm=100, gear_ratio=2, center_distance_mm=600)),
    ("V kayış kasnak, 1.5 kW 1400 devir, fan devri 560", dict(mechanism_type="belt_drive", power_kW=1.5,
                                                              speed_rpm=1400, output_speed_rpm=560, gear_ratio=None)),
    ("V-belt drive for a 7.5 kW motor at 1460 rpm driving a crusher at 730 rpm",
     dict(mechanism_type="belt_drive", power_kW=7.5, speed_rpm=1460, output_speed_rpm=730, gear_ratio=None,
          shock="heavy")),
    ("kremayer dişli, 800 N itecek, 250 mm hareket", dict(mechanism_type="rack_pinion", force_N=800, travel_mm=250)),
    ("rack and pinion pushing 50 kg over 300 mm at 60 rpm",
     dict(mechanism_type="rack_pinion", force_N=490.5, travel_mm=300, speed_rpm=60)),
    ("20 Nm tutan cırcır mekanizması, 24 dişli, çelik", dict(mechanism_type="ratchet", torque_Nm=20, teeth=24,
                                                             material="steel")),
    ("ratchet and pawl that holds 5 N·m, PETG", dict(mechanism_type="ratchet", torque_Nm=5, material="PETG")),
    ("60 mm stroklu İskoç boyunduruğu, 300 devir", dict(mechanism_type="scotch_yoke", stroke_mm=60, speed_rpm=300)),
    ("scotch yoke with a 40 mm crank and 200 N on the yoke", dict(mechanism_type="scotch_yoke", crank_length_mm=40,
                                                                 max_load_N=200)),
    ("vargel tezgahı için hızlı geri dönüş mekanizması, 200 mm strok, dönüş 1.6 kat hızlı, 500 N kesme kuvveti",
     dict(mechanism_type="quick_return", stroke_mm=200, time_ratio=1.6, max_load_N=500)),
    ("30 mm krank, krank 90 derece dönerken çıkış beklesin, sonra 40 derece sallansın",
     dict(mechanism_type="dwell", crank_length_mm=30, dwell_deg=90, output_swing_deg=40)),
    ("Whitworth hızlı geri dönüş mekanizması, 200 mm strok, Q 1.5", dict(mechanism_type="quick_return", stroke_mm=200,
                                                                        time_ratio=1.5, whitworth=True)),
    ("quick return mechanism, 150 mm stroke", dict(mechanism_type="quick_return", stroke_mm=150)),
    ("90 derece açılan mafsallı işkence, kol 60 mm, 1000 N tutsun, çelik",
     dict(mechanism_type="toggle_clamp", opening_deg=90, arm_length_mm=60, clamp_force_N=1000, material="steel")),
    ("toggle clamp with an 80 mm arm that opens 100 degrees", dict(mechanism_type="toggle_clamp", opening_deg=100,
                                                                  arm_length_mm=80)),
    ("6 istasyonlu Cenevre mekanizması, eksenler arası 100 mm", dict(mechanism_type="geneva", slots=6,
                                                                     center_distance_mm=100)),
    ("90 derece adım adım dönen tabla, merkez mesafesi 80 mm, 30 devir, 2 kg 300 mm çaplı tabla",
     dict(mechanism_type="geneva", step_deg=90, center_distance_mm=80, speed_rpm=30, load_mass_kg=2,
          load_diameter_mm=300)),
    ("Geneva drive with 8 slots, 120 mm centre distance, aluminium",
     dict(mechanism_type="geneva", slots=8, center_distance_mm=120, material="aluminum")),
    ("Hoeckens mekanizması, 8 cm doğrusal yol, 60 devir", dict(mechanism_type="straight_line", stroke_mm=80,
                                                              speed_rpm=60)),
    ("straight-line linkage with a 150 mm straight path, pushing 10 N, PETG",
     dict(mechanism_type="straight_line", stroke_mm=150, max_load_N=10, material="PETG")),
    ("20 mm kaldıran, 120 derecede yükselen kam, 600 devirde dönecek, itici 200 gram",
     dict(mechanism_type="cam", cam_rise_mm=20, rise_deg=120, speed_rpm=600, follower_mass_kg=0.2)),
    # English: the panel's example sentences
    ("30 mm crank, 60° swing, 5 kg at the tip, PETG",
     dict(mechanism_type="crank_rocker", crank_length_mm=30, output_swing_deg=60, material="PETG")),
    ("1.5 kW 1450 rpm motor, 1:4 gearbox", dict(mechanism_type="reducer", gear_ratio=4, power_kW=1.5, speed_rpm=1450)),
    ("turn a 4 cm arm 45° and the other arm turns 120°",
     dict(mechanism_type="rocker_rocker", crank_length_mm=40, input_swing_deg=45, output_swing_deg=120)),
    ("a crank-driven point that moves 100 mm in a straight line",
     dict(mechanism_type="straight_line", stroke_mm=100)),
    ("piston with a 50 mm stroke and a 150 mm connecting rod", dict(mechanism_type="slider_crank", stroke_mm=50,
                                                                    rod_length_mm=150)),
    ("çevrim oranı 2.5 olan dişli", dict(mechanism_type="spur_gear", gear_ratio=2.5, torque_Nm=None)),
    ("100 N yükte 20 mm sıkışan bir basma yayı", dict(mechanism_type="spring", spring_force_N=100, spring_deflection_mm=20)),
    ("5 kg taşıyan, 15 mm çöken konik yay", dict(mechanism_type="spring", spring_shape="conical", spring_deflection_mm=15)),
    ("dış çapı en fazla 12 mm olan yay, 30 N'da 10 mm sıkışsın",
     dict(mechanism_type="spring", spring_force_N=30, spring_deflection_mm=10, outer_diameter_max_mm=12)),
    ("iticiyi 20 mm kaldıran bir kam, 120 derecede yükselsin, 60 derece beklesin, 120 derecede insin",
     dict(mechanism_type="cam", cam_rise_mm=20, rise_deg=120, dwell_top_deg=60, return_deg=120)),
    ("15 mm stroklu sikloidal kam, 90° yükselme", dict(mechanism_type="cam", cam_rise_mm=15, rise_deg=90,
                                                       motion_law="cycloidal")),
    ("100 Nm tork ve 60 Nm eğilme taşıyan kama yuvalı mil çapı", dict(mechanism_type="shaft", torque_Nm=100,
                                                                       bending_moment_Nm=60, feature="keyseat")),
    ("yataklar arası 200 mm, ortadan 2 kN kuvvet gelen, 50 Nm tork ileten 1020 çelik mil",
     dict(mechanism_type="shaft", radial_force_N=2000, span_mm=200, torque_Nm=50, shaft_material="1020")),
    ("1450 devirde dönen, 30 Nm tork ve 40 Nm eğilme taşıyan segmanlı mil",
     dict(mechanism_type="shaft", speed_rpm=1450, torque_Nm=30, bending_moment_Nm=40, feature="ring_groove")),
    # more phrasings of the newer modules
    ("a Belleville spring stack that compresses 3 mm under 8000 N", dict(mechanism_type="disc_spring", spring_force_N=8000, spring_deflection_mm=3)),
    ("çekme yayı: 100 N kuvvette 30 mm uzasın", dict(mechanism_type="extension_spring", spring_force_N=100, spring_deflection_mm=30)),
    ("burulma yayı 60 derecede 1.2 Nm versin", dict(mechanism_type="torsion_spring", torque_Nm=1.2, spring_angle_deg=60)),
    ("flange coupling for 40 mm shafts carrying 300 N·m", dict(mechanism_type="coupling", torque_Nm=300, shaft_diameter_mm=40)),
    ("1450 devirde 3 kW iletecek bir disk kavrama tasarla", dict(mechanism_type="clutch", power_kW=3, speed_rpm=1450)),
    ("PLA'dan 120 derece katlanan menteşe, çok kez açılıp kapanacak", dict(mechanism_type="flexure", spring_angle_deg=120, repeated=True, material="PLA")),
    ("snap-fit hook with a 2 mm undercut in PETG, it must come apart again", dict(mechanism_type="snap_fit", undercut_mm=2, releasable=True, material="PETG")),
    ("krank 90 derece dönerken çıkış dursun, 30 mm krank, çıkış 45 derece sallansın", dict(mechanism_type="dwell", crank_length_mm=30, dwell_deg=90, output_swing_deg=45)),
    ("20 kN statik ayırma yükü taşıyacak cıvatalı bağlantı, 30 mm sıkıştırma kalınlığı", dict(mechanism_type="bolted_joint", force_N=20000, grip_mm=30)),
    ("a 3:1 bevel gear pair transmitting 5 N·m", dict(mechanism_type="bevel_gear", gear_ratio=3, torque_Nm=5)),
    ("60 Nm aktaracak evolvent kamalı mil, göbek sabit", dict(mechanism_type="spline", torque_Nm=60, spline_profile="involute", spline_use="fixed")),
    ("volan: 2 kJ enerji dalgalanması, 600 devir, hız dalgalanması yüzde 3", dict(mechanism_type="flywheel", energy_J=2000, speed_rpm=600, speed_fluctuation=0.03)),
    ("planetary reducer 1:8 with 5 N·m input torque", dict(mechanism_type="planetary", gear_ratio=8, torque_Nm=5)),
    ("Whitworth quick return, 200 mm stroke, time ratio 1.8", dict(mechanism_type="quick_return", whitworth=True, stroke_mm=200, time_ratio=1.8)),
    ("worm drive 1:40 that must not back-drive, 20 Nm at the output", dict(mechanism_type="worm_gear", gear_ratio=40, self_locking=True, output_torque_Nm=20)),
    ("helis dişli, 1:2.5, 30 Nm giriş, 1500 devir", dict(mechanism_type="helical_gear", gear_ratio=2.5, torque_Nm=30, speed_rpm=1500)),
]


# What the whole request is: (sentence, kinds in any order, alternatives?, numbers no module has a field for)
REQUESTS = [
    ("2 kW 1450 devir motor, 1:4 redüktör ve çıkışına flanşlı kaplin", {"reducer", "coupling"}, False, []),
    ("0.75 kW 1400 devir motor var, konveyör tamburu 60 devir dönsün, redüktör + zincir kullan",
     {"reducer", "chain_drive"}, False, []),
    ("design a 1:4 gearbox and couple its output shaft to a drum with a flange coupling, 2 kW 1450 rpm",
     {"reducer", "coupling"}, False, []),
    ("which is better for 50 N·m at 1:3, a chain or a helical gear pair? 300 rpm", {"chain_drive", "helical_gear"}, True, []),
    ("1.5 kW 1400 devirden 560 devire inmek için zincir mi V kayışı mı daha iyi?", {"chain_drive", "belt_drive"}, True, []),
    ("1:3 dişli çifti 2 N·m, ama en fazla 60 mm genişliğinde bir yere sığsın", {"spur_gear"}, False, ["60 mm"]),
    ("30 mm crank, 60° swing, it must weigh less than 200 g", {"fourbar"}, False, ["200 g"]),
    ("1:4 gearbox, 2 kW 1450 rpm, it must run 20000 hours", {"reducer"}, False, ["20000 hours"]),
    ("3 kg kapak 90 derece açılsın, menteşeden ucuna 400 mm, burulma yayı", {"torsion_spring"}, False, []),
]


# K1 edits: (current design, message, expected) with expected = spec fields after the edit,
# "ask" (no amount given: the engine must ask) or "new" (a new request, not an edit)
FB = {"mechanism_type": "crank_rocker", "crank_length_mm": 30, "output_swing_deg": 60, "input_swing_deg": None,
      "quick_return": False, "time_ratio": None, "max_load_N": None, "material": "PLA"}
RED = {"mechanism_type": "reducer", "gear_ratio": 3, "torque_Nm": 20, "power_kW": None, "speed_rpm": 1450,
       "material": "steel", "shaft_material": "1045"}
SL = {"mechanism_type": "straight_line", "stroke_mm": 100, "max_load_N": None, "speed_rpm": None, "material": None}
QR = {"mechanism_type": "quick_return", "stroke_mm": 150, "time_ratio": 1.5, "whitworth": False, "max_load_N": None}
SP = {"mechanism_type": "spline", "torque_Nm": 100, "spline_use": "fixed", "spline_profile": None}
WG = {"mechanism_type": "worm_gear", "gear_ratio": 30, "output_torque_Nm": 50, "speed_rpm": 1400, "self_locking": True}
EDIT_CASES = [
    (FB, "krankı 40 mm yap", dict(crank_length_mm=40, output_swing_deg=60)),
    (FB, "alüminyum olsun", dict(material="aluminum", crank_length_mm=30)),
    (FB, "uçtaki yük 10 kg olsun", dict(max_load_N=98.1)),
    (FB, "salınımı 70 dereceye çıkar", dict(output_swing_deg=70)),
    (FB, "krankı 5 mm uzat", dict(crank_length_mm=35)),
    (FB, "biraz daha uzun olsun", "ask"),
    (FB, "make the crank 45 mm", dict(crank_length_mm=45)),
    (FB, "1:3 dişli çifti, giriş torku 2 N·m", "new"),
    (RED, "oranı 4 yap", dict(gear_ratio=4, torque_Nm=20)),
    (RED, "devri iki katına çıkar", dict(speed_rpm=2900)),
    (RED, "use 1020 steel for the shafts", dict(shaft_material="1020")),
    (SL, "düz yolu 150 mm yap, 15 N itsin", dict(stroke_mm=150, max_load_N=15)),
    (QR, "Whitworth olsun", dict(whitworth=True, stroke_mm=150)),
    (SP, "evolvent yap, göbek kaysın", dict(spline_profile="involute", spline_use="sliding")),
    (WG, "kendini kilitlemesin", dict(self_locking=False, gear_ratio=30)),
]


def _same(a, b):
    return a == b or (isinstance(b, (int, float)) and isinstance(a, (int, float)) and abs(a - b) < 1e-6)


def run_edits():
    import pipeline
    fails = 0
    for prev, text, want in EDIT_CASES:
        t0 = time.time()
        edit = pipeline.llm_extract.extract_edit(text, prev)
        if want == "new":
            bad = {"is_edit": (edit["is_edit"], False)} if edit["is_edit"] else {}
        else:
            spec, note = pipeline.apply_edit(prev, edit, text) if edit["is_edit"] else (None, "not an edit")
            if want == "ask":
                bad = {} if spec is None and edit["is_edit"] else {"expected a question": (edit, note)}
            elif spec is None:
                bad = {"edit": (edit, note)}
            else:
                bad = {k: (spec.get(k), v) for k, v in want.items() if not _same(spec.get(k), v)}
        fails += bool(bad)
        print(f"{'OK  ' if not bad else 'FAIL'} ({time.time() - t0:.1f} s) [edit] {text}" + (f"\n      {bad}" if bad else ""))
    return fails


def main():
    fails = 0
    for text, want in CASES:
        t0 = time.time()
        spec, _ = spec_from_text(text)
        bad = {k: (spec.get(k), v) for k, v in want.items()
               if not (spec.get(k) == v or (isinstance(v, (int, float)) and isinstance(spec.get(k), (int, float))
                                             and abs(spec.get(k) - v) < 1e-6))}
        unused = unused_numbers(text, spec)                  # every number of these sentences has a field
        if unused:
            bad["unused"] = unused
        fails += bool(bad)
        print(f"{'OK  ' if not bad else 'FAIL'} ({time.time() - t0:.1f} s) {text}" + (f"\n      {bad}" if bad else ""), flush=True)
    for text, kinds, compare, unused in REQUESTS:
        t0 = time.time()
        r = llm_extract.route(text)
        got = {r["kind"], *r["also"]}
        specs = [spec_from_text(text, k)[0] for k in got] + ([llm_extract.extract_system(text)] if len(got) > 1 else [])
        bad = {k: v for k, v in {"kinds": (got, kinds), "compare": (r["compare"], compare),
                                 "unused": (unused_numbers(text, *specs), unused)}.items() if v[0] != v[1]}
        fails += bool(bad)
        print(f"{'OK  ' if not bad else 'FAIL'} ({time.time() - t0:.1f} s) [request] {text}" + (f"\n      {bad}" if bad else ""), flush=True)
    edit_fails = run_edits()
    total = len(CASES) + len(REQUESTS) + len(EDIT_CASES)
    print(f"\n{total - fails - edit_fails}/{total} correct")
    return fails + edit_fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
