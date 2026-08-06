# Mission Reference — KRTI 2026 VTOL (AeroNusa)

Source: **official KRTI 2026 Panduan, §3.3 (Divisi VTOL)**. This is authoritative — where it differs from our team proposal, **the rulebook governs**. This file is the canonical spec for `mission/states.py`.

---

## 0. Two stages — build priority lives here

| | **Seleksi Wilayah (Regional)** | **Final** |
|---|---|---|
| When | 13–15 Aug 2026 | M1 Oktober 2026 |
| Mode | **Online (daring)** — run it yourself, submit video/data | Offline at IKN, 2 teams per game |
| Missions | **Misi 1–3 only** (Start → WP3) | **Misi 1–5** (full) |
| Field | **15 m × 15 m** | ~40 m × 60 m (see §7 discrepancy) |
| Points available | 70 / 100 | 100 / 100 |

**Implication:** the regional is Misi 1–3 only, and Misi 1+2+3 = **70 points**. Build and test **Misi 1–3 first** — line-following (Misi 4) and final-pad landing (Misi 5) are Final-only. Don't spend regional-phase effort on them.

---

## 1. Time & format

- **Setup:** 5 minutes (exact) at Start Zone — sensor/compass check, readiness.
- **Mission window:** **10 minutes** total for all missions.
- **Retry:** allowed multiple times within the 10 min; **clock runs continuously** through retries.
- Match starts on Juri "GO".

> Time pressure is real: retries eat the same 10 minutes. Favor a reliable run over an aggressive one.

---

## 2. Field objects (perception targets)

| Object | Spec | Color (RGB) | Notes |
|---|---|---|---|
| **Start Zone** | 1000 × 1000 mm base | Red **or** Blue | Departure area |
| **Waypoint (WP1–WP4)** | 2000 × 2000 mm orange base | Orange **(233,146,17)** Benner | Two nested ArUco markers: **500×500 mm** + **100×100 mm** in center (from chev.me/arucogen) |
| **Gate frame** | interior opening **1500 × 1500 mm**; exterior 1900 w × 2000 h; foot 500 | Orange Benner | Poles = aluminum profile 2020; walls = 5 mm plywood |
| **Single Gate** | corridor wall length **0** | Orange | No walls → camera-only (lidar can't center) |
| **Double Gate** | corridor **1000 mm** long, wall height 1700 | Orange | Lidar corridor-centering works |
| **Triple Gate** | corridor **2000 mm** long (3 gates, 1 m apart), wall 1700 | Orange | Narrowest/longest tunnel — hardest |
| **First Aid Kit** | OneMed bag ~145×36×123 mm | Red | Real 200–300 g, reduced to **min 100 g** for competition |
| **Drop target / Red Box (WP2)** | Yanaplast crate **620 × 415 × 145 mm** | Red | Package must land inside it |
| **Final Landing Pad** | 5000 × 5000 mm base | Red **(255,0,0)** or Blue **(0,0,255)** | |
| **Line** | dashed segments (~450 × 2000 mm each) | Black **(0,0,0)** Benner | For line-following (Misi 4) |

> **ArUco note:** each waypoint has a **big (500 mm)** and a **small (100 mm)** marker. Big = detect from altitude/far; small = precise alignment when close. `vision/aruco.py` must handle both sizes.

---

## 3. Mission-by-mission (the state machine)

| Misi | Route | Mode | Task | Success criteria | Pts | Primary sensors | Retry restart |
|---|---|---|---|---|---|---|---|
| **1** | Start Zone → WP1 | **MANUAL** | Take off, fly through **Gate 1 & Gate 2** | Land/pass over **WP1**, OR part of vehicle has entered the Double Gate | 10 | manual pilot; bottom cam confirms WP1 ArUco | Start Zone |
| **— transition —** | at WP1 | manual→auto | May **land**; team may **touch** the vehicle for adjustments and switch to **AUTONOMOUS** | — | — | — | — |
| **2** | WP1 → WP2 (Drop Point) | **AUTO** | Through **Double Gate** (1 m corridor) → **drop First Aid Kit into Red Box** | Reach WP2 area (15) **+ in box (25)** *or* dropped at WP2 but missed box (10). Max 40 | **40** | front cam (gate), lidar (centering), bottom cam (WP2 ArUco + Red Box), servo release | WP1 |
| **3** | WP2 → WP3 | **AUTO** | Through **Triple Gate** (2 m serial corridor) | Pass corridor fully, reach WP3 | 20 | front cam (gate), lidar (centering) | WP2 |
| **4** | WP3 → WP4 | **AUTO** | Detect & **follow dashed black line** | Reach/stop precisely at WP4 | 15 | bottom cam (line + WP ArUco) | **WP2** ¹ |
| **5** | WP4 → Final Landing Pad | **AUTO** | Pass final **Single Gate** → **precision land** | Land stably on the pad | 15 | front cam (gate), bottom cam (pad color), rangefinder (descent) | WP3 |

**Total: 100.** ¹ Per the official retry table, failing Misi 4 restarts at **WP2**, not WP3.

**Payload rule:** a dropped package **cannot be retrieved** during the match (except: on a Misi-3 retry the Red Box may be temporarily moved to clear takeoff room).

---

## 4. Scoring summary (total 100)

- Misi 1 (manual gates → WP1): **10**
- Misi 2 (auto → WP2 + drop): **40** ← single biggest mission
- Misi 3 (Triple Gate): **20**
- Misi 4 (line-follow): **15**
- Misi 5 (Single Gate + land): **15**

Regional (Misi 1–3) caps at **70**.

## 5. Winner determination (priority order)

1. **Absolute Victory:** first team to land perfectly on the Final Landing Pad **with the package already dropped inside the Red Box** (Misi 2).
2. **Highest score** if no absolute victory within time.
3. **Fastest total time** on a score tie.

> **Strategy:** the package-in-box is both worth 25 pts **and** a precondition for Absolute Victory. Misi 2 drop accuracy is the highest-leverage single capability in the whole match — prioritize it.

---

## 6. Mandatory sensors & safety (mission-enforced)

- **Cameras:** front (horizontal) and/or down (vertical) to recognize objects, waypoints (AR code), drop placement.
- **Altitude sensor** (rangefinder) **+ collision-avoidance sensor** required (GPS-denied/indoor safety).
- **Emergency Stop** button, clearly visible.
- **Emergency Landing System (ELS):** auto vertical landing if **lost contact > 15 s** or emergency.
- **Navigation lights:** red + green minimum.
- TOW < 25 kg; electric only; stable with ≥100 g payload; autonomous payload release over Drop Point.

---

## 7. ⚠️ Rulebook inconsistencies — confirm with organizers

These are genuine contradictions inside the official Panduan. They affect the state machine, so resolve before hardcoding the waypoint sequence.

**Resolution tracker** — update the Status/Response columns as clarifications are received:

| # | Issue | Source sections | Status | Organizer response |
|---|---|---|---|---|
| 1 | **Waypoint numbering (Misi 3–4).** Narrative §3.3.4 says Misi 3 = WP2→**WP4**, Misi 4 = WP4→**WP5**. Scoring table §3.3.8 says Misi 3 ends at **WP3**, Misi 4 = **WP3→WP4**. | §3.3.4 vs §3.3.8 | ✅ RESOLVED | Mengikuti scoring table: Misi 3 (WP2→WP3), Misi 4 (WP3→WP4). |
| 2 | **Misi 2 scoring math.** Table lists 15+25+10=50, but column max is **40**. Likely 15 + (25 in-box *or* 10 near-miss). | §3.3.8 scoring | ✅ RESOLVED | Total Misi 2 maksimal adalah 40 (scoring pas). |
| 3 | **Field size.** §3.3.12 header says **80 × 60 m**; Gambar 10 shows **40 × 60 m**. | §3.3.12 vs Gambar 10 | ✅ RESOLVED | Lapangan tiap tim 40×60 m. Angka 80 m = total luas untuk 2 lomba paralel. |
| 4 | **"Gambar 8 Red Box"** dimensions (450 × 2000) are a **line segment**, not the box. Red Box = 620×415×145 crate. | Gambar 8 | ✅ UNDERSTOOD | Mislabel in Panduan; code uses 620×415×145. |

> **Design decision:** until clarified, code the state machine around **named stages** (start → gate1&2 → wp1 → double → drop → triple → line → single → landing), not hardcoded WP numbers — so a numbering correction doesn't break the logic.

---

## 8. Implications for the code

- **Build order = scoring order × regional scope:** Misi 1 → 2 → 3 first (70 pts, and the entire regional). Misi 4–5 after.
- **Misi 2 is half the regional score and gates Absolute Victory** → invest most in: autonomous Double-Gate traversal + WP2 ArUco alignment + Red-Box drop accuracy.
- **Transition at WP1 is human-assisted** (land, touch, switch to AUTO) — the state machine should expect a manual handoff there, not a fully seamless auto-takeover.
- **Retry re-entry points** (Start / WP1 / WP2 / WP2 / WP4) mean each stage must be independently re-enterable — design states so the mission can resume mid-sequence, not only from the top.