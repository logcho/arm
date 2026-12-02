# Hardware

> **Draft. Everything here may change.** Part choices, dimensions and prices are
> first guesses for planning. Check datasheets and current prices before buying,
> and measure real parts with calipers before finalizing any CAD.

Goal: learn robotics and hardware by building a 2-link planar arm end to end.
That means sizing motors, designing every 3D-printed part in
[RustWorks](https://github.com/logcho/rustworks), printing it, wiring it up, and driving it with
the kinematics in `explorations.ipynb`.

## Assumptions

| | Value | Notes |
|---|---|---|
| Link lengths | `L1 = L2 = 100 mm` (joint axis to joint axis) | Matches the notebook. Keep these as RustWorks parameters so CAD and code agree. |
| Plane of motion | Vertical (the arm lifts against gravity) | Worst case. A flat, SCARA-style arm needs much less torque. |
| Payload | ~100 g at the tip | e.g. a pen holder or a small gripper |
| Link mass | ~50 g each (printed) | Replace with real values from RustWorks `mass_properties` |
| Elbow motor mass | ~60 g | Rides on link 1, so the shoulder has to lift it |

## Motor sizing

The worst case is the arm held straight out horizontally. Torque about each
joint is the sum of mass × g × horizontal distance:

```
shoulder: g · (m_payload·(L1+L2) + m_link2·(L1+L2/2) + m_elbow_motor·L1 + m_link1·L1/2)
        = 9.81 · (0.1·0.20 + 0.05·0.15 + 0.06·0.10 + 0.05·0.05) ≈ 0.35 N·m ≈ 3.6 kg·cm
elbow:    g · (m_payload·L2 + m_link2·L2/2)
        = 9.81 · (0.1·0.10 + 0.05·0.05)                          ≈ 0.12 N·m ≈ 1.3 kg·cm
```

With a 2× safety margin, the shoulder needs **≥ 7 kg·cm** and the elbow **≥ 2.5 kg·cm**.
A servo's rated stall torque is not a usable continuous torque, so leave headroom.

Lesson: weight at the elbow and the tip costs the shoulder the most. Keeping
link 2 and the end effector light makes everything easier.

## Bill of materials (recommended build)

Smart serial servos report their actual position, which lets you check
your forward kinematics against reality. That's the most useful feature for learning.

| Item | Qty | Approx. price (USD) | Why |
|---|---|---|---|
| Feetech STS3215 serial bus servo (~19 kg·cm, 12-bit encoder) | 2 | $15–20 each → $30–40 | Shoulder and elbow joints, with position feedback |
| Waveshare Bus Servo Adapter (USB ↔ servo bus) | 1 | $8–12 | Drive the servos straight from Python on a laptop |
| 6–7.4 V, ≥5 A DC power supply | 1 | $12–18 | Servos draw large current spikes; never power them from USB |
| 608 bearings (8 × 22 × 7 mm), 10-pack | 1 | $6–10 | Take bending loads off the servo shafts |
| M2 / M3 / M4 socket-head screw kit | 1 | $10–15 | |
| M3 heat-set inserts kit | 1 | $8–12 | Strong, reusable threads in plastic |
| PETG or PLA filament, 1 kg (~300 g used) | 1 | $18–25 | PETG is tougher; PLA is easier to print |
| Wire, barrel jack, switch, inline fuse | — | $8–12 | |
| **Total** | | **~$100–145** | **~$50–70** if you already own filament, screws and a supply |

Add ~10–15 % for spares (a failed print, a burned-out servo).

### Alternatives

| Option | Approx. total | Trade-off |
|---|---|---|
| Hobby PWM servos (DS3218 + MG996R) + PCA9685 + Arduino/ESP32 | ~$90–140 (~$35–50 with shared parts) | Cheapest. No position feedback, jittery, inexact angles |
| NEMA 17 steppers + GT2 belts + drivers + limit switches | ~$100–150 | Precise and strong. Teaches drivers, microstepping and homing. More parts to design |
| Dynamixel XL430 + U2D2 | ~$180–220 | Best accuracy and tooling, highest cost |

### Easy-to-forget costs
- **3D printer access:** a library or makerspace, or an online print service (~$15–40 for this size).
- **Calipers:** ~$15–25. You need them to measure real parts before modeling.

## 3D-printed components (all designed in RustWorks)

Each part gets its own `.rwpart`. Everything comes together in an `.rwasm`
assembly with mates at the joints, so you can check range of motion and
interference before printing. Shared dimensions (`L1`, `L2`, servo size,
bearing size, clearances) should be parameters or equations, not typed-in numbers.

| # | Part | What it does | Key features to design | What you learn |
|---|---|---|---|---|
| 1 | **Base** | Anchors the arm so it doesn't tip | Wide footprint or desk-clamp lip, holes for screws or rubber feet, cable exit | Stability and tipping moments; designing for clamping |
| 2 | **Shoulder bracket** | Holds servo 1 and the shoulder bearing | Servo pocket with mounting-ear holes, 608 bearing seat on the opposite side, coaxial with the servo output | Supporting a shaft on both sides; alignment; press fits |
| 3 | **Link 1** | Upper arm, from shoulder to elbow | Hub that bolts to the servo horn, shaft that rides in the 608, pocket for servo 2 at `L1` away, lightening cutouts, cable channel | Stiffness vs. weight; parametric length; ribs and shells |
| 4 | **Elbow bearing cap / idler** | Supports the far side of the elbow joint | 608 seat, clamps onto link 1 with inserts | The same two-sided support idea as the shoulder |
| 5 | **Link 2** | Forearm, from elbow to tool | Horn hub, shaft for the elbow bearing, tool mount at `L2`, as light as possible | Why distal mass matters (see motor sizing) |
| 6 | **End effector: pen holder** | Lets the arm draw, a visual test of inverse kinematics | Clamp for a ~10 mm pen, optional spring or slot so the pen tip can give a little | Compliance; validating kinematics with a physical trace |
| 7 | **Electronics tray** | Holds the bus adapter, power input, switch and fuse | Standoffs with inserts, vents, strain relief | Packaging electronics; cable management |
| 8 | **Cable clips** | Route servo wires along the links | Snap-fit clips | Snap-fit design; avoiding wire snag through the joint range |
| 9 | *(optional)* **Calibration jig** | Holds the arm at a known pose to zero the servos | Locating features to the base and both links | Calibration; datums |
| 10 | *(later)* **Gripper** | Replaces the pen holder | Servo-driven parallel or rack-and-pinion jaws | Mechanisms, gear meshing |

### Design rules of thumb (for a 0.4 mm nozzle; tune with a test print)
- **Measure first.** Model the servo and the bearing as simple reference parts
  from your caliper measurements and the datasheets, then design the brackets around them.
- **Clearances:** 0.2–0.3 mm per side for sliding fits. A bearing press fit
  starts at nominal size (22.0 mm) and gets adjusted after a test print.
- **Holes print small.** Add about 0.2 mm to clearance holes (an M3 clearance hole is about 3.4 mm).
- **Heat-set inserts:** follow the insert maker's hole size (often ~4.0 mm for M3).
- **Print orientation:** layers are weak in tension between them. Orient links
  so the bending load runs along the layers, not across them.
- **Make test coupons** (a bearing seat, a servo pocket, an insert boss) before
  printing a full part. They take minutes instead of hours.
- **Check the assembly** in RustWorks: mate each joint as concentric, sweep it
  through its range, and run `check_interference`.

## CAD status (`cad/`)

All parts share one world frame (Y up, mm). The shoulder axis runs along Z at
(0, 45), and link 1 is modeled lying horizontal along +X, so the assembly needs no offsets.

| File | Status | Notes |
|---|---|---|
| `shoulder_bracket.rwpart` | v1 | Servo cradle, 608 bearing cheek, 4× M4 base holes, 2× M3 inserts for the retainer |
| `servo_retainer.rwpart` | v1 | 3 mm plate, 2× countersunk M3. The same part is used at the shoulder and the elbow |
| `link1.rwpart` | v1 | Two side plates joined by a web. Horn plate (4× M3 on a Ø14 circle, unverified), bearing plate with an M8 pin hole and an inner-race boss, elbow servo cradle. About 60 g in PETG if printed solid |
| `link2.rwpart` | v1 | 5 mm plate on the elbow horn (4× countersunk M3 on a Ø14 circle, unverified), lightening slot, tool pad at `L1+L2` with 3× M3 inserts and a Ø6 center hole for the pen holder. About 15 g in PETG |
| `sts3215_ref.rwpart` | reference only | Rough servo outline + horn disk, used to check fit. **Dimensions are guesses** |
| `shoulder.rwasm` | — | Bracket, link 1, both servos, both retainers. Overlap check: clear |

Shoulder range of motion, found by sweeping link 1 in 10° steps and checking for
overlaps: **about −20° to +210°** from horizontal. Beyond that, the elbow cradle hits the base plate.

Elbow: link 2 sits in its own layer (z 28–36), above everything on link 1 and
the bracket, so the sweep found **no overlaps through the full ±180°**. Its
real limits are the servo's range, the cable, and the desk. The clearance to the
retainer and base plate is only about 1 mm, so check it after printing.

Open items: measure the real servo and horn, and decide whether the elbow
needs a second-side bearing (part #4).
A hex key reaches the horn screws through the holes in the bearing-side plate.

## Suggested build order
1. Buy the servos and bearings. Measure them and model them as reference parts.
2. Print test coupons and lock in clearances.
3. Design the base and the shoulder bracket. Build a single-joint test rig
   (it matches the single-link visualization in the notebook).
4. Add link 1, the elbow and link 2. Check the whole assembly in RustWorks.
5. Print, assemble and wire it up. Read servo positions and compare them
   with forward kinematics.
6. Add the pen holder and draw shapes with inverse kinematics.
