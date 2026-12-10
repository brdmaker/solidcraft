//! Generated test parts: seeded families of parts for each machine the CAM serves, to manufacture
//! in simulation by the hundred. A family and a seed give the same part every time; each part
//! carries what it was designed with (its features, the stock to make it from) and, where it has
//! one in closed form, its volume, worked out from the parameters rather than read back from the
//! solid: a part is checked against its design, never the other way round.
//!
//! - **Router** (3-axis, from the top): `pocket_plate` (rounded pockets, through holes,
//!   counterbores in a plate), `stepped_plate` (a plate with steps down at its sides and a slot).
//! - **Lathe** (two axes, one chuck): `turned_shaft` (steps falling toward the front, chamfers,
//!   a ring groove, a bore from the front), `flanged_bush` (a flange, a body, a bore and a
//!   counterbore).
//! - **Turn-mill twin** (two spindles, live tools): `turn_mill` (a turned body with a bore and a
//!   few live-tool features drawn from cross holes, keyways, a hex, a slot and a hole circle on the
//!   front, flats and a pocket on the back).

use cad_geom::det::DetMath;
use std::f64::consts::PI;

use serde::Serialize;
use serde_json::{Value, json};
use solidcore_record::{Loop2, Plane, Region2, Vec2, Vec3};
use solidcraft_kernel::{Body, BoolOp, boolean, box_solid, cylinder};

use crate::{CamError, Result};

/// The machine a part is made on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Machine {
    Router,
    Lathe,
    TurnMill,
}

/// The families: their names and machines.
pub const FAMILIES: &[(&str, Machine)] = &[
    ("flanged_bush", Machine::Lathe),
    ("pocket_plate", Machine::Router),
    ("stepped_plate", Machine::Router),
    ("turn_mill", Machine::TurnMill),
    ("turned_shaft", Machine::Lathe),
];

/// A generated part.
#[derive(Clone, Debug)]
pub struct TestPart {
    pub family: &'static str,
    pub seed: u64,
    pub machine: Machine,
    /// `<family>-<seed>`.
    pub name: String,
    /// The body's name in jobs and files.
    pub body_name: String,
    pub body: Body,
    /// Its volume worked out from the parameters, mm³ (none: no closed form).
    pub volume: Option<f64>,
    /// What it was designed with: its size, features and, for the lathes, its profile.
    pub design: Value,
    /// The job to make it with (stock, part; the machine's library supplies the tools).
    pub job: Value,
}

/// A small deterministic generator (SplitMix64): a seed gives the same numbers on every platform.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed ^ 0x5DEE_CE66_D1CE_4E5B)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A whole number from `lo` to `hi`.
    pub fn int(&mut self, lo: i64, hi: i64) -> i64 {
        if hi <= lo {
            return lo;
        }
        lo + (self.next_u64() % (hi - lo + 1) as u64) as i64
    }

    /// From `lo` to `hi` in steps of `step`.
    pub fn stepped(&mut self, lo: f64, hi: f64, step: f64) -> f64 {
        let n = ((hi - lo) / step).floor().max(0.0) as i64;
        lo + self.int(0, n) as f64 * step
    }

    pub fn pick<T: Copy>(&mut self, items: &[T]) -> Option<T> {
        if items.is_empty() {
            return None;
        }
        items.get(self.int(0, items.len() as i64 - 1) as usize).copied()
    }

    pub fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn cut(a: Body, b: &Body) -> Result<Body> {
    boolean(&a, b, BoolOp::Cut)?.ok_or_else(|| CamError::Geometry("a cut left nothing".into()))
}

/// A cylinder along Z from `z0` to `z1` at `(x, y)`.
fn zcyl(x: f64, y: f64, r: f64, z0: f64, z1: f64) -> Result<Body> {
    Ok(cylinder(v(x, y, z0), v(0.0, 0.0, 1.0), r, z1 - z0)?)
}

/// Cut a rounded rectangle `w × h` (corner radius `r`) centred on `(cx, cy)` from `z0` to `z1`.
fn cut_rounded(mut b: Body, cx: f64, cy: f64, w: f64, h: f64, r: f64, z0: f64, z1: f64) -> Result<Body> {
    let (hw, hh) = (w / 2.0, h / 2.0);
    b = cut(b, &box_solid(v(cx - hw, cy - hh + r, z0), v(cx + hw, cy + hh - r, z1))?)?;
    b = cut(b, &box_solid(v(cx - hw + r, cy - hh, z0), v(cx + hw - r, cy + hh, z1))?)?;
    for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        b = cut(b, &zcyl(cx + sx * (hw - r), cy + sy * (hh - r), r, z0, z1)?)?;
    }
    Ok(b)
}

fn rounded_area(w: f64, h: f64, r: f64) -> f64 {
    w * h - (4.0 - PI) * r * r
}

/// Generate `family`'s part for `seed`.
pub fn generate(family: &str, seed: u64) -> Result<TestPart> {
    let mut rng = Rng::new(seed.wrapping_mul(1_000_003) ^ family.bytes().fold(0u64, |h, c| h.wrapping_mul(131).wrapping_add(c as u64)));
    let (fam, machine) =
        FAMILIES.iter().copied().find(|(f, _)| *f == family).ok_or_else(|| CamError::Invalid(format!("no test part family {family}")))?;
    let name = format!("{fam}-{seed}");
    let body_name = format!(
        "{}{seed}",
        fam.split('_')
            .map(|w| {
                let mut c = w.chars();
                c.next().map_or(String::new(), |f| f.to_uppercase().chain(c).collect())
            })
            .collect::<String>()
    );
    let (body, volume, design, job) = match fam {
        "pocket_plate" => pocket_plate(&mut rng, &body_name)?,
        "stepped_plate" => stepped_plate(&mut rng, &body_name)?,
        "turned_shaft" => turned_shaft(&mut rng, &body_name)?,
        "flanged_bush" => flanged_bush(&mut rng, &body_name)?,
        "turn_mill" => turn_mill(&mut rng, &body_name)?,
        other => return Err(CamError::Invalid(format!("no test part family {other}"))),
    };
    Ok(TestPart { family: fam, seed, machine, name, body_name, body, volume, design, job })
}

type Built = (Body, Option<f64>, Value, Value);

/// The router's job for a plate `w × h × t`: a sheet with 10 mm all round.
fn router_job(body_name: &str, w: f64, h: f64, t: f64) -> Value {
    json!({"stock": {"size": [w + 20.0, h + 20.0], "thickness": t, "material": "aluminium"}, "parts": [{"body": body_name}]})
}

/// A plate with rounded pockets, through holes and counterbores, laid out in cells so nothing
/// overlaps: `W × H × T` with its bottom at z 0, centred on the origin.
fn pocket_plate(rng: &mut Rng, body_name: &str) -> Result<Built> {
    let (cols, rows) = (rng.int(2, 4), rng.int(1, 3));
    let cell = rng.stepped(26.0, 40.0, 2.0);
    let (w, h) = (cols as f64 * cell + 10.0, rows as f64 * cell + 10.0);
    let t = rng.stepped(6.0, 16.0, 1.0);
    let mut b = box_solid(v(-w / 2.0, -h / 2.0, 0.0), v(w / 2.0, h / 2.0, t))?;
    let mut vol = w * h * t;
    let mut pockets = Vec::new();
    let mut holes = Vec::new();
    let mut counterbores = Vec::new();
    for i in 0..cols {
        for j in 0..rows {
            let cx = -w / 2.0 + 5.0 + (i as f64 + 0.5) * cell;
            let cy = -h / 2.0 + 5.0 + (j as f64 + 0.5) * cell;
            let first = i == 0 && j == 0;
            let kind = if !first && rng.chance(0.2) {
                3
            } else if first {
                0
            } else {
                rng.int(0, 2)
            };
            match kind {
                0 => {
                    // a rounded pocket, its corners at least an end mill's radius (Ø3: 1.5)
                    let pw = rng.stepped(10.0, cell - 8.0, 1.0);
                    let ph = rng.stepped(8.0, cell - 8.0, 1.0);
                    let r = rng.pick(&[2.0_f64, 3.0, 4.0]).unwrap_or(3.0).min(pw / 2.0 - 0.5).min(ph / 2.0 - 0.5);
                    let d = rng.stepped(1.0, (t - 2.0).max(1.0), 0.5);
                    b = cut_rounded(b, cx, cy, pw, ph, r, t - d, t + 1.0)?;
                    vol -= rounded_area(pw, ph, r) * d;
                    pockets.push(json!({"centre": [cx, cy], "size": [pw, ph], "corner_radius": r, "depth": d, "floor_z": t - d}));
                }
                1 => {
                    let d = rng.pick(&[3.3, 4.2, 5.5, 6.6, 8.5, 10.0]).unwrap_or(5.5);
                    b = cut(b, &zcyl(cx, cy, d / 2.0, -1.0, t + 1.0)?)?;
                    vol -= PI * d * d / 4.0 * t;
                    holes.push(json!({"centre": [cx, cy], "diameter": d, "through": true}));
                }
                2 => {
                    // a counterbore: (hole, head) as for M3 to M6 cap screws
                    let (hd, cd) = rng.pick(&[(3.4, 6.5), (4.5, 8.0), (5.5, 10.0), (6.6, 11.0)]).unwrap_or((5.5, 10.0));
                    let depth = rng.stepped(2.0, (t - 3.0).max(2.0), 0.5);
                    b = cut(b, &zcyl(cx, cy, cd / 2.0, t - depth, t + 1.0)?)?;
                    b = cut(b, &zcyl(cx, cy, hd / 2.0, -1.0, t + 1.0)?)?;
                    vol -= PI * cd * cd / 4.0 * depth + PI * hd * hd / 4.0 * (t - depth);
                    counterbores.push(json!({"centre": [cx, cy], "hole_diameter": hd, "diameter": cd, "depth": depth}));
                }
                _ => {}
            }
        }
    }
    let design = json!({"size": [w, h, t], "pockets": pockets, "holes": holes, "counterbores": counterbores});
    Ok((b, Some(vol), design, router_job(body_name, w, h, t)))
}

/// A plate with a step down along one or both long sides and a through slot (a rounded slot along
/// X) in the middle.
fn stepped_plate(rng: &mut Rng, body_name: &str) -> Result<Built> {
    let w = rng.stepped(60.0, 140.0, 5.0);
    let h = rng.stepped(40.0, 90.0, 5.0);
    let t = rng.stepped(8.0, 20.0, 1.0);
    let mut b = box_solid(v(-w / 2.0, -h / 2.0, 0.0), v(w / 2.0, h / 2.0, t))?;
    let mut vol = w * h * t;
    let mut steps = Vec::new();
    let both = rng.chance(0.5);
    for side in if both { vec![-1.0, 1.0] } else { vec![1.0] } {
        let sw = rng.stepped(6.0, h / 4.0, 1.0);
        let sd = rng.stepped(2.0, t - 3.0, 0.5);
        let (y0, y1) = if side > 0.0 { (h / 2.0 - sw, h / 2.0 + 1.0) } else { (-h / 2.0 - 1.0, -h / 2.0 + sw) };
        b = cut(b, &box_solid(v(-w / 2.0 - 1.0, y0, t - sd), v(w / 2.0 + 1.0, y1, t + 1.0))?)?;
        vol -= w * sw * sd;
        steps.push(json!({"side": if side > 0.0 { "+y" } else { "-y" }, "width": sw, "depth": sd, "floor_z": t - sd}));
    }
    // a through slot along X: a stadium `sl` long (centres) and `sw` wide
    let slot_w = rng.pick(&[6.0, 8.0, 10.0]).unwrap_or(8.0);
    let sl = rng.stepped(10.0, w / 2.0, 2.0);
    let r = slot_w / 2.0;
    b = cut(b, &box_solid(v(-sl / 2.0, -r, -1.0), v(sl / 2.0, r, t + 1.0))?)?;
    b = cut(b, &zcyl(-sl / 2.0, 0.0, r, -1.0, t + 1.0)?)?;
    b = cut(b, &zcyl(sl / 2.0, 0.0, r, -1.0, t + 1.0)?)?;
    vol -= (sl * slot_w + PI * r * r) * t;
    let design = json!({"size": [w, h, t], "steps": steps, "slot": {"centres": sl, "width": slot_w, "through": true}});
    Ok((b, Some(vol), design, router_job(body_name, w, h, t)))
}

/// A profile in `(r, z)` turned about Z: the closed polygon from the axis at z 0 round to the
/// axis at the front (straight pieces only), with an optional bore polygon taken out.
fn revolve_profile(outer: &[[f64; 2]]) -> Result<Body> {
    // sketch x = r (world X), sketch y = z (world Z)
    let plane = Plane { origin: v(0.0, 0.0, 0.0), x: v(1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
    let pts: Vec<Vec2> = outer.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    let region = Region2 { outer: Loop2::polygon(&pts), holes: Vec::new() };
    let bodies = solidcraft_kernel::revolve(&plane, &[region], Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0), 2.0 * PI)?;
    bodies.into_iter().next().ok_or_else(|| CamError::Geometry("the revolve made nothing".into()))
}

/// The volume of a closed `(r, z)` polygon turned about the axis (Pappus: 2π times the area
/// times the centroid's radius, in one sum over the edges).
fn pappus(pts: &[[f64; 2]]) -> f64 {
    let mut s = 0.0;
    for (i, a) in pts.iter().enumerate() {
        let Some(b) = pts.get(i + 1).or_else(|| pts.first()) else { continue };
        // ∮ r² dz / 2 over the boundary, times 2π: the volume swept
        s += (b[1] - a[1]) * (a[0] * a[0] + a[0] * b[0] + b[0] * b[0]) / 3.0;
    }
    (PI * s).abs()
}

/// A shaft of 2 to 4 steps falling toward the front, 0.5 chamfers on its corners, maybe a ring
/// groove (1 to 2 wide, for the 1 mm blade) on one step and a bore from the front.
fn turned_shaft(rng: &mut Rng, body_name: &str) -> Result<Built> {
    let n = rng.int(2, 4) as usize;
    // the Emco's 1 mm blade reaches 12: a solid part is parted off up to Ø22 (on a Ø24 bar)
    let d0 = rng.stepped(14.0, 22.0, 2.0);
    let mut radii = vec![d0 / 2.0];
    for _ in 1..n {
        let prev = radii.last().copied().unwrap_or(10.0);
        let next = prev - rng.stepped(1.0, 3.0, 0.5);
        // no step thinner than Ø8: the shaft ends there
        if next < 4.0 {
            break;
        }
        radii.push(next);
    }
    let n = radii.len();
    let lens: Vec<f64> = (0..n).map(|_| rng.stepped(8.0, 25.0, 1.0)).collect();
    let l: f64 = lens.iter().sum();
    let c = 0.5;
    // the outline from the axis at z 0 up the back face (the parted face: its corner is left
    // sharp, the tools can't reach round it from the front), along the steps, down the front
    let r0 = d0 / 2.0;
    let mut pts: Vec<[f64; 2]> = vec![[0.0, 0.0], [r0, 0.0]];
    let mut z = 0.0;
    let mut groove = None;
    let want_groove = rng.chance(0.5);
    for (k, (&r, &len)) in radii.iter().zip(&lens).enumerate() {
        let z1 = z + len;
        // a groove on this step: a few mm in, 1 to 2 wide, 0.5 to 1.5 deep
        if want_groove && groove.is_none() && len >= 10.0 && r > 6.0 {
            let gw = rng.stepped(1.0, 2.0, 0.5);
            let gd = rng.stepped(0.5, 1.5, 0.5);
            let gz = z + rng.stepped(3.0, len - gw - 3.0, 0.5);
            pts.extend([[r, gz], [r - gd, gz], [r - gd, gz + gw], [r, gz + gw]]);
            groove = Some(json!({"z": [gz, gz + gw], "diameter": 2.0 * (r - gd), "width": gw}));
        }
        let next = radii.get(k + 1).copied();
        match next {
            // a shoulder down to the next step, its corner chamfered
            Some(rn) => pts.extend([[r, z1 - c], [r - c, z1], [rn, z1]]),
            None => pts.extend([[r, z1 - c], [r - c, z1]]),
        }
        z = z1;
    }
    // the bore from the front: a drill's size (5, 8 or 10), half to all the way through
    let r_front = radii.last().copied().unwrap_or(4.0);
    let mut bore = None;
    if rng.chance(0.5) && r_front >= 5.0 {
        let bd = if r_front >= 7.5 { rng.pick(&[5.0, 8.0]).unwrap_or(5.0) } else { 5.0 };
        let depth = rng.stepped(l / 3.0, l * 0.7, 1.0).min(28.0);
        // a drilled hole: full width `depth` deep, the drill's 118° point below
        let tip = bd / 2.0 / (59.0_f64).to_radians().det_tan();
        pts.extend([[bd / 2.0, l], [bd / 2.0, l - depth], [0.0, l - depth - tip]]);
        bore = Some(json!({"diameter": bd, "depth": depth, "point_deg": 118}));
    } else {
        pts.push([0.0, l]);
    }
    let body = revolve_profile(&pts)?;
    let vol = pappus(&pts);
    let design = json!({"length": l, "diameter": d0, "steps": radii.iter().zip(&lens).map(|(r, len)| json!({"diameter": 2.0 * r, "length": len})).collect::<Vec<_>>(), "chamfer": c, "groove": groove, "bore": bore, "profile": pts});
    let bar = (d0 + 2.0).ceil();
    let job = json!({"stock": {"diameter": bar, "material": "aluminium"}, "part": {"body": body_name}});
    Ok((body, Some(vol), design, job))
}

/// A flanged bush: a flange at the back, a body to the front, a bore through from the front (a
/// drill's size, or bored larger), maybe a counterbore at the front, chamfers.
fn flanged_bush(rng: &mut Rng, body_name: &str) -> Result<Built> {
    // a drill's bore through (Ø8 or Ø10): the blade parts off into it, 12 deep at most
    let bore = rng.pick(&[8.0_f64, 10.0]).unwrap_or(8.0);
    let df = rng.stepped(bore + 12.0, bore + 22.0, 2.0);
    let db = rng.stepped(bore + 6.0, df - 4.0, 2.0);
    let lf = rng.stepped(3.0, 8.0, 1.0);
    // a Ø10 bore is the turret's Ø8 drill bored out: as long as the boring bar reaches (30)
    let lb = rng.stepped(10.0, if bore > 8.0 { 24.0_f64.min(30.0 - lf - 1.0) } else { 24.0 }, 1.0);
    let l = lf + lb;
    let c = 0.5;
    let (rf, rb, ri) = (df / 2.0, db / 2.0, bore / 2.0);
    // the back (the parted face) left sharp, as on the shaft
    let mut pts: Vec<[f64; 2]> = vec![[ri, 0.0], [rf, 0.0], [rf, lf], [rb, lf], [rb, l - c], [rb - c, l]];
    let mut cbore = None;
    if rng.chance(0.5) && rb - ri > 3.0 {
        let cd = (ri + rng.stepped(1.0, (rb - ri - 2.0).max(1.0), 0.5)) * 2.0;
        let cdepth = rng.stepped(2.0, (lb / 2.0).max(2.0), 1.0);
        pts.extend([[cd / 2.0, l], [cd / 2.0, l - cdepth], [ri, l - cdepth]]);
        cbore = Some(json!({"diameter": cd, "depth": cdepth}));
    } else {
        pts.push([ri, l]);
    }
    let body = revolve_profile(&pts)?;
    let vol = pappus(&pts);
    let design = json!({"length": l, "diameter": df, "flange": {"diameter": df, "length": lf}, "body": {"diameter": db, "length": lb}, "bore": bore, "counterbore": cbore, "profile": pts});
    let job = json!({"stock": {"diameter": (df + 2.0).ceil(), "material": "aluminium"}, "part": {"body": body_name}});
    Ok((body, Some(vol), design, job))
}

/// A turned body (Ø d, length l, its back at z 0) with a bore maybe, and one to three live-tool
/// features, one per zone: the front (a hex, a slot across or a hole circle), the middle (a
/// cross hole or a keyway) and the back (flats or a pocket). The design records each in the form
/// the turn-mill tests read (`tests/cam/ctx/parts.json`).
fn turn_mill(rng: &mut Rng, body_name: &str) -> Result<Built> {
    let d = rng.stepped(24.0, 44.0, 2.0);
    let r = d / 2.0;
    let l = rng.stepped(30.0, 60.0, 2.0);
    let mut b = zcyl(0.0, 0.0, r, 0.0, l)?;
    let mut features = Vec::new();
    // the zones along the part: back 0..zb, middle zb..zf, front zf..l
    // the front zone no deeper than the axial end mill's flutes (16) leave room for
    let (zb, zf) = (l * 0.3, l - (l * 0.3).min(14.0));
    // a bore at a drill's size (Ø8, Ø12): the boring bar reaches 30, the parts are up to 60 long
    let bore = if rng.chance(0.4) { Some(rng.pick(&[8.0, 12.0]).unwrap_or(8.0)) } else { None };
    if let Some(bd) = bore {
        b = cut(b, &zcyl(0.0, 0.0, bd / 2.0, -1.0, l + 1.0)?)?;
    }
    let inner = bore.map_or(0.0, |bd| bd / 2.0);
    // the front
    let mut front = rng.int(0, 2);
    let hd_try = rng.pick(&[5.0, 6.6]).unwrap_or(5.0);
    if front == 2 && (r - hd_try / 2.0 - 2.0) - (inner + hd_try / 2.0 + 2.0) < 0.0 {
        front = 1;
    }
    match front {
        0 => {
            // a hex across flats `af`, its flats at 0°, 60°…, from the front down to zf
            let af = rng.stepped((inner * 2.0 + 6.0).max(12.0), d * 0.8, 1.0);
            let h = af / 2.0;
            for k in 0..6 {
                let a = (k as f64 * 60.0_f64).to_radians();
                // a block outside the flat at angle a: cut by rotating a box about Z
                let blk = box_solid(v(h, -r - 1.0, zf), v(r + 2.0, r + 1.0, l + 1.0))?;
                let blk = solidcraft_kernel::transform(&blk, v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), a)?;
                b = cut(b, &blk)?;
            }
            features.push(json!({"kind": "hex", "side": "front", "across_flats": af, "z": [zf, l], "flat_angles_deg": [0, 60, 120, 180, 240, 300]}));
        }
        1 => {
            // a slot across the front face along X, as wide as the axial mill or wider
            let w = rng.pick(&[6.0, 8.0, 10.0]).unwrap_or(8.0);
            let depth = rng.stepped(2.0, (l - zf).min(6.0), 0.5);
            b = cut(b, &box_solid(v(-r - 1.0, -w / 2.0, l - depth), v(r + 1.0, w / 2.0, l + 1.0))?)?;
            features
                .push(json!({"kind": "slot", "side": "front", "width": w, "along_deg": 0, "depth": depth, "floor_z": l - depth, "through": true}));
        }
        2 => {
            // a hole circle on the front face: the live axial drills' sizes, between bore and rim
            let hd = hd_try;
            let pr = rng.stepped(inner + hd / 2.0 + 2.0, r - hd / 2.0 - 2.0, 0.5);
            if pr + hd / 2.0 < r - 1.5 && pr - hd / 2.0 > inner + 1.5 {
                let n = rng.int(3, 6);
                let depth = rng.stepped(4.0, (l - zf).min(12.0), 1.0);
                for k in 0..n {
                    let a = 2.0 * PI * k as f64 / n as f64;
                    b = cut(b, &zcyl(pr * a.det_cos(), pr * a.det_sin(), hd / 2.0, l - depth, l + 1.0)?)?;
                }
                features.push(json!({"kind": "axial_holes", "side": "front", "diameter": hd, "count": n, "pcd": 2.0 * pr, "start_angle_deg": 0, "depth": depth, "floor_z": l - depth, "through": false}));
            }
        }
        _ => {}
    }
    // the middle (a cross hole only through a solid middle: no bore)
    let middle = if bore.is_some() { 1 } else { rng.int(0, 1) };
    match middle {
        0 if bore.is_none() => {
            let z = rng.stepped(zb + 5.0, zf - 5.0, 0.5);
            b = cut(b, &cylinder(v(-r - 2.0, 0.0, z), v(1.0, 0.0, 0.0), 3.0, d + 4.0)?)?;
            features.push(json!({"kind": "cross_hole", "side": "radial", "diameter": 6, "z": z, "axis_angle_deg": 0, "through": true}));
        }
        1 => {
            // a keyway 5 wide along Z on the +X side, its floor `kd` below the rim
            let kd = rng.stepped(1.0, (r - inner - 3.0).clamp(1.0, 3.0), 0.5);
            let kl = rng.stepped(6.0, (zf - zb - 8.0).max(6.0), 1.0);
            let z0 = zb + 4.0;
            let floor = r - kd;
            let blk = box_solid(v(floor, -2.5, z0), v(r + 1.0, 2.5, z0 + kl))?;
            b = cut(b, &blk)?;
            b = cut(b, &cylinder(v(floor, 0.0, z0), v(1.0, 0.0, 0.0), 2.5, r + 1.0 - floor)?)?;
            b = cut(b, &cylinder(v(floor, 0.0, z0 + kl), v(1.0, 0.0, 0.0), 2.5, r + 1.0 - floor)?)?;
            features
                .push(json!({"kind": "keyway", "side": "radial", "width": 5, "z": [z0 - 2.5, z0 + kl + 2.5], "floor_radius": floor, "angle_deg": 0}));
        }
        _ => {}
    }
    // the back
    match rng.int(0, 2) {
        0 => {
            let f = rng.stepped((inner + 3.0).max(r * 0.55), r - 1.5, 0.5);
            let len = rng.stepped(4.0, zb - 2.0, 1.0);
            b = cut(b, &box_solid(v(-r - 1.0, f, -1.0), v(r + 1.0, r + 1.0, len))?)?;
            b = cut(b, &box_solid(v(-r - 1.0, -r - 1.0, -1.0), v(r + 1.0, -f, len))?)?;
            features.push(json!({"kind": "flats", "side": "back", "planes_y": [f, -f], "z": [0.0, len]}));
        }
        1 if bore.is_none() => {
            // a stadium pocket across the back's centre, as wide as the axial mill or wider
            let w = rng.pick(&[6.0, 8.0, 10.0]).unwrap_or(8.0);
            let pl = rng.stepped(w + 2.0, (2.0 * r - w - 6.0).max(w + 2.0), 1.0);
            let depth = rng.stepped(1.5, (zb - 2.0).min(4.0), 0.5);
            let c = (pl - w) / 2.0;
            b = cut(b, &box_solid(v(-c, -w / 2.0, -1.0), v(c, w / 2.0, depth))?)?;
            b = cut(b, &zcyl(-c, 0.0, w / 2.0, -1.0, depth)?)?;
            b = cut(b, &zcyl(c, 0.0, w / 2.0, -1.0, depth)?)?;
            features.push(json!({"kind": "pocket", "side": "back", "shape": "stadium", "length": pl, "width": w, "along_deg": 0, "depth": depth, "floor_z": depth}));
        }
        _ => {}
    }
    let design = json!({"diameter": d, "length": l, "bore": bore, "features": features});
    let job = json!({
        "machine": {"name": "CTX twin (sim)", "max_rpm": 5000, "live_max_rpm": 6000, "sync_max_rpm": 600, "x_min": -5},
        "stock": {"diameter": (d + 2.0).ceil(), "material": "aluminium"},
        "part": {"body": body_name},
        "post": {"work_z_1": -100, "work_z_2": -450}
    });
    Ok((b, None, design, job))
}

/// What making a part in simulation found.
#[derive(Clone, Debug, Serialize)]
pub struct Outcome {
    pub name: String,
    pub family: &'static str,
    pub machine: Machine,
    /// Nothing cut from the part, nothing left of it, no rapid through material, every part free
    /// (and on the turn-mill, every live tool clear of it).
    pub clean: bool,
    /// What the simulation found, in words (empty when clean).
    pub problems: Vec<String>,
    /// The plan's warnings.
    pub warnings: Vec<String>,
    /// The programs: file name and text (the turn-mill twin's two sides).
    #[serde(skip)]
    pub programs: Vec<(String, String)>,
    /// The simulation's report.
    pub report: Value,
}

/// Plan `part` on its machine, simulate it and write its programs.
pub fn manufacture(part: &TestPart) -> Result<Outcome> {
    let mut problems = Vec::new();
    let text = part.job.to_string();
    let (warnings, programs, report) = match part.machine {
        Machine::Router => {
            let job = crate::job::Job::from_json(&text)?;
            let plan = crate::plan::plan_job(&job, std::slice::from_ref(&part.body))?;
            let (r, _) = crate::sim::simulate(&job, std::slice::from_ref(&part.body), &plan, 0.1)?;
            if !r.gouges.is_empty() {
                problems.push(format!("{} gouges, the worst {:.3} deep", r.gouges.len(), r.max_gouge));
            }
            if !r.left.is_empty() {
                problems.push(format!("{} spots left, the most {:.3} high, {:.2} mm² in all", r.left.len(), r.max_left, r.left_area));
            }
            if !r.rapid_hits.is_empty() {
                problems.push(format!("{} rapids through material", r.rapid_hits.len()));
            }
            if r.parts.iter().any(|p| !p.free) {
                problems.push("a part is still held to the sheet".into());
            }
            let program = crate::post::linuxcnc(&job, &plan.ops, &part.name, &plan.warnings)?;
            (plan.warnings.clone(), vec![(format!("{}.ngc", part.name), program)], serde_json::to_value(&r).unwrap_or(Value::Null))
        }
        Machine::Lathe => {
            use crate::lathe::{job::LatheJob, plan, post, profile, sim};
            let job = LatheJob::from_json(&text)?;
            let prof = profile::read(&part.body, job.part.front)?;
            let plan = plan::plan(&job, prof)?;
            let (r, _) = sim::simulate(&job, &plan)?;
            lathe_problems(&r, "", &mut problems);
            let program = post::linuxcnc(&job, &plan, &part.name)?;
            (plan.warnings.clone(), vec![(format!("{}.ngc", part.name), program)], serde_json::to_value(&r).unwrap_or(Value::Null))
        }
        Machine::TurnMill => {
            use crate::ctx::{job::CtxJob, plan, post, sim};
            let job = CtxJob::from_json(&text)?;
            let plan = plan::plan(&job, &part.body)?;
            let (r, _, _) = sim::simulate(&job, &plan, &part.body)?;
            // side 1 leaves what side 2 finishes: only side 2's comparison is the finished part's
            let mut side1 = r.side1.clone();
            side1.left.clear();
            lathe_problems(&side1, "side 1: ", &mut problems);
            lathe_problems(&r.side2, "side 2: ", &mut problems);
            if !r.live_gouges.is_empty() {
                problems.push(format!("{} live tool points inside the part", r.live_gouges.len()));
            }
            let programs = vec![
                (format!("{}_1.ngc", part.name), post::side1(&job, &plan, &part.name)?),
                (format!("{}_2.ngc", part.name), post::side2(&job, &plan, &part.name)?),
            ];
            (plan.warnings.clone(), programs, serde_json::to_value(&r).unwrap_or(Value::Null))
        }
    };
    Ok(Outcome {
        name: part.name.clone(),
        family: part.family,
        machine: part.machine,
        clean: problems.is_empty(),
        problems,
        warnings,
        programs,
        report,
    })
}

fn lathe_problems(r: &crate::lathe::sim::LatheSimReport, side: &str, problems: &mut Vec<String>) {
    if !r.gouges.is_empty() {
        problems.push(format!("{side}{} gouges, {:.3} mm² in all", r.gouges.len(), r.gouges.iter().map(|p| p.area).sum::<f64>()));
    }
    if !r.left.is_empty() {
        problems.push(format!("{side}{} pieces left, {:.3} mm² in all", r.left.len(), r.left.iter().map(|p| p.area).sum::<f64>()));
    }
    if !r.rapid_hits.is_empty() {
        problems.push(format!("{side}{} rapids through material", r.rapid_hits.len()));
    }
    if r.jaw_hits > 0 {
        problems.push(format!("{side}{} moves at the jaws", r.jaw_hits));
    }
    if !r.holder_hits.is_empty() {
        problems.push(format!("{side}{} holder collisions", r.holder_hits.len()));
    }
}

/// The turn-mill features in `features` (the form of `tests/cam/ctx/parts.json`) that `body` (its
/// back at z 0) does not carry as exact faces: holes and slot ends as cylinders of their radius on
/// their axis, flats and floors as planes where they were designed. Empty: all there.
pub fn missing_features(body: &Body, features: &Value) -> Vec<String> {
    use solidcraft_geom::Vec3Geom;
    use solidcraft_kernel::{FaceSurface, face_surface};
    let faces: Vec<FaceSurface> = (0..body.face_count()).filter_map(|i| face_surface(body, i)).collect();
    let f = |v: &Value| v.as_f64().unwrap_or(f64::NAN);
    // a plane with outward normal n at n·p = off
    let plane = |n: [f64; 3], off: f64| {
        faces.iter().any(|s| match s {
            FaceSurface::Plane { normal, point } => {
                (normal.x - n[0]).abs() + (normal.y - n[1]).abs() + (normal.z - n[2]).abs() < 1e-6
                    && (normal.x * point.x + normal.y * point.y + normal.z * point.z - off).abs() < 1e-6
            }
            _ => false,
        })
    };
    // the centres (in the plane square to the axis) of the cylinders of radius r along axis a
    let cylinders = |a: [f64; 3], r: f64| -> Vec<Vec3> {
        let mut c: Vec<Vec3> = Vec::new();
        for s in &faces {
            if let FaceSurface::Cylinder { origin, axis, radius } = s {
                let dot = axis.x * a[0] + axis.y * a[1] + axis.z * a[2];
                if (radius - r).abs() < 1e-6 && dot.abs() > 1.0 - 1e-9 {
                    let o = *origin - Vec3::new(a[0], a[1], a[2]) * (origin.x * a[0] + origin.y * a[1] + origin.z * a[2]);
                    if !c.iter().any(|q| (*q - o).len() < 1e-6) {
                        c.push(o);
                    }
                }
            }
        }
        c
    };
    let mut missing = Vec::new();
    for feat in features.as_array().map(Vec::as_slice).unwrap_or_default() {
        let kind = feat["kind"].as_str().unwrap_or("");
        let ok = match kind {
            "cross_hole" => {
                let c = cylinders([1.0, 0.0, 0.0], f(&feat["diameter"]) / 2.0);
                c.len() == 1 && c.first().is_some_and(|q| (q.z - f(&feat["z"])).abs() < 1e-6 && q.y.abs() < 1e-6)
            }
            "keyway" => plane([1.0, 0.0, 0.0], f(&feat["floor_radius"])) && cylinders([1.0, 0.0, 0.0], f(&feat["width"]) / 2.0).len() == 2,
            "hex" => feat["flat_angles_deg"].as_array().map(Vec::as_slice).unwrap_or_default().iter().all(|a| {
                let t = f(a).to_radians();
                plane([t.det_cos(), t.det_sin(), 0.0], f(&feat["across_flats"]) / 2.0)
            }),
            "axial_holes" => {
                let c: Vec<Vec3> = cylinders([0.0, 0.0, 1.0], f(&feat["diameter"]) / 2.0).into_iter().filter(|q| q.x.det_hypot(q.y) > 1e-6).collect();
                c.len() == feat["count"].as_u64().unwrap_or(0) as usize
                    && c.iter().all(|q| (q.x.det_hypot(q.y) - f(&feat["pcd"]) / 2.0).abs() < 1e-6)
                    && (feat["through"].as_bool().unwrap_or(false) || plane([0.0, 0.0, 1.0], f(&feat["floor_z"])))
            }
            "slot" => {
                let w = f(&feat["width"]) / 2.0;
                plane([0.0, 1.0, 0.0], -w) && plane([0.0, -1.0, 0.0], -w) && plane([0.0, 0.0, 1.0], f(&feat["floor_z"]))
            }
            "flats" => {
                feat["planes_y"].as_array().map(Vec::as_slice).unwrap_or_default().iter().all(|y| plane([0.0, f(y).signum(), 0.0], f(y).abs()))
            }
            "pocket" => {
                let c: Vec<Vec3> = cylinders([0.0, 0.0, 1.0], f(&feat["width"]) / 2.0).into_iter().filter(|q| q.x.det_hypot(q.y) > 1e-6).collect();
                let off = (f(&feat["length"]) - f(&feat["width"])) / 2.0;
                plane([0.0, 0.0, -1.0], -f(&feat["floor_z"])) && c.len() == 2 && c.iter().all(|q| (q.x.abs() - off).abs() < 1e-6 && q.y.abs() < 1e-6)
            }
            _ => false,
        };
        if !ok {
            missing.push(format!("{kind}: {feat}"));
        }
    }
    missing
}

#[cfg(test)]
#[path = "testparts_tests.rs"]
mod tests;
