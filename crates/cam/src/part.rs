//! Machining features read from an exact solid, for a 3-axis router cutting from the top (+Z).
//!
//! Every face is classified by its own surface: upward flat faces are floors (their outlines
//! read exactly from the B-rep edges), vertical cylinders and cones on one axis make hole stacks
//! (through holes, counterbores, countersinks, stepped recesses), sloped bands along an outline
//! are chamfers. The tessellation is used only for topology (which edges bound a face) and to
//! sample each face's extent and side; no toolpath geometry comes from triangles.

use cad_geom::det::DetMath;
use schemars::JsonSchema;
use serde::Serialize;
use solidcore_record::{Plane, Vec2, Vec3};
use solidcraft_geom::{Mesh, PlaneGeom, Seg2Geom, Vec3Geom};
use solidcraft_kernel::{Body, FaceSurface, face_surface};

use crate::job::Up;

use crate::region::{Area, Ring, signed_area};
use crate::{CamError, Result};

/// How closely curved outlines are drawn when an area is built from them (mm).
pub const AREA_TOL: f64 = 0.002;

/// A face this far from vertical or horizontal (radians) is sloped.
const ANGLE_TOL: f64 = 1e-4;

/// The most faces a part may have.
pub const MAX_FACES: usize = 20_000;

/// One step of a hole stack, from its top down.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct HoleStep {
    /// `cylinder` or `cone`.
    pub kind: &'static str,
    pub z_top: f64,
    pub z_bottom: f64,
    pub r_top: f64,
    pub r_bottom: f64,
}

/// Concave round faces on one vertical axis, top down.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct HoleStack {
    pub center: [f64; 2],
    /// `hole`, `counterbore`, `countersink`, `stepped` (more than one step of another shape).
    pub kind: &'static str,
    pub through: bool,
    pub z_top: f64,
    pub z_bottom: f64,
    /// Diameter of the narrowest step: the drill or bore size.
    pub diameter: f64,
    pub steps: Vec<HoleStep>,
}

/// An upward flat face.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct Floor {
    pub face: usize,
    pub z: f64,
    pub area: f64,
    pub bounds: [[f64; 2]; 2],
    /// The top face of the stock.
    pub top: bool,
    /// The floor of a step in a hole stack (a counterbore's seat).
    pub in_hole: bool,
    #[serde(skip)]
    pub region: Area,
}

/// A sloped band along an edge, cut with a chamfer mill.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct Chamfer {
    pub z_top: f64,
    pub z_bottom: f64,
    /// Horizontal width of the band.
    pub width: f64,
    /// Angle of the band from horizontal (degrees).
    pub angle_deg: f64,
    /// `outline` (round the outside of the part) or `opening` (round a pocket, cutout or hole).
    pub on: &'static str,
    pub faces: Vec<usize>,
    #[serde(skip)]
    pub region: Area,
}

/// A through opening that isn't a round hole: a cutout, cut round its outline.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct Cutout {
    pub area: f64,
    pub bounds: [[f64; 2]; 2],
    #[serde(skip)]
    pub ring: Ring,
}

/// A face the job cannot machine (undercut, horizontal hole) or this version cannot yet.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct FaceNote {
    pub face: usize,
    pub surface: &'static str,
    pub reason: String,
}

/// Everything read from one part.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct PartFeatures {
    pub top_z: f64,
    pub bottom_z: f64,
    pub bounds: [[f64; 2]; 2],
    /// Area of the part seen from above (through openings excluded).
    pub silhouette_area: f64,
    /// Area inside the outer outline (openings included).
    pub outline_area: f64,
    /// Area of the flat faces at the bottom: what rests on the table (and the vacuum holds).
    pub bottom_area: f64,
    pub floors: Vec<Floor>,
    pub holes: Vec<HoleStack>,
    pub chamfers: Vec<Chamfer>,
    pub cutouts: Vec<Cutout>,
    pub unsupported: Vec<FaceNote>,
    #[serde(skip)]
    pub silhouette: Area,
    #[serde(skip)]
    pub outline: Area,
}

/// A concave vertical round face: face, `cylinder` or `cone`, centre, z top and bottom, radius at
/// the top and bottom, and whether its surface goes all the way round.
type Round = (usize, &'static str, [f64; 2], f64, f64, f64, f64, bool);

/// A face as the mesh samples it.
struct Sample {
    points: Vec<Vec3>,
    /// Area-weighted normal sum and the triangles' centroids with their normals.
    normal: Vec3,
    tris: Vec<(Vec3, Vec3, [Vec3; 3])>,
    zmin: f64,
    zmax: f64,
}

fn samples(mesh: &Mesh, faces: usize) -> Vec<Sample> {
    let mut s: Vec<Sample> = (0..faces)
        .map(|_| Sample { points: Vec::new(), normal: Vec3::ZERO, tris: Vec::new(), zmin: f64::INFINITY, zmax: f64::NEG_INFINITY })
        .collect();
    for (t, f) in mesh.triangles.iter().zip(&mesh.tri_face) {
        let (Some(tri), Some(slot)) = (mesh.tri(t), s.get_mut(*f as usize)) else { continue };
        let [a, b, c] = tri;
        let n = (b - a).cross(c - a);
        slot.normal += n;
        slot.tris.push(((a + b + c) / 3.0, n, tri));
        for p in tri {
            slot.zmin = slot.zmin.min(p.z);
            slot.zmax = slot.zmax.max(p.z);
            slot.points.push(p);
        }
    }
    s
}

/// Does any part of the face look down (its normal below horizontal)? From the top, a router
/// cannot reach it.
fn faces_down(s: &Sample) -> bool {
    s.tris.iter().any(|(_, n, _)| n.len() > 0.0 && n.z / n.len() < -ANGLE_TOL)
}

/// Is the round face concave (material outside the circle, as in a hole)? Most of its area's
/// normals point at the axis.
fn concave(s: &Sample, c: [f64; 2]) -> bool {
    let toward: f64 = s.tris.iter().map(|(p, n, _)| -(n.x * (p.x - c[0]) + n.y * (p.y - c[1]))).sum();
    toward > 0.0
}

/// Most angle between two faces of one round surface that still meet, radians: faces split from
/// one surface share their edges, so only rounding parts them.
const TURN_GAP: f64 = 0.02;

/// Do the round faces (each by its points) go all the way round their axis together? Each face
/// covers the arc outside the widest gap between its points' angles (a face with no gap wider
/// than a quarter turn, between its mesh's points, goes round by itself); the arcs must close
/// the circle with no gap wider than [`TURN_GAP`]. Pockets beside one another round a common
/// centre (kidney slots round a bore) have walls on one circle, with real gaps between them.
fn full_turn<'a>(faces: impl Iterator<Item = &'a [Vec3]>, c: [f64; 2]) -> bool {
    use std::f64::consts::{FRAC_PI_2, TAU};
    let mut arcs: Vec<(f64, f64)> = Vec::new();
    for points in faces {
        let mut a: Vec<f64> = points.iter().map(|p| (p.y - c[1]).det_atan2(p.x - c[0])).filter(|a| a.is_finite()).collect();
        if a.len() < 3 {
            continue;
        }
        a.sort_by(f64::total_cmp);
        let (Some(&first), Some(&last)) = (a.first(), a.last()) else { continue };
        // the widest gap, and the angle after it: where the face's arc starts
        let (mut gap, mut start) = (first + TAU - last, first);
        for w in a.windows(2) {
            if let (Some(&p), Some(&q)) = (w.first(), w.get(1))
                && q - p > gap
            {
                (gap, start) = (q - p, q);
            }
        }
        if gap < FRAC_PI_2 {
            return true;
        }
        arcs.push((start.rem_euclid(TAU), TAU - gap));
    }
    arcs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let Some(&(s0, l0)) = arcs.first() else { return false };
    let mut reach = s0 + l0;
    for &(s, l) in arcs.iter().skip(1) {
        if s > reach + TURN_GAP {
            return false;
        }
        reach = reach.max(s + l);
    }
    reach >= s0 + TAU - TURN_GAP
}

fn round_to(v: f64, step: f64) -> f64 {
    (v / step).round() * step
}

/// The projection of a face seen from above: the union of its triangles' shadows.
fn shadow(s: &Sample) -> Result<Area> {
    let rings: Vec<Ring> = s
        .tris
        .iter()
        .map(|(_, _, [a, b, c])| {
            let r = vec![[a.x, a.y], [b.x, b.y], [c.x, c.y]];
            if signed_area(&r) < 0.0 { vec![[a.x, a.y], [c.x, c.y], [b.x, b.y]] } else { r }
        })
        .filter(|r| signed_area(r).abs() > 1e-12)
        .collect();
    Area::union_of(&rings)
}

/// Read the machining features of `body`, cut from the top (+Z).
pub fn read_part(body: &Body) -> Result<PartFeatures> {
    let nf = body.face_count();
    if nf == 0 || nf > MAX_FACES {
        return Err(CamError::Invalid(format!("a part needs 1 to {MAX_FACES} faces; this one has {nf}")));
    }
    if body.is_mesh() {
        return Err(CamError::Unsupported("toolpaths from a mesh body: convert it to a solid first (mesh.convert)".into()));
    }
    let size = body.size();
    let tol = (size * 1e-6).max(1e-6);
    let mesh_tol = (size * 2e-5).clamp(0.001, 0.01);
    let mesh = body.mesh(&solidcraft_kernel::MeshTolerance::chord(mesh_tol))?;
    let samples = samples(&mesh, nf);
    let top_z = samples.iter().map(|s| s.zmax).fold(f64::NEG_INFINITY, f64::max);
    let bottom_z = samples.iter().map(|s| s.zmin).fold(f64::INFINITY, f64::min);
    if !(top_z.is_finite() && bottom_z.is_finite() && top_z - bottom_z > tol) {
        return Err(CamError::Invalid("the part has no height".into()));
    }

    let mut floors = Vec::new();
    let mut rounds: Vec<Round> = Vec::new();
    let mut sloped: Vec<(usize, f64)> = Vec::new(); // face, angle from horizontal (rad)
    let mut bottoms: Vec<Area> = Vec::new();
    let mut unsupported = Vec::new();
    let note = |face: usize, surface: &'static str, reason: &str| FaceNote { face, surface, reason: reason.into() };

    for (face, s) in samples.iter().enumerate() {
        if s.tris.is_empty() {
            continue;
        }
        let Some(surface) = face_surface(body, face) else {
            unsupported.push(note(face, "freeform", "not a plane, cylinder or cone: needs 3D finishing (not supported yet)"));
            continue;
        };
        match surface {
            FaceSurface::Plane { normal, .. } => {
                let n = normal.vec();
                if n.z > 1.0 - ANGLE_TOL {
                    floors.push(floor(body, &mesh, face, s, top_z, tol)?);
                } else if n.z < -1.0 + ANGLE_TOL {
                    if (s.zmax - bottom_z).abs() > tol {
                        unsupported.push(note(face, "plane", "faces down above the bottom: an undercut a router cannot reach from the top"));
                    } else {
                        // the exact footprint: the outline of the part seen from above
                        bottoms.push(floor(body, &mesh, face, s, top_z, tol)?.region);
                    }
                } else if n.z.abs() <= ANGLE_TOL {
                    // a vertical wall: bounds the floors beside it
                } else if n.z > 0.0 {
                    sloped.push((face, n.z.clamp(-1.0, 1.0).det_acos()));
                } else {
                    unsupported.push(note(face, "plane", "slopes outward under the part: an undercut"));
                }
            }
            FaceSurface::Cylinder { origin, axis, radius } => {
                let a = axis.vec();
                if a.z.abs() < 1.0 - ANGLE_TOL {
                    unsupported.push(note(face, "cylinder", "a round face whose axis is not vertical: needs 3D finishing (not supported yet)"));
                    continue;
                }
                let c = [origin.x, origin.y];
                if concave(s, c) {
                    rounds.push((face, "cylinder", c, s.zmax, s.zmin, radius, radius, false));
                }
                // convex vertical cylinders are rounded walls: bounds of the floors
            }
            FaceSurface::Cone { apex, axis, half_angle } => {
                let a = axis.vec();
                if a.z.abs() < 1.0 - ANGLE_TOL {
                    unsupported.push(note(face, "cone", "a cone whose axis is not vertical: needs 3D finishing (not supported yet)"));
                    continue;
                }
                let c = [apex.x, apex.y];
                let r = |z: f64| (z - apex.z).abs() * half_angle.det_tan();
                let (rt, rb) = (r(s.zmax), r(s.zmin));
                if faces_down(s) {
                    unsupported.push(note(face, "cone", "faces partly downward: an undercut a router cannot reach from the top"));
                } else if concave(s, c) {
                    rounds.push((face, "cone", c, s.zmax, s.zmin, rt, rb, false));
                } else {
                    // a chamfer round a corner of an outline or opening
                    sloped.push((face, std::f64::consts::FRAC_PI_2 - half_angle));
                }
            }
            FaceSurface::Sphere { .. } => unsupported.push(note(face, "sphere", "needs 3D finishing with a ball mill (not supported yet)")),
            FaceSurface::Torus { .. } => unsupported.push(note(face, "torus", "a rounded edge: needs 3D finishing (not supported yet)")),
        }
    }

    // The kernel may split one round surface into several faces (a cylinder into two halves):
    // join faces of one kind, axis, radii and height range, then ask whether they go all the
    // way round. A round surface that doesn't is a corner of a pocket or opening (a cylinder,
    // bounding the floors beside it) or a chamfer round such a corner (a cone).
    let same = |a: &Round, b: &Round| {
        a.1 == b.1
            && (a.2[0] - b.2[0]).det_hypot(a.2[1] - b.2[1]) <= tol * 100.0
            && (a.3 - b.3).abs() <= tol * 10.0
            && (a.4 - b.4).abs() <= tol * 10.0
            && (a.5 - b.5).abs() <= tol * 10.0
            && (a.6 - b.6).abs() <= tol * 10.0
    };
    let mut groups: Vec<Vec<Round>> = Vec::new();
    for r in rounds {
        match groups.iter_mut().find(|g| g.first().is_some_and(|f| same(f, &r))) {
            Some(g) => g.push(r),
            None => groups.push(vec![r]),
        }
    }
    let mut rounds: Vec<Round> = Vec::new();
    for g in groups {
        let Some(first) = g.first().copied() else { continue };
        let faces = g.iter().filter_map(|r| samples.get(r.0)).map(|s| s.points.as_slice());
        if full_turn(faces, first.2) {
            rounds.extend(g.into_iter().map(|mut r| {
                r.7 = true;
                r
            }));
        } else if first.1 == "cone" {
            for r in g {
                if let Some(FaceSurface::Cone { half_angle, .. }) = face_surface(body, r.0) {
                    sloped.push((r.0, std::f64::consts::FRAC_PI_2 - half_angle));
                }
            }
        }
    }
    let holes = hole_stacks(&rounds, bottom_z, tol);
    for f in &mut floors {
        f.in_hole = !f.top && holes.iter().any(|h| floor_in_hole(f, h, tol));
    }

    // The part seen from above. Without undercuts every column of material stands on the bottom
    // face, so the bottom faces' exact outlines are the part's footprint (floors added for parts
    // that don't sit flat). The mesh shadows of sloped faces and cones only draw the chamfer
    // bands, or widen the footprint where an undercut overhangs it.
    let mut silhouette = Area::empty();
    for b in &bottoms {
        silhouette = silhouette.union(b)?;
    }
    let bottom_area = silhouette.area();
    for f in &floors {
        silhouette = silhouette.union(&f.region)?;
    }
    let overhangs = !unsupported.is_empty();
    let mut chamfer_faces = Vec::new();
    for (face, angle) in &sloped {
        if let Some(s) = samples.get(*face) {
            let sh = shadow(s)?;
            if overhangs {
                silhouette = silhouette.union(&sh)?;
            }
            chamfer_faces.push((*face, *angle, s.zmax, s.zmin, sh));
        }
    }
    let outline = Area::union_of(&silhouette.shapes.iter().filter_map(|s| s.first().cloned()).collect::<Vec<_>>())?;
    let chamfers = chamfer_bands(chamfer_faces, &outline, mesh_tol)?;

    // Through openings that are not round holes.
    let mut cutouts = Vec::new();
    for ring in silhouette.shapes.iter().flat_map(|s| s.iter().skip(1)) {
        let area = -signed_area(ring);
        let b = ring_bounds(ring);
        let c = [(b[0][0] + b[1][0]) / 2.0, (b[0][1] + b[1][1]) / 2.0];
        let round = holes.iter().any(|h| h.through && (h.center[0] - c[0]).det_hypot(h.center[1] - c[1]) < (h.diameter * 1e-3).max(tol * 10.0));
        if !round {
            cutouts.push(Cutout { area, bounds: b, ring: ring.clone() });
        }
    }

    let bounds = silhouette.bounds().map(|(lo, hi)| [lo, hi]).unwrap_or([[0.0; 2]; 2]);
    Ok(PartFeatures {
        top_z,
        bottom_z,
        bounds,
        silhouette_area: silhouette.area(),
        outline_area: outline.area(),
        bottom_area,
        floors,
        holes,
        chamfers,
        cutouts,
        unsupported,
        silhouette,
        outline,
    })
}

fn ring_bounds(r: &Ring) -> [[f64; 2]; 2] {
    r.iter()
        .fold([[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]], |[lo, hi], p| [[lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]])
}

/// An upward flat face and its exact outline.
fn floor(body: &Body, mesh: &Mesh, face: usize, s: &Sample, top_z: f64, tol: f64) -> Result<Floor> {
    let z = (s.zmin + s.zmax) / 2.0;
    let plane = Plane::new(Vec3::new(0.0, 0.0, z), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0))
        .ok_or_else(|| CamError::Geometry("floor plane".into()))?;
    let f = u32::try_from(face).map_err(|_| CamError::Invalid("face index".into()))?;
    let idx: Vec<usize> = mesh.edge_faces.iter().enumerate().filter(|(_, fs)| fs.contains(&f)).map(|(i, _)| i).collect();
    let exact = body.planar_edges(&plane, &idx);
    // Each edge as a polyline: exact where the kernel reads it, else the mesh's own polyline.
    let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
    for (i, segs) in idx.iter().zip(exact) {
        // lines and arcs exactly; an edge with a free-form piece as the mesh draws it
        let exact: Option<Vec<[f64; 2]>> = segs.and_then(|segs| {
            segs.iter()
                .map(|piece| match piece {
                    solidcraft_kernel::PlanarPiece::Seg(seg) => {
                        Some(seg.polyline(AREA_TOL).into_iter().map(|p: Vec2| [p.x, p.y]).collect::<Vec<_>>())
                    }
                    solidcraft_kernel::PlanarPiece::Spline(_) => None,
                })
                .collect::<Option<Vec<_>>>()
                .map(|v| v.concat())
        });
        let pts: Vec<[f64; 2]> = exact.unwrap_or_else(|| mesh.edges.get(*i).map(|e| e.iter().map(|p| [p.x, p.y]).collect()).unwrap_or_default());
        if pts.len() >= 2 {
            pieces.push(pts);
        }
    }
    let rings = chain(pieces, tol.max(1e-5));
    let region = Area::from_rings(&rings)?;
    let bounds = region.bounds().map(|(lo, hi)| [lo, hi]).unwrap_or([[0.0; 2]; 2]);
    Ok(Floor { face, z, area: region.area(), bounds, top: (z - top_z).abs() <= tol, in_hole: false, region })
}

/// Joins polylines end to end into closed rings.
fn chain(mut pieces: Vec<Vec<[f64; 2]>>, tol: f64) -> Vec<Ring> {
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).det_hypot(a[1] - b[1]) <= tol;
    let mut rings = Vec::new();
    let mut guard = 0usize;
    while let Some(mut ring) = pieces.pop() {
        loop {
            guard += 1;
            if guard > 1_000_000 {
                return rings;
            }
            let (Some(&first), Some(&last)) = (ring.first(), ring.last()) else { break };
            if ring.len() > 2 && near(first, last) {
                ring.pop();
                rings.push(ring);
                break;
            }
            let next = pieces.iter().position(|p| p.first().is_some_and(|q| near(*q, last)) || p.last().is_some_and(|q| near(*q, last)));
            let Some(i) = next else { break };
            let mut p = pieces.swap_remove(i);
            if !p.first().is_some_and(|q| near(*q, last)) {
                p.reverse();
            }
            ring.extend(p.into_iter().skip(1));
        }
    }
    rings
}

/// Concave full round faces grouped by axis into stacks, top down.
fn hole_stacks(rounds: &[Round], bottom_z: f64, tol: f64) -> Vec<HoleStack> {
    let mut stacks: Vec<HoleStack> = Vec::new();
    for &(_, kind, c, zt, zb, rt, rb, _) in rounds.iter().filter(|r| r.7) {
        let step = HoleStep { kind, z_top: zt, z_bottom: zb, r_top: rt, r_bottom: rb };
        let same_step = |t: &HoleStep| {
            t.kind == step.kind
                && (t.z_top - step.z_top).abs() <= tol * 10.0
                && (t.z_bottom - step.z_bottom).abs() <= tol * 10.0
                && (t.r_top - step.r_top).abs() <= tol * 10.0
        };
        match stacks.iter_mut().find(|s| (s.center[0] - c[0]).det_hypot(s.center[1] - c[1]) <= tol * 100.0) {
            Some(s) if s.steps.iter().any(same_step) => {}
            Some(s) => s.steps.push(step),
            None => stacks.push(HoleStack { center: c, kind: "hole", through: false, z_top: zt, z_bottom: zb, diameter: 0.0, steps: vec![step] }),
        }
    }
    for s in &mut stacks {
        s.steps.sort_by(|a, b| b.z_top.total_cmp(&a.z_top));
        s.z_top = s.steps.iter().map(|t| t.z_top).fold(f64::NEG_INFINITY, f64::max);
        s.z_bottom = s.steps.iter().map(|t| t.z_bottom).fold(f64::INFINITY, f64::min);
        s.through = (s.z_bottom - bottom_z).abs() <= tol * 10.0;
        s.diameter = 2.0 * s.steps.iter().map(|t| t.r_top.min(t.r_bottom)).fold(f64::INFINITY, f64::min);
        let cyl: Vec<&HoleStep> = s.steps.iter().filter(|t| t.kind == "cylinder").collect();
        let cone_on_top = s.steps.first().is_some_and(|t| t.kind == "cone");
        s.kind = match (cyl.len(), cone_on_top, s.steps.len()) {
            (1, false, 1) => "hole",
            (1, true, 2) => "countersink",
            (2, false, 2) if cyl.first().zip(cyl.get(1)).is_some_and(|(a, b)| a.r_top > b.r_top) => "counterbore",
            _ => "stepped",
        };
    }
    stacks.sort_by(|a, b| a.center[0].total_cmp(&b.center[0]).then(a.center[1].total_cmp(&b.center[1])));
    stacks
}

/// Is the floor the seat of a step in the stack: inside the stack's widest circle?
fn floor_in_hole(f: &Floor, h: &HoleStack, tol: f64) -> bool {
    let r = h.steps.iter().map(|t| t.r_top.max(t.r_bottom)).fold(0.0, f64::max);
    f.z < h.z_top + tol && f.z > h.z_bottom - tol && {
        let [lo, hi] = f.bounds;
        [lo, hi, [lo[0], hi[1]], [hi[0], lo[1]]]
            .iter()
            .all(|p| (p[0] - h.center[0]).det_hypot(p[1] - h.center[1]) <= r * std::f64::consts::SQRT_2 + tol)
    }
}

/// Sloped faces joined into bands (connected shadows of one height range and angle).
fn chamfer_bands(faces: Vec<(usize, f64, f64, f64, Area)>, outline: &Area, mesh_tol: f64) -> Result<Vec<Chamfer>> {
    let tol = mesh_tol;
    // Faces of one height range and angle whose shadows touch belong to one band: join them
    // into connected groups (union-find), whatever order they come in.
    let n = faces.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        let mut guard = 0;
        while let Some(&p) = parent.get(i) {
            if p == i || guard > parent.len() {
                break;
            }
            i = p;
            guard += 1;
        }
        i
    }
    let grown: Vec<Option<Area>> = faces.iter().map(|f| f.4.offset(tol * 10.0, 0.01).ok()).collect();
    for i in 0..n {
        for j in (i + 1)..n {
            let (Some(a), Some(b), Some(ga)) = (faces.get(i), faces.get(j), grown.get(i).and_then(Option::as_ref)) else { continue };
            let same = (a.2 - b.2).abs() <= tol * 10.0 && (a.3 - b.3).abs() <= tol * 10.0 && (a.1 - b.1).abs() < 1e-6;
            if same && ga.intersection(&b.4).is_ok_and(|x| !x.is_empty()) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                if let Some(slot) = parent.get_mut(ri) {
                    *slot = rj;
                }
            }
        }
    }
    let mut groups: Vec<(usize, Chamfer)> = Vec::new();
    for (i, (face, angle, zt, zb, sh)) in faces.into_iter().enumerate() {
        let r = root(&mut parent, i);
        match groups.iter_mut().find(|(g, _)| *g == r) {
            Some((_, c)) => {
                c.region = c.region.union(&sh)?;
                c.faces.push(face);
            }
            None => groups.push((
                r,
                Chamfer {
                    z_top: zt,
                    z_bottom: zb,
                    width: (zt - zb) / angle.det_tan().max(1e-9),
                    angle_deg: round_to(angle.to_degrees(), 1e-6),
                    on: "opening",
                    faces: vec![face],
                    region: sh,
                },
            )),
        }
    }
    let mut bands: Vec<Chamfer> = groups.into_iter().map(|(_, c)| c).collect();
    // A band whose outer edge is the part's outline runs round the outside: its shadow reaches
    // the outline's bounds on every side (to within the mesh's chords).
    if let Some((lo, hi)) = outline.bounds() {
        for c in &mut bands {
            if let Some((blo, bhi)) = c.region.bounds() {
                let reach = mesh_tol * 2.0 + 1e-6;
                if [blo[0] - lo[0], blo[1] - lo[1], hi[0] - bhi[0], hi[1] - bhi[1]].iter().all(|d| d.abs() <= reach) {
                    c.on = "outline";
                }
            }
        }
    }
    Ok(bands)
}

/// `body` turned so that its `up` axis points up (the machining direction): a quarter or half
/// turn about X or Y.
pub fn turned(body: &Body, up: Up) -> Result<Body> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let (axis, angle) = match up {
        Up::PlusZ => return Ok(body.clone()),
        Up::MinusZ => (Vec3::new(1.0, 0.0, 0.0), PI),
        // a quarter turn about Y takes +X to +Z the clockwise way round
        Up::PlusX => (Vec3::new(0.0, 1.0, 0.0), -FRAC_PI_2),
        Up::MinusX => (Vec3::new(0.0, 1.0, 0.0), FRAC_PI_2),
        Up::PlusY => (Vec3::new(1.0, 0.0, 0.0), FRAC_PI_2),
        Up::MinusY => (Vec3::new(1.0, 0.0, 0.0), -FRAC_PI_2),
    };
    Ok(solidcraft_kernel::transform(body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0), axis, angle)?)
}

/// The part turned as `orient` says, with its features: a given axis up, or (`auto`) the best of
/// the six: one that fits a sheet `thickness` thick, then with the fewest faces a router cannot
/// reach from the top, then resting on the most flat bottom (what the vacuum holds), then the
/// first of +Z, −Z, +X, −X, +Y, −Y (as modelled first).
pub fn oriented(body: &Body, orient: crate::job::Orient, thickness: f64) -> Result<(Up, Body, PartFeatures)> {
    let ups: Vec<Up> = match orient.up() {
        None => vec![Up::PlusZ, Up::MinusZ, Up::PlusX, Up::MinusX, Up::PlusY, Up::MinusY],
        Some(up) => vec![up],
    };
    let mut best: Option<(Up, Body, PartFeatures)> = None;
    let mut last_err = None;
    for up in ups {
        let b = turned(body, up)?;
        let f = match read_part(&b) {
            Ok(f) => f,
            Err(e) => {
                last_err = Some(e);
                continue;
            }
        };
        let better = match &best {
            None => true,
            Some((_, _, g)) => {
                let fits = |f: &PartFeatures| f.top_z - f.bottom_z <= thickness + 1e-6;
                let same = |a: f64, b: f64| (a - b).abs() <= 1e-6 * a.abs().max(b.abs()) + 1e-6;
                (fits(&f), std::cmp::Reverse(f.unsupported.len())) > (fits(g), std::cmp::Reverse(g.unsupported.len()))
                    || ((fits(&f), f.unsupported.len()) == (fits(g), g.unsupported.len())
                        && !same(f.bottom_area, g.bottom_area)
                        && f.bottom_area > g.bottom_area)
            }
        };
        if better {
            best = Some((up, b, f));
        }
    }
    best.ok_or_else(|| last_err.unwrap_or_else(|| CamError::Geometry("no orientation could be read".into())))
}
