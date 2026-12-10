//! Wavefront OBJ loading + smooth normals.
//!
//! Parses the bundled tri-only models, V-flips UVs, welds on exact
//! `(position, uv)` corners, and recomputes smooth normals (zero on
//! degenerate tris). File normals are ignored.

use glam::{UVec3, Vec2, Vec3};
use rustc_hash::FxHashMap;

/// Indexed OBJ mesh: welded corners + triangles + smooth normals.
pub struct ObjMesh {
    /// Welded positions (obj units = uu for our customs).
    pub verts: Vec<Vec3>,
    /// Welded UVs (V-flipped at parse).
    pub uvs: Vec<Vec2>,
    /// Triangles over `verts`.
    pub indices: Vec<u32>,
    /// Smooth per-vertex normals (unit, or zero on degenerate tris).
    pub normals: Vec<Vec3>,
    /// Pre-weld soup corner count (weld-win denominator).
    pub soup_corners: usize,
}

impl ObjMesh {
    pub(crate) fn sphere(radius: f32) -> Self {
        const RINGS: u32 = 24;
        const SIDES: u32 = 48;
        let vertex_count = ((RINGS + 1) * SIDES) as usize;
        let mut normals = Vec::with_capacity(vertex_count);
        let mut indices = Vec::with_capacity((RINGS * SIDES * 6) as usize);
        for ring in 0..=RINGS {
            let (sin_theta, cos_theta) =
                (std::f32::consts::PI * ring as f32 / RINGS as f32).sin_cos();
            for side in 0..SIDES {
                let (sin_phi, cos_phi) =
                    (std::f32::consts::TAU * side as f32 / SIDES as f32).sin_cos();
                normals.push(Vec3::new(
                    sin_theta * cos_phi,
                    sin_theta * sin_phi,
                    cos_theta,
                ));
                if ring < RINGS {
                    let a = ring * SIDES + side;
                    let b = ring * SIDES + (side + 1) % SIDES;
                    indices.extend_from_slice(&[a, a + SIDES, b, b, a + SIDES, b + SIDES]);
                }
            }
        }
        Self {
            verts: normals.iter().map(|normal| normal * radius).collect(),
            uvs: vec![Vec2::ZERO; vertex_count],
            soup_corners: indices.len(),
            indices,
            normals,
        }
    }

    /// Creates a Snowday puck with a 91.25 uu base radius and the simulation height.
    /// The sidewall has radial normals. The caps have flat normals.
    pub fn puck() -> Self {
        let sides = 32usize;
        let half_height = rocketsim::consts::snowday::PUCK_HEIGHT * 0.5;
        let mut verts = Vec::with_capacity(sides * 10);
        let mut uvs = Vec::with_capacity(verts.capacity());
        let mut normals = Vec::with_capacity(verts.capacity());
        let mut indices = Vec::with_capacity(sides * 12);
        for i in 0..sides {
            let a0 = std::f32::consts::TAU * i as f32 / sides as f32;
            let a1 = std::f32::consts::TAU * (i + 1) as f32 / sides as f32;
            let p0 = Vec3::new(a0.cos() * 91.25, a0.sin() * 91.25, 0.0);
            let p1 = Vec3::new(a1.cos() * 91.25, a1.sin() * 91.25, 0.0);
            let base = verts.len() as u32;
            verts.extend_from_slice(&[
                Vec3::new(p0.x, p0.y, -half_height),
                Vec3::new(p1.x, p1.y, -half_height),
                Vec3::new(p1.x, p1.y, half_height),
                Vec3::new(p0.x, p0.y, half_height),
            ]);
            let (n0, n1) = (p0.normalize(), p1.normalize());
            normals.extend_from_slice(&[n0, n1, n1, n0]);
            uvs.extend_from_slice(&[Vec2::ZERO; 4]);
            indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
            let top = verts.len() as u32;
            verts.extend_from_slice(&[
                Vec3::new(0.0, 0.0, half_height),
                Vec3::new(p0.x, p0.y, half_height),
                Vec3::new(p1.x, p1.y, half_height),
            ]);
            normals.extend_from_slice(&[Vec3::Z; 3]);
            uvs.extend_from_slice(&[Vec2::ZERO; 3]);
            indices.extend_from_slice(&[top, top + 1, top + 2]);
            let bottom = verts.len() as u32;
            verts.extend_from_slice(&[
                Vec3::new(0.0, 0.0, -half_height),
                Vec3::new(p1.x, p1.y, -half_height),
                Vec3::new(p0.x, p0.y, -half_height),
            ]);
            normals.extend_from_slice(&[Vec3::NEG_Z; 3]);
            uvs.extend_from_slice(&[Vec2::ZERO; 3]);
            indices.extend_from_slice(&[bottom, bottom + 1, bottom + 2]);
        }
        let soup_corners = indices.len();
        Self {
            verts,
            uvs,
            indices,
            normals,
            soup_corners,
        }
    }

    /// Parses + welds + smooths. Panics on malformed input (assets are
    /// fixed at build time: fail fast, never half-load).
    pub fn load(obj_str: &str) -> Self {
        let mut positions = Vec::new();
        let mut uvs = Vec::new();
        // (pos_idx, uv_idx) soup corners; normal indices are ignored.
        let mut soup: Vec<(u32, u32)> = Vec::new();

        // Reads "34/102/83" into 0-based (pos, uv, normal) indices.
        fn read_tri_indices(s: &str) -> UVec3 {
            let split: Vec<&str> = s.split('/').collect();
            assert_eq!(split.len(), 3, "invalid tri indices: \"{s}\"");
            let vals: Vec<u32> = split
                .iter()
                .map(|part| part.parse::<u32>().expect("non-numeric index"))
                .collect();
            UVec3::from_array(vals.try_into().unwrap()) - 1 // OBJ is 1-based
        }

        for line in obj_str.lines() {
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.is_empty() {
                continue;
            }
            match parts[0] {
                "v" => {
                    assert_eq!(parts.len(), 4, "invalid vertex: \"{line}\"");
                    positions.push(Vec3::new(
                        parts[1].parse().expect("bad float"),
                        parts[2].parse().expect("bad float"),
                        parts[3].parse().expect("bad float"),
                    ));
                }
                "vt" => {
                    assert_eq!(parts.len(), 3, "invalid uv: \"{line}\"");
                    let u: f32 = parts[1].parse().expect("bad float");
                    let v: f32 = parts[2].parse().expect("bad float");
                    // OBJ V points up; GL textures point down.
                    uvs.push(Vec2::new(u, 1.0 - v));
                }
                "vn" => {} // ignored: normals are recomputed smooth
                "f" => {
                    assert_eq!(parts.len(), 4, "non-triangle face: \"{line}\"");
                    for part in &parts[1..] {
                        let idx = read_tri_indices(part);
                        soup.push((idx[0], idx[1]));
                    }
                }
                _ => {}
            }
        }
        assert!(!positions.is_empty(), "obj has no verts");
        assert!(!uvs.is_empty(), "obj has no uvs");
        assert!(!soup.is_empty(), "obj has no faces");

        let soup_corners = soup.len();
        let mut uniq_verts = Vec::new();
        let mut uniq_uvs = Vec::new();
        let mut vert_index = FxHashMap::default();
        let mut indices = Vec::with_capacity(soup.len());
        for (pi, ti) in soup {
            let key = (pi, ti);
            if let Some(&idx) = vert_index.get(&key) {
                indices.push(idx);
            } else {
                assert!(
                    uniq_verts.len() < u32::MAX as usize,
                    "obj vertex count exceeds u32 range"
                );
                let idx = uniq_verts.len() as u32;
                uniq_verts.push(positions[pi as usize]);
                uniq_uvs.push(uvs[ti as usize]);
                vert_index.insert(key, idx);
                indices.push(idx);
            }
        }

        let normals = smooth_normals(&uniq_verts, &indices);
        Self {
            verts: uniq_verts,
            uvs: uniq_uvs,
            indices,
            normals,
            soup_corners,
        }
    }
}

/// Smooth per-vertex normals: face normals summed per corner, then
/// normalized (zero on degenerate tris).
pub fn smooth_normals(verts: &[Vec3], indices: &[u32]) -> Vec<Vec3> {
    assert_eq!(indices.len() % 3, 0);
    let mut acc = vec![Vec3::ZERO; verts.len()];
    for tri in indices.chunks(3) {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let (a, b, c) = (verts[ia], verts[ib], verts[ic]);
        let n = (b - a).cross(c - a);
        let n = if n.length_squared() > 1e-12 {
            n.normalize()
        } else {
            Vec3::ZERO
        };
        acc[ia] += n;
        acc[ib] += n;
        acc[ic] += n;
    }
    acc.into_iter()
        .map(|n| {
            if n.length_squared() > 1e-12 {
                n.normalize()
            } else {
                Vec3::ZERO
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_sanity(mesh: &ObjMesh, label: &str) {
        assert_eq!(mesh.indices.len() % 3, 0, "{label}: index count");
        assert!(!mesh.verts.is_empty(), "{label}: no verts");
        assert_eq!(mesh.verts.len(), mesh.uvs.len(), "{label}: vert/uv");
        assert_eq!(mesh.verts.len(), mesh.normals.len(), "{label}: vert/normal");
        for &i in &mesh.indices {
            assert!((i as usize) < mesh.verts.len(), "{label}: index range");
        }
        for (v, n) in mesh.verts.iter().zip(mesh.normals.iter()) {
            assert!(v.is_finite(), "{label}: non-finite vert");
            let len = n.length();
            assert!(
                len < 1e-6 || (len - 1.0).abs() < 1e-4,
                "{label}: normal not unit-or-zero ({len})"
            );
        }
        assert!(
            mesh.soup_corners >= mesh.verts.len(),
            "{label}: weld grew verts?"
        );
    }

    #[test]
    fn bundled_models_load() {
        let ball = ObjMesh::load(include_str!("../models/ball.obj"));
        check_sanity(&ball, "ball");
        // Ball is a smooth closed solid: weld must merge shared corners and
        // nearly every normal must be unit (no degenerate tris).
        assert!(
            ball.verts.len() < ball.soup_corners,
            "ball weld did nothing"
        );
        let unit = ball.normals.iter().filter(|n| n.length() > 0.5).count();
        assert!(unit * 100 / ball.normals.len() > 95);
        for (label, obj) in [
            ("octane", include_str!("../models/car_octane.obj")),
            ("dominus", include_str!("../models/car_dominus.obj")),
            ("breakout", include_str!("../models/car_breakout.obj")),
            ("merc", include_str!("../models/car_merc.obj")),
        ] {
            check_sanity(&ObjMesh::load(obj), label);
        }
    }

    #[test]
    fn puck_smooths_the_sidewall_without_changing_the_triangle_budget() {
        let puck = ObjMesh::puck();
        check_sanity(&puck, "puck");
        assert_eq!(puck.indices.len() / 3, 128);
        for tri in puck.indices.chunks_exact(3) {
            let [a, b, c] = [tri[0], tri[1], tri[2]].map(|i| puck.verts[i as usize]);
            let face_normal = (b - a).cross(c - a).normalize();
            for &index in tri {
                let normal = puck.normals[index as usize];
                let expected = if face_normal.z.abs() > 0.5 {
                    Vec3::Z * face_normal.z.signum()
                } else {
                    let p = puck.verts[index as usize];
                    Vec3::new(p.x, p.y, 0.0).normalize()
                };
                assert!(normal.abs_diff_eq(expected, 1e-6));
            }
        }
    }

    #[test]
    fn parser_flips_uv_and_rejects_quad_faces() {
        let mesh = ObjMesh::load("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.25 0.25\nf 1/1/1 2/1/1 3/1/1\n");
        assert_eq!(mesh.uvs[0], Vec2::new(0.25, 0.75));

        let quad = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            ObjMesh::load(
                "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nf 1/1/1 2/1/1 3/1/1 4/1/1\n",
            );
        }));
        let err = quad.expect_err("quad face must be rejected");
        let msg = err
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| err.downcast_ref::<&str>().map(|s| (*s).to_string()))
            .unwrap_or_default();
        assert!(msg.contains("non-triangle face"), "{msg}");
    }
}
