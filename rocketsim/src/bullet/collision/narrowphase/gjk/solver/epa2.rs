use arrayvec::ArrayVec;
use glam::{Mat3A, Vec3A};

use super::{Gjk, GjkSimplex};
use crate::bullet::linear_math::cross_unfused;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EpaStatus {
    Valid,
    Degenerated,
    NonConvex,
    InvalidHull,
    OutOfFaces,
    OutOfVertices,
    AccuracyReached,
    FallBack,
    Failed,
}

#[derive(Clone, Copy, Debug)]
pub struct EpaVertex {
    pub w: Vec3A,
    pub d: Vec3A,
}

#[derive(Clone, Copy, Debug)]
pub struct EpaFace {
    pub n: Vec3A,
    pub d: f32,
    distance_squared: f32,
    pub indices: [usize; 3],
    pub adj: [Option<usize>; 3],
    pub edge: [u8; 3],
    pub prev: Option<usize>,
    pub next: Option<usize>,
    pub pass: u8,
}

impl EpaFace {
    pub const fn new() -> Self {
        Self {
            n: Vec3A::ZERO,
            d: 0.0,
            distance_squared: 0.0,
            indices: [0; 3],
            adj: [None; 3],
            edge: [0; 3],
            prev: None,
            next: None,
            pass: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EpaList {
    pub root: Option<usize>,
    pub count: usize,
}

impl EpaList {
    pub const fn new() -> Self {
        Self {
            root: None,
            count: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct EpaHorizon {
    cf: Option<usize>,
    ff: Option<usize>,
    nf: usize,
}

impl EpaHorizon {
    const fn new() -> Self {
        Self {
            cf: None,
            ff: None,
            nf: 0,
        }
    }
}

/// EPA scratch space for one query.
pub struct Epa2 {
    pub result: GjkSimplex,
    pub normal: Vec3A,
    pub depth: f32,
    pub sv_store: ArrayVec<EpaVertex, { Self::STORE_VERTICES }>,
    fc_store: ArrayVec<EpaFace, { Self::MAX_FACES }>,
    hull: EpaList,
    recycled_face: Option<usize>,
}

impl Epa2 {
    /// This is the expansion budget.
    pub const MAX_VERTICES: usize = 64;
    const MAX_ITERATIONS: usize = 255;

    const ACCURACY: f32 = 1.0e-4;
    const PLANE_EPS: f32 = 1.0e-5;

    pub const TETRA_VERTICES: usize = 4;
    pub const STORE_VERTICES: usize = Self::MAX_VERTICES + Self::TETRA_VERTICES;
    pub const MAX_FACES: usize = Self::MAX_VERTICES * 2;

    pub const fn new() -> Self {
        Self {
            result: GjkSimplex::new(),
            normal: Vec3A::ZERO,
            depth: 0.0,
            sv_store: ArrayVec::new_const(),
            fc_store: ArrayVec::new_const(),
            hull: EpaList::new(),
            recycled_face: None,
        }
    }

    fn allocate_face(&mut self) -> Option<usize> {
        // Reuse retired slots before taking new slots, as in the original face stock.
        let index = if let Some(index) = self.recycled_face {
            self.recycled_face = self.fc_store[index].next;
            index
        } else {
            let index = self.fc_store.len();
            self.fc_store.try_push(EpaFace::new()).ok()?;
            index
        };
        Self::append(&mut self.hull, &mut self.fc_store, index);
        Some(index)
    }

    fn recycle_face(&mut self, index: usize) {
        Self::remove(&mut self.hull, &mut self.fc_store, index);
        self.fc_store[index].next = self.recycled_face;
        self.recycled_face = Some(index);
    }

    fn append(list: &mut EpaList, faces: &mut [EpaFace], face_idx: usize) {
        let face = &mut faces[face_idx];
        face.prev = None;
        face.next = list.root;
        if let Some(root) = list.root {
            faces[root].prev = Some(face_idx);
        }
        list.root = Some(face_idx);
        list.count += 1;
    }

    fn remove(list: &mut EpaList, faces: &mut [EpaFace], face_idx: usize) {
        let (prev, next) = {
            let face = &faces[face_idx];
            (face.prev, face.next)
        };

        if let Some(next) = next {
            faces[next].prev = prev;
        }
        if let Some(prev) = prev {
            faces[prev].next = next;
        }
        if list.root == Some(face_idx) {
            list.root = next;
        }

        let face = &mut faces[face_idx];
        face.prev = None;
        face.next = None;
        list.count -= 1;
    }

    fn bind(&mut self, fa: usize, ea: usize, fb: usize, eb: usize) {
        self.fc_store[fa].edge[ea] = eb as u8;
        self.fc_store[fa].adj[ea] = Some(fb);
        self.fc_store[fb].edge[eb] = ea as u8;
        self.fc_store[fb].adj[eb] = Some(fa);
    }

    fn get_edge_dist(&self, face_n: Vec3A, a_idx: usize, b_idx: usize, dist: &mut f32) -> bool {
        let a = self.sv_store[a_idx];
        let b = self.sv_store[b_idx];

        let ba = b.w - a.w;
        let n_ab = cross_unfused(ba, face_n);
        let a_dot_nab = a.w.dot(n_ab);

        if a_dot_nab < 0.0 {
            let ba_l2 = ba.length_squared();
            let a_dot_ba = a.w.dot(ba);
            let b_dot_ba = b.w.dot(ba);

            if a_dot_ba > 0.0 {
                *dist = a.w.length();
            } else if b_dot_ba < 0.0 {
                *dist = b.w.length();
            } else {
                let a_dot_b = a.w.dot(b.w);
                let value =
                    (a.w.length_squared() * b.w.length_squared() - a_dot_b * a_dot_b) / ba_l2;
                *dist = value.max(0.0).sqrt();
            }

            return true;
        }

        false
    }

    fn new_face(
        &mut self,
        a_idx: usize,
        b_idx: usize,
        c_idx: usize,
        status: &mut EpaStatus,
    ) -> Option<usize> {
        let Some(face_idx) = self.allocate_face() else {
            *status = EpaStatus::OutOfFaces;
            return None;
        };

        let a = self.sv_store[a_idx];
        let b = self.sv_store[b_idx];
        let c = self.sv_store[c_idx];

        let n = cross_unfused(b.w - a.w, c.w - a.w);
        let l = n.length();
        if l > Self::ACCURACY {
            let mut dist = 0.0;
            if !(self.get_edge_dist(n, a_idx, b_idx, &mut dist)
                || self.get_edge_dist(n, b_idx, c_idx, &mut dist)
                || self.get_edge_dist(n, c_idx, a_idx, &mut dist))
            {
                dist = a.w.dot(n) / l;
            }

            let face = &mut self.fc_store[face_idx];
            face.pass = 0;
            face.indices = [a_idx, b_idx, c_idx];
            face.adj = [None, None, None];
            face.edge = [0, 0, 0];
            face.n = n * (1.0 / l);
            face.d = dist;
            face.distance_squared = dist * dist;

            if face.d >= -Self::PLANE_EPS {
                return Some(face_idx);
            }

            *status = EpaStatus::NonConvex;
        } else {
            *status = EpaStatus::Degenerated;
        }

        self.recycle_face(face_idx);
        None
    }

    /// `newface(..., true)`. A failure makes the caller use the fallback.
    fn new_face_forced(&mut self, a_idx: usize, b_idx: usize, c_idx: usize) -> Option<usize> {
        let face_idx = self.allocate_face()?;

        let a = self.sv_store[a_idx];
        let b = self.sv_store[b_idx];
        let c = self.sv_store[c_idx];

        let n = cross_unfused(b.w - a.w, c.w - a.w);
        let l = n.length();

        if l > Self::ACCURACY {
            let mut dist = 0.0;
            if !(self.get_edge_dist(n, a_idx, b_idx, &mut dist)
                || self.get_edge_dist(n, b_idx, c_idx, &mut dist)
                || self.get_edge_dist(n, c_idx, a_idx, &mut dist))
            {
                dist = a.w.dot(n) / l;
            }

            let face = &mut self.fc_store[face_idx];
            face.pass = 0;
            face.indices = [a_idx, b_idx, c_idx];
            face.adj = [None, None, None];
            face.edge = [0, 0, 0];
            face.n = n * (1.0 / l);
            face.d = dist;
            face.distance_squared = dist * dist;

            return Some(face_idx);
        }

        self.recycle_face(face_idx);
        None
    }

    fn find_best(&self) -> usize {
        let mut minf = self.hull.root.unwrap();
        let mut mind = self.fc_store[minf].distance_squared;
        let mut current = self.fc_store[minf].next;

        while let Some(idx) = current {
            let sqd = self.fc_store[idx].distance_squared;
            if sqd < mind {
                minf = idx;
                mind = sqd;
            }
            current = self.fc_store[idx].next;
        }

        minf
    }

    #[allow(clippy::too_many_arguments)]
    fn expand(
        &mut self,
        pass: u8,
        w_index: usize,
        face_idx: usize,
        edge: usize,
        horizon: &mut EpaHorizon,
        status: &mut EpaStatus,
        depth: usize,
    ) -> bool {
        const I1M3: [usize; 3] = [1, 2, 0];
        const I2M3: [usize; 3] = [2, 0, 1];

        if depth >= Self::MAX_FACES {
            return false;
        }

        let face = self.fc_store[face_idx];
        if face.pass == pass {
            return false;
        }

        let e1 = I1M3[edge];
        let w = self.sv_store[w_index].w;
        if face.n.dot(w) - face.d < -Self::PLANE_EPS {
            if let Some(nf) = self.new_face(face.indices[e1], face.indices[edge], w_index, status) {
                self.bind(nf, 0, face_idx, edge);

                if let Some(cf) = horizon.cf {
                    self.bind(cf, 1, nf, 2);
                } else {
                    horizon.ff = Some(nf);
                }

                horizon.cf = Some(nf);
                horizon.nf += 1;

                return true;
            }
            return false;
        }

        let e2 = I2M3[edge];
        self.fc_store[face_idx].pass = pass;

        let adj1 = self.fc_store[face_idx].adj[e1];
        let adj2 = self.fc_store[face_idx].adj[e2];
        let edge1 = self.fc_store[face_idx].edge[e1] as usize;
        let edge2 = self.fc_store[face_idx].edge[e2] as usize;

        if let (Some(f1), Some(f2)) = (adj1, adj2) {
            if self.expand(pass, w_index, f1, edge1, horizon, status, depth + 1)
                && self.expand(pass, w_index, f2, edge2, horizon, status, depth + 1)
            {
                self.recycle_face(face_idx);
                return true;
            }
        } else {
            *status = EpaStatus::InvalidHull;
        }

        false
    }

    fn fallback(&mut self, simplex_c0: usize, guess: Vec3A) -> EpaStatus {
        self.normal = -guess;

        let nl = self.normal.length();
        if nl > 0.0 {
            self.normal *= 1.0 / nl;
        } else {
            self.normal = Vec3A::X;
        }

        self.depth = 0.0;
        self.result.rank = 1;
        self.result.c[0] = simplex_c0;
        self.result.p[0] = 1.0;

        EpaStatus::FallBack
    }

    pub fn evaluate<const ENABLE_MARGIN: bool>(&mut self, mut gjk: Gjk, guess: Vec3A) -> EpaStatus {
        let simplex_before = *gjk.simplex();
        if simplex_before.rank <= 1 || !gjk.enclose_origin::<ENABLE_MARGIN>() {
            // The fallback keeps the GJK vertex object. Copy that vertex
            // into EPA slot 0 so the witness reads the right direction.
            let [w, d] = gjk.vertex_w_d(simplex_before.c[0]);
            self.sv_store.push(EpaVertex { w, d });
            return self.fallback(0, guess);
        }

        let simplex = *gjk.simplex();
        if simplex.rank != 4 {
            let [w, d] = gjk.vertex_w_d(simplex.c[0]);
            self.sv_store.push(EpaVertex { w, d });
            return self.fallback(0, guess);
        }

        let mut sv_indices = [0, 1, 2, 3];
        self.sv_store
            .extend(gjk.simplex_w_d().map(|[w, d]| EpaVertex { w, d }));

        let w0 = self.sv_store[sv_indices[0]].w - self.sv_store[sv_indices[3]].w;
        let w1 = self.sv_store[sv_indices[1]].w - self.sv_store[sv_indices[3]].w;
        let w2 = self.sv_store[sv_indices[2]].w - self.sv_store[sv_indices[3]].w;

        if Mat3A::from_cols(w0, w1, w2).determinant() < 0.0 {
            sv_indices.swap(0, 1);
        }

        let tetra_indices = [
            (sv_indices[0], sv_indices[1], sv_indices[2]),
            (sv_indices[1], sv_indices[0], sv_indices[3]),
            (sv_indices[2], sv_indices[1], sv_indices[3]),
            (sv_indices[0], sv_indices[2], sv_indices[3]),
        ];

        let mut tetra = [0usize; 4];
        let mut all_faces = true;
        for (k, (a, b, c)) in tetra_indices.iter().copied().enumerate() {
            match self.new_face_forced(a, b, c) {
                Some(face) => tetra[k] = face,
                None => all_faces = false,
            }
        }

        if !all_faces || self.hull.count != 4 {
            return self.fallback(sv_indices[0], guess);
        }

        self.bind(tetra[0], 0, tetra[1], 0);
        self.bind(tetra[0], 1, tetra[2], 0);
        self.bind(tetra[0], 2, tetra[3], 0);
        self.bind(tetra[1], 1, tetra[3], 2);
        self.bind(tetra[1], 2, tetra[2], 1);
        self.bind(tetra[2], 2, tetra[3], 1);

        let mut status = EpaStatus::Valid;
        let mut best = self.find_best();
        let mut outer = self.fc_store[best];
        let mut pass: u8 = 0;

        for _ in 0..Self::MAX_ITERATIONS {
            if self.sv_store.is_full() {
                status = EpaStatus::OutOfVertices;
                break;
            }

            let w_index = self.sv_store.len();

            pass += 1;
            self.fc_store[best].pass = pass;

            let n = self.fc_store[best].n;
            let dir = n * (1.0 / n.length());
            let w = gjk.shape.support_with::<ENABLE_MARGIN>(dir);
            self.sv_store.push(EpaVertex { w, d: dir });

            let wdist = n.dot(w) - self.fc_store[best].d;
            let above_accuracy = wdist > Self::ACCURACY;
            if !above_accuracy {
                status = EpaStatus::AccuracyReached;
                break;
            }

            let mut horizon = EpaHorizon::new();
            let mut valid = true;
            for j in 0..3 {
                let adj = self.fc_store[best].adj[j].unwrap();
                let edge = self.fc_store[best].edge[j] as usize;
                if !self.expand(pass, w_index, adj, edge, &mut horizon, &mut status, 0) {
                    valid = false;
                    break;
                }
            }

            if valid && horizon.nf >= 3 {
                self.bind(horizon.cf.unwrap(), 1, horizon.ff.unwrap(), 2);
                self.recycle_face(best);

                best = self.find_best();
                outer = self.fc_store[best];
            } else {
                status = EpaStatus::InvalidHull;
                break;
            }
        }

        let projection = outer.n * outer.d;

        self.normal = outer.n;
        self.depth = outer.d;
        self.result.rank = 3;

        let a_idx = outer.indices[0];
        let b_idx = outer.indices[1];
        let c_idx = outer.indices[2];

        self.result.c[0] = a_idx;
        self.result.c[1] = b_idx;
        self.result.c[2] = c_idx;

        self.result.p[0] = cross_unfused(
            self.sv_store[b_idx].w - projection,
            self.sv_store[c_idx].w - projection,
        )
        .length();
        self.result.p[1] = cross_unfused(
            self.sv_store[c_idx].w - projection,
            self.sv_store[a_idx].w - projection,
        )
        .length();
        self.result.p[2] = cross_unfused(
            self.sv_store[a_idx].w - projection,
            self.sv_store[b_idx].w - projection,
        )
        .length();

        let sum = self.result.p[0] + self.result.p[1] + self.result.p[2];
        self.result.p[0] /= sum;
        self.result.p[1] /= sum;
        self.result.p[2] /= sum;

        status
    }
}
