// simple 3d air/water flow on a grid of little cubes
// the shape is a basic one or an STL file. not super accurate, it's for seeing trends
use serde::Deserialize;
use serde_json::{json, Value};
use std::f64::consts::PI;
use rayon::prelude::*;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

// how far the solver is, the UI reads this
pub static STEP: AtomicUsize = AtomicUsize::new(0);
pub static TOTAL: AtomicUsize = AtomicUsize::new(0);
pub static CANCEL: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy)]
struct SP(*mut f32);
unsafe impl Send for SP {}
unsafe impl Sync for SP {}

// saves the middle slices (x, y, z) of speed, pressure and velocity for one frame
fn grab(frames: &mut Vec<Vec<f32>>, u: &[f32], v: &[f32], w: &[f32], q: &[f32], solid: &[bool], dims: (usize, usize, usize), mid: [usize; 3], pscale: f32, st: usize) {
    let (nx, ny, nz) = dims;
    for field in 0..4 { for ax in 0..3 {
        let (wd, ht) = match ax { 0 => (ny, nz), 1 => (nx, nz), _ => (nx, ny) };
        let mut pl = Vec::new();
        for b in (0..ht).step_by(st) { for a in (0..wd).step_by(st) {
            let id = match ax { 0 => (b * ny + a) * nx + mid[0], 1 => (b * ny + mid[1]) * nx + a, _ => (mid[2] * ny + b) * nx + a };
            let (ca, cb) = match ax { 0 => (v[id], w[id]), 1 => (u[id], w[id]), _ => (u[id], v[id]) };
            pl.push(match field { 0 => if solid[id] { 0.0 } else { (u[id] * u[id] + v[id] * v[id] + w[id] * w[id]).sqrt() }, 1 => q[id] * pscale, 2 => ca, _ => cb });
        }}
        frames.push(pl);
    }}
}

pub fn parse_stl(b: &[u8]) -> Result<Vec<[f32; 9]>, String> {
    if b.len() >= 84 {
        let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
        if 84 + 50 * n == b.len() {
            let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
            return Ok((0..n).map(|i| { let o = 84 + 50 * i + 12; let mut t = [0f32; 9]; for j in 0..9 { t[j] = f(o + 4 * j) } t }).collect());
        }
    }
    let s = String::from_utf8_lossy(b);
    let mut v = vec![];
    for l in s.lines() {
        if let Some(r) = l.trim().strip_prefix("vertex") { for x in r.split_whitespace() { v.push(x.parse::<f32>().map_err(|_| "Bad number in STL".to_string())?) } }
    }
    if v.is_empty() || v.len() % 9 != 0 { return Err("Not a valid STL file".into()) }
    Ok(v.chunks(9).map(|c| { let mut t = [0f32; 9]; t.copy_from_slice(c); t }).collect())
}
#[derive(Deserialize)]
pub struct Cfd { pub shape: String, pub mesh: Option<String>, #[serde(default)] pub axis: String, pub scale: f64, pub length: f64, pub diameter: f64, pub u: f64, pub rho: f64, pub mu: f64, pub res: usize, pub steps: usize, #[serde(default)] pub thick: f64, #[serde(default)] pub camber: f64, #[serde(default)] pub aoa: f64, #[serde(default)] pub jet_thrust: f64, #[serde(default)] pub jet_dia: f64, #[serde(default)] pub nose_len: f64, #[serde(default)] pub nose: String }
pub struct Res { pub nx: usize, pub ny: usize, pub nz: usize, pub u: Vec<f32>, pub v: Vec<f32>, pub w: Vec<f32>, pub p: Vec<f32>, pub solid: Vec<bool>, pub frames: Vec<Vec<f32>>, pub mid: [usize; 3], pub stride: usize }
struct Gr { nx: usize, ny: usize, nz: usize }
fn samp(a: &[f32], g: &Gr, x: f32, y: f32, z: f32) -> f32 {
    let x = x.clamp(0.0, g.nx as f32 - 1.001); let y = y.clamp(0.0, g.ny as f32 - 1.001); let z = z.clamp(0.0, g.nz as f32 - 1.001);
    let (i, j, k) = (x as usize, y as usize, z as usize);
    let (fx, fy, fz) = (x - i as f32, y - j as f32, z - k as f32);
    let at = |i: usize, j: usize, k: usize| a[(k * g.ny + j) * g.nx + i];
    let l = |k: usize, j: usize| at(i, j, k) * (1.0 - fx) + at(i + 1, j, k) * fx;
    let m = |k: usize| l(k, j) * (1.0 - fy) + l(k, j + 1) * fy;
    m(k) * (1.0 - fz) + m(k + 1) * fz
}
pub fn run(c: &Cfd, mesh: Option<Vec<[f32; 9]>>) -> Result<(Res, Value), String> {
    let t0 = std::time::Instant::now();
    if c.u <= 0.0 || c.rho <= 0.0 || c.mu <= 0.0 { return Err("Speed, density and viscosity must be positive".into()) }
    let res = c.res.clamp(6, 160);
    let mut tris: Vec<[f64; 9]> = vec![];
    let (mut lb, mut dm) = (c.length, c.diameter);
    if c.shape == "mesh" {
        let m = mesh.ok_or("Import an STL model first")?;
        let ax = match c.axis.as_str() { "y" => 1, "z" => 2, _ => 0 };
        tris = m.iter().map(|t| { let mut o = [0f64; 9]; for v in 0..3 { for d in 0..3 { o[v * 3 + d] = t[v * 3 + (ax + d) % 3] as f64 * c.scale } } o }).collect();
        let (mut mn, mut mx) = ([f64::MAX; 3], [f64::MIN; 3]);
        for t in &tris { for i in 0..9 { mn[i % 3] = mn[i % 3].min(t[i]); mx[i % 3] = mx[i % 3].max(t[i]) } }
        lb = mx[0] - mn[0]; dm = (mx[1] - mn[1]).max(mx[2] - mn[2]);
        for t in tris.iter_mut() { for i in 0..9 { t[i] -= match i % 3 { 0 => mn[0], d => (mn[d] + mx[d]) / 2.0 } } }
    } else if c.shape == "sphere" { lb = dm }
    if lb <= 0.0 || dm <= 0.0 { return Err("Model has zero size".into()) }
    let two_d = c.shape == "airfoil" || c.shape == "cylx";
    let lref = if two_d { lb } else { lb.max(dm) };
    let feat = match c.shape.as_str() { "airfoil" => lb * c.thick.max(2.0) / 100.0, "box" => lb.min(dm), "cylx" => lb, "mesh" => lref, _ => dm };
    let dsz = if two_d { lb } else { dm };
    // the box is 8 body lengths long, and at least 1 length (and 4 widths) wide
    let dims_for = |hh: f64| -> (usize, usize) {
        let nxx = (8.0 * lref / hh).ceil() as usize;
        let nyy = ((((4.0 * dsz / hh).ceil() as usize).max((lref / hh).ceil() as usize)).min(400)) / 2 * 2;
        (nxx, nyy)
    };
    let h_user = lref / res as f64;
    let mut h = h_user.min(feat / 4.0);
    // thin shapes get about 4 cells across, but we try to stay under ~1 million cells
    let budget = 1_000_000usize.max({ let (a, b) = dims_for(h_user); a * b * b });
    while h < h_user { let (a, b) = dims_for(h); if a * b * b <= budget { break } h *= 1.15 }
    if h > h_user { h = h_user }
    let (nx, ny) = dims_for(h);
    let nz = ny;
    let n = nx * ny * nz;
    if n > 30_000_000 { return Err(format!("The grid would have {:.1} million cells, which is more than this computer can hold in memory. Lower the resolution.", n as f64 / 1e6)) }
    let x0 = 2.0 * lref;
    let mut solid = vec![false; n];
    if c.shape == "mesh" {
        let mut cols: Vec<Vec<f64>> = vec![vec![]; ny * nz];
        for t in &tris {
            let jr = |lo: f64, hi: f64, m: usize| ((lo / h + m as f64 / 2.0 - 1.0).floor().max(0.0) as usize, (hi / h + m as f64 / 2.0 + 1.0).ceil().min(m as f64 - 1.0) as usize);
            let (j0, j1) = jr(t[1].min(t[4]).min(t[7]), t[1].max(t[4]).max(t[7]), ny);
            let (k0, k1) = jr(t[2].min(t[5]).min(t[8]), t[2].max(t[5]).max(t[8]), nz);
            let det = (t[4] - t[1]) * (t[8] - t[2]) - (t[7] - t[1]) * (t[5] - t[2]);
            if det.abs() < 1e-18 { continue }
            for k in k0..=k1 { for j in j0..=j1 {
                let py = (j as f64 + 0.5 - ny as f64 / 2.0) * h - t[1];
                let pz = (k as f64 + 0.5 - nz as f64 / 2.0) * h - t[2];
                let u = (py * (t[8] - t[2]) - (t[7] - t[1]) * pz) / det;
                let v = ((t[4] - t[1]) * pz - py * (t[5] - t[2])) / det;
                if u >= 0.0 && v >= 0.0 && u + v < 1.0 { cols[k * ny + j].push(t[0] + u * (t[3] - t[0]) + v * (t[6] - t[0])) }
            }}
        }
        for (ci, xs) in cols.iter_mut().enumerate() {
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let (k, j) = (ci / ny, ci % ny);
            for pr in xs.chunks(2) { if pr.len() < 2 { break } for i in 0..nx { let xc = (i as f64 + 0.5) * h - x0; if xc >= pr[0] && xc <= pr[1] { solid[(k * ny + j) * nx + i] = true } } }
        }
    } else {
        let r0 = dm / 2.0; let nl = if c.nose_len > 0.0 { c.nose_len.min(lb) } else { (3.0 * dm).min(0.4 * lb) };
        // same nose shapes as the Rocket tab
        let nose_r = |x: f64| { let t = (x / nl).clamp(0.0, 1.0); match c.nose.as_str() {
            "ogive" => { let p = (r0 * r0 + nl * nl) / (2.0 * r0); (p * p - (nl - t * nl).powi(2)).max(0.0).sqrt() + r0 - p }
            "parabolic" => r0 * (2.0 * t - t * t), "elliptical" => r0 * (1.0 - (1.0 - t).powi(2)).max(0.0).sqrt(), _ => r0 * t } };
        for k in 0..nz { for j in 0..ny { for i in 0..nx {
            let (xc, yc, zc) = ((i as f64 + 0.5) * h - x0, (j as f64 + 0.5 - ny as f64 / 2.0) * h, (k as f64 + 0.5 - nz as f64 / 2.0) * h);
            let r = yc.hypot(zc); let inb = xc >= 0.0 && xc <= lb;
            solid[(k * ny + j) * nx + i] = match c.shape.as_str() {
                "sphere" => (xc - r0).powi(2) + r * r < r0 * r0, "box" => inb && yc.abs() < r0 && zc.abs() < r0, "cylinder" => inb && r < r0,
                "ellipsoid" => { let a = lb / 2.0; ((xc - a) / a).powi(2) + (r / r0).powi(2) < 1.0 }
                "cone" => inb && r < r0 * xc / lb,
                "capsule" => inb && if xc < r0 { (xc - r0).powi(2) + r * r < r0 * r0 } else if xc > lb - r0 { (xc - (lb - r0)).powi(2) + r * r < r0 * r0 } else { r < r0 },
                "cylx" => (xc - lb / 2.0).powi(2) + yc * yc < (lb / 2.0) * (lb / 2.0) && zc.abs() < dm / 2.0,
                "airfoil" => {
                    let ang = c.aoa.to_radians(); let xq = 0.25 * lb; let dx = xc - xq;
                    let xb = (xq + dx * ang.cos() - yc * ang.sin()) / lb; let yb = (dx * ang.sin() + yc * ang.cos()) / lb;
                    if xb < 0.0 || xb > 1.0 || zc.abs() > dm / 2.0 { false } else {
                        let t = c.thick / 100.0; let m = c.camber / 100.0; let pk = 0.4;
                        let yt = 5.0 * t * (0.2969 * xb.sqrt() - 0.1260 * xb - 0.3516 * xb * xb + 0.2843 * xb.powi(3) - 0.1015 * xb.powi(4));
                        let cam = if m == 0.0 { 0.0 } else if xb < pk { m / (pk * pk) * (2.0 * pk * xb - xb * xb) } else { m / ((1.0 - pk) * (1.0 - pk)) * ((1.0 - 2.0 * pk) + 2.0 * pk * xb - xb * xb) };
                        (yb - cam).abs() < yt
                    }
                }
                _ => inb && r < if xc < nl { nose_r(xc) } else { r0 } };
        }}}
    }
    let id = |i: usize, j: usize, k: usize| (k * ny + j) * nx + i;
    let mut cols_n = 0usize; let mut fyz = 0usize;
    for k in 0..nz { for j in 0..ny {
        if (0..nx).any(|i| solid[id(i, j, k)]) { cols_n += 1 }
        for i in 0..nx { if solid[id(i, j, k)] {
            if j > 0 && !solid[id(i, j - 1, k)] { fyz += 1 } if j + 1 < ny && !solid[id(i, j + 1, k)] { fyz += 1 }
            if k > 0 && !solid[id(i, j, k - 1)] { fyz += 1 } if k + 1 < nz && !solid[id(i, j, k + 1)] { fyz += 1 }
        }}
    }}
    if cols_n == 0 { return Err("Body too small for the grid: raise resolution or check scale/axis".into()) }
    // for airfoils, only count the wing that is inside the box
    let span_cells = (0..nz).filter(|&k| (0..ny).any(|j| (0..nx).any(|i| solid[id(i, j, k)]))).count();
    let area = if c.shape == "airfoil" { lb * span_cells as f64 * h } else { cols_n as f64 * h * h };
    // turn the y and z cube faces into the real surface area
    let k_wet = match c.shape.as_str() { "sphere" | "box" | "airfoil" => 1.0, "cylx" => PI / 2.0, _ => PI / 4.0 };
    let swet = fyz as f64 * h * h * k_wet;
    // if the motor is on, add a jet out the back. the solver can't do compressible flow,
    // so it is a cold jet that pushes with the same force as the motor (max 15x the flow speed)
    let mut jet: Vec<usize> = vec![];
    let (mut uj, mut jet_speed, mut jet_thrust_eff, mut jet_cells, mut jet_capped) = (0f32, 0.0f64, 0.0f64, 0.0f64, false);
    if c.shape == "rocket" && c.jet_thrust > 0.0 && c.jet_dia > 0.0 {
        let rj = (c.jet_dia / 2.0).max(1.2 * h);
        let mut cross: Vec<usize> = vec![];
        for k in 0..nz { for j in 0..ny {
            let (yc, zc) = ((j as f64 + 0.5 - ny as f64 / 2.0) * h, (k as f64 + 0.5 - nz as f64 / 2.0) * h);
            if yc.hypot(zc) < rj { cross.push(k * ny + j) }
        }}
        // use the area of the cells we actually push, so the force matches the thrust
        let area = cross.len() as f64 * h * h;
        let mut sp = (c.jet_thrust / (c.rho * area)).sqrt();
        if sp > 15.0 * c.u { sp = 15.0 * c.u; jet_capped = true }
        let i0 = (((lb + x0) / h - 0.5).ceil().max(0.0)) as usize;
        for &col in &cross { for i in i0..(i0 + 2).min(nx) { let d = col * nx + i; if !solid[d] { jet.push(d) } } }
        uj = sp as f32; jet_speed = sp; jet_thrust_eff = c.rho * area * sp * sp; jet_cells = 2.0 * rj / h;
    }
    let g = Gr { nx, ny, nz };
    let (uin, hf) = (c.u as f32, h as f32);
    let dt = 1.5 * hf / uin;
    let sl = nx * ny;
    let mut u: Vec<f32> = (0..n).map(|i| if solid[i] { 0.0 } else { uin }).collect();
    let (mut v, mut w, mut q, mut dv) = (vec![0f32; n], vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let qp = SP(q.as_mut_ptr());
    let sidx: Vec<usize> = (0..n).filter(|&d| solid[d]).collect();
    let mid = [(((x0 + lb / 2.0) / h) as usize).min(nx - 1), ny / 2, nz / 2];
    let maxarea = (nx * ny).max(nx * nz).max(ny * nz);
    let stride = (((maxarea as f64 / 40000.0).sqrt()).ceil() as usize).max(1);
    let nsteps = c.steps.clamp(10, 2000);
    TOTAL.store(nsteps, Ordering::Relaxed); STEP.store(0, Ordering::Relaxed); CANCEL.store(false, Ordering::Relaxed);
    let every = (nsteps / 40).max(1);
    let mut frames: Vec<Vec<f32>> = vec![];
    let mut fsteps: Vec<usize> = vec![];
    let pscale = c.rho as f32 / dt;
    let mut hist: Vec<f64> = vec![];
    let mut lhist: Vec<f64> = vec![];
    let (mut ran, mut converged) = (0usize, false);
    for step in 0..nsteps {
        ran = step + 1;
        STEP.store(ran, Ordering::Relaxed);
        if CANCEL.load(Ordering::Relaxed) { return Err("Solve cancelled.".to_string()) }
        let adv = |a: &[f32], u: &[f32], v: &[f32], w: &[f32]| -> Vec<f32> {
            let mut o = vec![0f32; n]; let s = dt / hf;
            o.par_chunks_mut(sl).enumerate().for_each(|(k, slab)| {
                for j in 0..ny { for i in 0..nx { let d = (k * ny + j) * nx + i; if solid[d] { continue }
                    slab[j * nx + i] = samp(a, &g, i as f32 - u[d] * s, j as f32 - v[d] * s, k as f32 - w[d] * s) }}});
            o };
        let (nu, nv, nw) = (adv(&u, &u, &v, &w), adv(&v, &u, &v, &w), adv(&w, &u, &v, &w));
        u = nu; v = nv; w = nw;
        for k in 0..nz { for j in 0..ny { let d = id(0, j, k); if !solid[d] { u[d] = uin; v[d] = 0.0; w[d] = 0.0 } } }
        for k in 0..nz { for i in 0..nx { v[id(i, 0, k)] = 0.0; v[id(i, ny - 1, k)] = 0.0 } }
        for j in 0..ny { for i in 0..nx { w[id(i, j, 0)] = 0.0; w[id(i, j, nz - 1)] = 0.0 } }
        for &d in &jet { u[d] = uj; v[d] = 0.0; w[d] = 0.0 }
        dv.par_chunks_mut(sl).enumerate().for_each(|(k, slab)| {
            for j in 0..ny { for i in 0..nx { let d = (k * ny + j) * nx + i;
                if solid[d] { slab[j * nx + i] = 0.0; continue }
                let nb = |a: &[f32], m: usize| if solid[m] { 0.0 } else { a[m] };
                let ue = if i + 1 < nx { nb(&u, d + 1) } else { u[d] }; let uw = if i > 0 { nb(&u, d - 1) } else { uin };
                let vn = if j + 1 < ny { nb(&v, d + nx) } else { 0.0 }; let vs = if j > 0 { nb(&v, d - nx) } else { 0.0 };
                let wt = if k + 1 < nz { nb(&w, d + sl) } else { 0.0 }; let wb = if k > 0 { nb(&w, d - sl) } else { 0.0 };
                slab[j * nx + i] = ((ue - uw) + (vn - vs) + (wt - wb)) / (2.0 * hf);
            }}});
        // red-black method: do every other cell first so it can run in parallel
        for _ in 0..(if step < 10 { 30 } else { 12 }) { for color in 0..2usize {
            (0..nz).into_par_iter().for_each(|k| {
                let qp = qp;
                for j in 0..ny { for i in 0..nx {
                    if (i + j + k) % 2 != color { continue }
                    let d = (k * ny + j) * nx + i; if solid[d] { continue }
                    let (mut s, mut cnt) = (0f32, 0f32);
                    unsafe {
                        if i + 1 < nx { if !solid[d + 1] { s += *qp.0.add(d + 1); cnt += 1.0 } } else { cnt += 1.0 }
                        if i > 0 && !solid[d - 1] { s += *qp.0.add(d - 1); cnt += 1.0 }
                        if j + 1 < ny && !solid[d + nx] { s += *qp.0.add(d + nx); cnt += 1.0 }
                        if j > 0 && !solid[d - nx] { s += *qp.0.add(d - nx); cnt += 1.0 }
                        if k + 1 < nz && !solid[d + sl] { s += *qp.0.add(d + sl); cnt += 1.0 }
                        if k > 0 && !solid[d - sl] { s += *qp.0.add(d - sl); cnt += 1.0 }
                        if cnt > 0.0 { *qp.0.add(d) = (s - hf * hf * dv[d]) / cnt }
                    }
                }}
            });
        }}
        u.par_chunks_mut(sl).zip(v.par_chunks_mut(sl)).zip(w.par_chunks_mut(sl)).enumerate().for_each(|(k, ((us, vs), ws))| {
            for j in 0..ny { for i in 0..nx { let d = (k * ny + j) * nx + i; if solid[d] { continue }
                let qd = q[d];
                let qe = if i + 1 >= nx { 0.0 } else if solid[d + 1] { qd } else { q[d + 1] }; let qw = if i == 0 || solid[d - 1] { qd } else { q[d - 1] };
                let qn = if j + 1 >= ny || solid[d + nx] { qd } else { q[d + nx] }; let qs = if j == 0 || solid[d - nx] { qd } else { q[d - nx] };
                let qt = if k + 1 >= nz || solid[d + sl] { qd } else { q[d + sl] }; let qb = if k == 0 || solid[d - sl] { qd } else { q[d - sl] };
                let m = j * nx + i;
                us[m] -= (qe - qw) / (2.0 * hf); vs[m] -= (qn - qs) / (2.0 * hf); ws[m] -= (qt - qb) / (2.0 * hf);
            }}});
        let (mut f, mut fy) = (0.0f64, 0.0f64);
        for &d in &sidx {
            let i = d % nx; let j = (d / nx) % ny;
            if i > 0 && !solid[d - 1] { f += (q[d - 1] / dt) as f64 } if i + 1 < nx && !solid[d + 1] { f -= (q[d + 1] / dt) as f64 }
            if j > 0 && !solid[d - nx] { fy += (q[d - nx] / dt) as f64 } if j + 1 < ny && !solid[d + nx] { fy -= (q[d + nx] / dt) as f64 }
        }
        lhist.push(fy * c.rho * h * h);
        hist.push(f * c.rho * h * h / (0.5 * c.rho * c.u * c.u * area));
        if step % every == 0 { grab(&mut frames, &u, &v, &w, &q, &solid, (nx, ny, nz), mid, pscale, stride); fsteps.push(step + 1) }
        // stop early if the drag stopped changing
        if hist.len() >= 60 {
            let m = hist.len();
            let a: f64 = hist[m - 20..].iter().sum::<f64>() / 20.0;
            let b: f64 = hist[m - 40..m - 20].iter().sum::<f64>() / 20.0;
            if (a - b).abs() <= 0.008 * a.abs().max(1e-6) { converged = true; break }
        }
    }
    if fsteps.last() != Some(&ran) { grab(&mut frames, &u, &v, &w, &q, &solid, (nx, ny, nz), mid, pscale, stride); fsteps.push(ran) }
    let nfr = frames.len() / 12;
    let tail = (hist.len() / 5).max(1);
    let cd_p = hist[hist.len() - tail..].iter().sum::<f64>() / tail as f64;
    let lift = lhist[lhist.len() - tail..].iter().sum::<f64>() / tail as f64;
    let re = c.rho * c.u * lb / c.mu;
    let cf = if re < 5e5 { 1.328 / re.sqrt() } else { 0.455 / re.log10().powf(2.58) - 1700.0 / re }; // skin friction formula (Prandtl-Schlichting)
    let cd_f = cf * swet / area;
    let cd = cd_p + cd_f;
    let speed: Vec<f32> = (0..n).map(|i| (u[i] * u[i] + v[i] * v[i] + w[i] * w[i]).sqrt()).collect();
    let p: Vec<f32> = q.iter().map(|x| x / dt * c.rho as f32).collect();
    let fl = |a: &[f32], mx: bool| a.iter().cloned().fold(if mx { f32::MIN } else { f32::MAX }, |x, y| if mx { x.max(y) } else { x.min(y) });
    let sum = json!({"lb": lb, "jet_speed": jet_speed, "jet_thrust": jet_thrust_eff, "jet_cells": jet_cells, "jet_capped": jet_capped, "h": h, "x0c": x0 / h, "dt": dt as f64, "stride": stride, "mid": mid, "frames": nfr, "ran": ran, "converged": converged, "fsteps": fsteps, "cd": cd, "cl": lift / (0.5 * c.rho * c.u * c.u * area), "cd_p": cd_p, "cd_f": cd_f, "drag": cd * 0.5 * c.rho * c.u * c.u * area, "area": area, "re": re, "secs": t0.elapsed().as_secs_f64(),
        "grid": format!("{}×{}×{}", nx, ny, nz), "nx": nx, "ny": ny, "nz": nz, "vmax": fl(&speed, true), "pmin": fl(&p, false), "pmax": fl(&p, true), "hist": hist});
    Ok((Res { nx, ny, nz, u, v, w, p, solid, frames, mid, stride }, sum))
}
fn comps(r: &Res, ax: usize, id: usize) -> (f32, f32) { match ax { 0 => (r.v[id], r.w[id]), 1 => (r.u[id], r.w[id]), _ => (r.u[id], r.v[id]) } }
fn plane_id(r: &Res, ax: usize, idx: usize, a: usize, b: usize) -> usize {
    match ax { 0 => (b * r.ny + a) * r.nx + idx.min(r.nx - 1), 1 => (b * r.ny + idx.min(r.ny - 1)) * r.nx + a, _ => (idx.min(r.nz - 1) * r.ny + b) * r.nx + a }
}
fn dims(r: &Res, ax: usize) -> (usize, usize) { match ax { 0 => (r.ny, r.nz), 1 => (r.nx, r.nz), _ => (r.nx, r.ny) } }
fn rd(x: f32) -> f64 { (x as f64 * 100.0).round() / 100.0 }
pub fn slice(r: &Res, axis: &str, idx: usize, field: &str) -> Value {
    let ax = match axis { "x" => 0, "y" => 1, _ => 2 };
    let (w, h) = dims(r, ax);
    let st = r.stride.max(1);
    let (mut d, mut s, mut ua, mut ub) = (vec![], vec![], vec![], vec![]);
    for b in (0..h).step_by(st) { for a in (0..w).step_by(st) {
        let id = plane_id(r, ax, idx, a, b);
        let (ca, cb) = comps(r, ax, id);
        d.push(rd(if field == "p" { r.p[id] } else { (r.u[id] * r.u[id] + r.v[id] * r.v[id] + r.w[id] * r.w[id]).sqrt() }));
        s.push(r.solid[id] as u8); ua.push(rd(ca)); ub.push(rd(cb));
    }}
    json!({"w": (w + st - 1) / st, "h": (h + st - 1) / st, "data": d, "solid": s, "ua": ua, "ub": ub})
}
pub fn slice_frame(r: &Res, field: &str, k: usize, vec: bool) -> Value {
    let nfr = r.frames.len() / 12;
    if nfr == 0 { return json!({"w": 0}) }
    let k = k.min(nfr - 1);
    let st = r.stride.max(1);
    let mut out = serde_json::Map::new();
    for (ax, name) in ["x", "y", "z"].iter().enumerate() {
        let (w, h) = dims(r, ax);
        let off = if field == "p" { 3 } else { 0 };
        let pl = &r.frames[k * 12 + off + ax];
        let mut s: Vec<u8> = vec![];
        for b in (0..h).step_by(st) { for a in (0..w).step_by(st) { s.push(r.solid[plane_id(r, ax, r.mid[ax], a, b)] as u8) } }
        let d: Vec<f64> = pl.iter().map(|v| rd(*v)).collect();
        let mut o = json!({"w": (w + st - 1) / st, "h": (h + st - 1) / st, "data": d, "solid": s});
        if vec {
            o["ua"] = json!(r.frames[k * 12 + 6 + ax].iter().map(|v| rd(*v)).collect::<Vec<f64>>());
            o["ub"] = json!(r.frames[k * 12 + 9 + ax].iter().map(|v| rd(*v)).collect::<Vec<f64>>());
        }
        out.insert(name.to_string(), o);
    }
    Value::Object(out)
}
