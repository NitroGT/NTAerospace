use serde::Deserialize;
use serde_json::{json, Value};
use std::f64::consts::PI;
pub const G0: f64 = 9.80665;
const RE: f64 = 6_371_000.0;

// standard atmosphere layers: (temp K, pressure Pa, density kg/m3, speed of sound m/s)
pub fn isa(h: f64) -> (f64, f64, f64, f64) {
    const R: f64 = 287.05287;
    // (start height m, temp change per meter)
    const L: [(f64, f64); 8] = [(0.0, -0.0065), (11000.0, 0.0), (20000.0, 0.001), (32000.0, 0.0028), (47000.0, 0.0), (51000.0, -0.0028), (71000.0, -0.002), (84852.0, 0.0)];
    let h = h.max(0.0);
    let hg = 6_356_766.0 * h / (6_356_766.0 + h);
    let (mut t, mut p) = (288.15f64, 101325.0f64);
    for i in 0..L.len() {
        let (hb, lapse) = L[i];
        let top = if i + 1 < L.len() { L[i + 1].0 } else { f64::INFINITY };
        let dh = hg.min(top) - hb;
        let t1 = t + lapse * dh;
        p *= if lapse == 0.0 { (-G0 * dh / (R * t)).exp() } else { (t1 / t).powf(-G0 / (R * lapse)) };
        t = t1;
        if hg <= top { break }
    }
    (t, p, p / (R * t), (1.4 * R * t).sqrt())
}
#[derive(Deserialize)]
pub struct Motor { pub curve: Vec<[f64; 2]>, pub total_mass: f64, pub prop_mass: f64 }
#[derive(Deserialize)]
pub struct Rocket { pub dry_mass: f64, pub diameter: f64, pub cd: f64, pub angle: f64, pub wind: f64, pub chute_d: f64, pub deploy_alt: f64, pub rail: f64, pub g: Option<f64>, pub rho: Option<f64>, #[serde(default)] pub v0: f64, #[serde(default)] pub h0: f64, pub area: Option<f64> }

impl Motor {
    fn thrust(&self, t: f64) -> f64 {
        for w in self.curve.windows(2) {
            if t >= w[0][0] && t <= w[1][0] {
                let f = (t - w[0][0]) / (w[1][0] - w[0][0]).max(1e-9);
                return w[0][1] + f * (w[1][1] - w[0][1]);
            }
        }
        0.0
    }
    // how much propellant is burned so far (based on impulse)
    fn burned(&self, t: f64) -> f64 {
        let (mut tot, mut part) = (0.0, 0.0);
        for w in self.curve.windows(2) {
            let dt = w[1][0] - w[0][0];
            let full = 0.5 * (w[0][1] + w[1][1]) * dt;
            tot += full;
            if t >= w[1][0] { part += full }
            else if t > w[0][0] {
                let ft = w[0][1] + (t - w[0][0]) / dt * (w[1][1] - w[0][1]);
                part += 0.5 * (w[0][1] + ft) * (t - w[0][0]);
            }
        }
        if tot > 0.0 { part / tot } else { 0.0 }
    }
}
// simple drag vs Mach: flat when slow, goes up near Mach 1, then goes down
fn cd_mach(c: f64, m: f64) -> f64 {
    if m < 0.8 { c } else if m < 1.0 { c * (1.0 + 3.0 * (m - 0.8)) } else if m < 1.2 { c * 1.6 } else { c * (1.6 - 0.5 * (m - 1.2).min(0.8)) }
}
fn acc(s: [f64; 4], t: f64, m: &Motor, r: &Rocket, chute: bool, left: bool) -> ([f64; 4], [f64; 4]) {
    let (_, _, rho0, a) = isa(s[1]);
    let rho = r.rho.unwrap_or(rho0);
    let (vrx, vrz) = (s[2] - r.wind, s[3]);
    let sp = vrx.hypot(vrz);
    let mach = sp / a;
    let mass = r.dry_mass + m.total_mass - m.prop_mass * m.burned(t);
    let cda = if chute { 0.75 * PI * r.chute_d.powi(2) / 4.0 } else { cd_mach(r.cd, mach) * r.area.unwrap_or(PI * r.diameter.powi(2) / 4.0) };
    let d = 0.5 * rho * sp * sp * cda;
    let vm = s[2].hypot(s[3]);
    let (sa, ca) = (r.angle.sin(), r.angle.cos());
    // when it's sitting still, the ground holds it up
    let resting = !left && (r.rail > 0.0 || r.h0 <= 0.0) && s[0] * sa + (s[1] - r.h0) * ca <= 1e-9 && s[2] * sa + s[3] * ca <= 1e-9;
    // rail length starts from the launch point (can be above the ground)
    let on_rail = resting || (!left && s[0].hypot(s[1] - r.h0) < r.rail);
    // after leaving the rail the rocket turns into the wind
    let (dx, dz) = if on_rail || vm < 2.0 { (sa, ca) }
        else if rho > 0.0 && vm > r.wind.abs() { (vrx / sp, vrz / sp) }
        else { (s[2] / vm, s[3] / vm) };
    let th = m.thrust(t);
    let g = r.g.unwrap_or(G0 * (RE / (RE + s[1])).powi(2));
    let (fdx, fdz) = if sp > 1e-6 { (d * vrx / sp, d * vrz / sp) } else { (0.0, 0.0) };
    let (mut ax, mut az) = ((th * dx - fdx) / mass, (th * dz - fdz) / mass - g);
    if on_rail {
        let mut ar = ax * r.angle.sin() + az * r.angle.cos();
        if resting && ar < 0.0 { ar = 0.0 }
        ax = ar * r.angle.sin(); az = ar * r.angle.cos();
    }
    ([s[2], s[3], ax, az], [th, d, mach, mass])
}
// 2d flight sim (RK4, 5 ms steps). includes wind, changing mass and gravity
pub fn simulate(m: &Motor, r: &Rocket) -> Value {
    let dt = 0.005;
    let (mut s, mut t, mut chute, mut i) = ([0.0, r.h0, r.v0 * r.angle.sin(), r.v0 * r.angle.cos()], 0.0f64, false, 0u64);
    let mut o: [Vec<f64>; 9] = Default::default();
    let (mut apo, mut mv, mut ma, mut rail_v, mut left) = (r.h0, r.v0.abs(), 0.0f64, 0.0f64, false);
    while t < 900.0 {
        let (k1, aux) = acc(s, t, m, r, chute, left);
        ma = ma.max(k1[2].hypot(k1[3])); // biggest acceleration so far, checked every step
        if i % 10 == 0 {
            let v = s[2].hypot(s[3]);
            let a = k1[2].hypot(k1[3]);
            for (j, val) in [t, s[0], s[1], v, a, aux[2], aux[0], aux[1], aux[3]].iter().enumerate() { o[j].push(*val) }
        }
        let add = |s: [f64; 4], k: [f64; 4], h: f64| [s[0] + h * k[0], s[1] + h * k[1], s[2] + h * k[2], s[3] + h * k[3]];
        let (k2, _) = acc(add(s, k1, dt / 2.0), t + dt / 2.0, m, r, chute, left);
        let (k3, _) = acc(add(s, k2, dt / 2.0), t + dt / 2.0, m, r, chute, left);
        let (k4, _) = acc(add(s, k3, dt), t + dt, m, r, chute, left);
        for j in 0..4 { s[j] += dt / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]) }
        t += dt; i += 1;
        apo = apo.max(s[1]); mv = mv.max(s[2].hypot(s[3]));
        if !left && s[0].hypot(s[1] - r.h0) >= r.rail.max(0.01) { left = true; rail_v = if r.rail > 0.0 { s[2].hypot(s[3]) } else { r.v0.abs() } }
        if !chute && s[3] < 0.0 && s[1] < r.deploy_alt { chute = true }
        if (s[1] < 0.0 && s[3] < 0.0 && (t > 0.5 || apo > 0.01)) || (!left && t > 5.0) { break }
    }
    let n = ["t", "x", "alt", "vel", "accel", "mach", "thrust", "drag", "mass"];
    let mut out = serde_json::Map::new();
    for (k, v) in n.iter().zip(o.iter()) { out.insert(k.to_string(), json!(v)); }
    out.insert("summary".into(), json!({"apogee_m": apo, "max_vel": mv, "max_accel": ma, "rail_exit_vel": rail_v, "flight_time": t, "left_rail": left}));
    Value::Object(out)
}
// ---------- nozzle flow math ----------
fn area_ratio(m: f64, k: f64) -> f64 { 1.0 / m * (2.0 / (k + 1.0) * (1.0 + (k - 1.0) / 2.0 * m * m)).powf((k + 1.0) / (2.0 * (k - 1.0))) }
pub fn mach_from_ar(ar: f64, k: f64, sup: bool) -> f64 {
    let (mut lo, mut hi) = if sup { (1.0, 50.0) } else { (1e-4, 1.0) };
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        let big = area_ratio(mid, k) > ar;
        if big == sup { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}
#[derive(Deserialize)]
pub struct Grain { pub n: f64, pub od: f64, pub id: f64, pub len: f64, pub rho: f64, pub a_mm: f64, pub n_exp: f64, pub cstar: f64, pub k: f64, pub throat: f64, pub exit: f64 }
// BATES grain motor (burns on the inside and the ends)
pub fn design(g: &Grain) -> Value {
    let (at, ae) = (PI / 4.0 * g.throat.powi(2), PI / 4.0 * g.exit.powi(2));
    let eps = ae / at;
    let me = mach_from_ar(eps, g.k, true);
    let pe_pc = (1.0 + (g.k - 1.0) / 2.0 * me * me).powf(-g.k / (g.k - 1.0));
    let k = g.k;
    let cf0 = (2.0 * k * k / (k - 1.0) * (2.0 / (k + 1.0)).powf((k + 1.0) / (k - 1.0)) * (1.0 - pe_pc.powf((k - 1.0) / k))).sqrt();
    let a_si = g.a_mm * 1e-3 * (1e-6f64).powf(g.n_exp);
    let web = ((g.od - g.id) / 2.0).min(g.len / 2.0);
    let steps = 400;
    let dx = web / steps as f64;
    let (mut t, mut imp, mut pmax, mut fmax) = (0.0, 0.0, 0.0f64, 0.0f64);
    let (mut tt, mut ff, mut pp, mut kk) = (vec![], vec![], vec![], vec![]);
    for i in 0..steps {
        let x = (i as f64 + 0.5) * dx;
        let (d, l) = (g.id + 2.0 * x, g.len - 2.0 * x);
        let ab = g.n * (PI * d * l + PI / 2.0 * (g.od * g.od - d * d));
        let kn = ab / at;
        let pc = (g.rho * a_si * g.cstar * kn).powf(1.0 / (1.0 - g.n_exp));
        let cf = cf0 + (pe_pc * pc - 101325.0) / pc * eps;
        let f = cf * pc * at;
        let r = a_si * pc.powf(g.n_exp);
        tt.push(t); ff.push(f); pp.push(pc / 1e6); kk.push(kn);
        imp += f * dx / r; t += dx / r; pmax = pmax.max(pc); fmax = fmax.max(f);
    }
    let pm = g.n * g.rho * PI / 4.0 * (g.od * g.od - g.id * g.id) * g.len;
    let cls = (((imp / 1.25).log2().ceil() - 1.0).max(0.0) as usize).min(14);
    let stride = (steps / 40).max(1);
    let mut curve: Vec<[f64; 2]> = vec![[0.0, 0.0]];
    for i in (0..steps).step_by(stride) { curve.push([tt[i], ff[i]]) }
    curve.push([t, 0.0]);
    json!({"t": tt, "thrust": ff, "pressure_MPa": pp, "kn": kk, "curve": curve, "prop_mass": pm, "total_impulse": imp, "burn_time": t, "avg_thrust": imp / t,
        "max_thrust": fmax, "max_pressure_MPa": pmax / 1e6, "isp": imp / (pm * G0), "class": "ABCDEFGHIJKLMNO".chars().nth(cls).unwrap().to_string(),
        "exit_mach": me, "expansion_ratio": eps,
        "warnings": [ if pmax > 7e6 { "Chamber pressure above ~7 MPa: unsafe for typical hobby casings." } else { "" }, if g.id >= g.od { "Core must be smaller than the outer diameter." } else { "" } ]})
}
#[derive(Deserialize)]
pub struct Noz { pub throat: f64, pub exit: f64, pub chamber: f64, pub conv_len: f64, pub half_angle_deg: f64, pub pc: f64, pub tc: f64, pub k: f64, pub r_gas: f64 }
// gas flow along the nozzle (ignores shocks and friction)
pub fn nozzle(z: &Noz) -> Value {
    let div = (z.exit - z.throat) / 2.0 / z.half_angle_deg.to_radians().tan();
    let (rt, rc, re) = (z.throat / 2.0, z.chamber / 2.0, z.exit / 2.0);
    let n = 160;
    let (mut x, mut r, mut mach, mut p, mut tk, mut v, mut rho) = (vec![], vec![], vec![], vec![], vec![], vec![], vec![]);
    for i in 0..=n {
        let xi = -z.conv_len + (z.conv_len + div) * i as f64 / n as f64;
        let ri = if xi < 0.0 { rt + (rc - rt) * (-xi / z.conv_len) } else { rt + (re - rt) * xi / div };
        let m = mach_from_ar((ri / rt).powi(2), z.k, xi > 0.0);
        let f = 1.0 + (z.k - 1.0) / 2.0 * m * m;
        let (ti, pi) = (z.tc / f, z.pc * f.powf(-z.k / (z.k - 1.0)));
        x.push(xi * 1e3); r.push(ri * 1e3); mach.push(m); p.push(pi / 1e6); tk.push(ti);
        v.push(m * (z.k * z.r_gas * ti).sqrt()); rho.push(pi / (z.r_gas * ti));
    }
    json!({"x_mm": x, "radius_mm": r, "mach": mach, "pressure_MPa": p, "temp_K": tk, "velocity": v, "density": rho})
}
