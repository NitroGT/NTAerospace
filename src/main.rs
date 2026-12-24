#![cfg_attr(windows, windows_subsystem = "windows")]
mod cfd;
mod physics;
use axum::{body::Bytes, extract::{DefaultBodyLimit, Query, State}, http::StatusCode, response::Html, routing::{get, post}, Json, Router};
use rusqlite::{params, Connection};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{collections::HashMap, sync::{atomic::Ordering, Arc, Mutex}};

struct App { db: Mutex<Connection>, meshes: Mutex<HashMap<String, Vec<[f32; 9]>>>, cfd: Mutex<Option<cfd::Res>>, startup: Option<String> }
type S = State<Arc<App>>;
type Q = Query<HashMap<String, String>>;
async fn index() -> Html<&'static str> { Html(include_str!("../static/index.html")) }
async fn motors(State(a): S) -> Json<Value> {
    let c = a.db.lock().unwrap();
    let mut s = c.prepare("SELECT id,name,diameter_mm,length_mm,total_mass_g,prop_mass_g,curve,user,design FROM motors ORDER BY total_mass_g").unwrap();
    let v: Vec<Value> = s.query_map([], |r| Ok(json!({"id": r.get::<_, i64>(0)?, "name": r.get::<_, String>(1)?, "diameter_mm": r.get::<_, f64>(2)?,
        "length_mm": r.get::<_, f64>(3)?, "total_mass_g": r.get::<_, f64>(4)?, "prop_mass_g": r.get::<_, f64>(5)?,
        "curve": serde_json::from_str::<Value>(&r.get::<_, String>(6)?).unwrap_or(json!([])),
        "user": r.get::<_, i64>(7)?, "design": r.get::<_, Option<String>>(8)?.and_then(|d| serde_json::from_str::<Value>(&d).ok()).unwrap_or(Value::Null)}))).unwrap().filter_map(|x| x.ok()).collect();
    Json(Value::Array(v))
}
#[derive(Deserialize)]
struct Sim { motor: physics::Motor, rocket: physics::Rocket }
async fn simulate(State(a): S, Json(q): Json<Sim>) -> Json<Value> {
    let out = physics::simulate(&q.motor, &q.rocket);
    let _ = a.db.lock().unwrap().execute("INSERT INTO sims(apogee) VALUES(?1)", params![out["summary"]["apogee_m"].as_f64().unwrap_or(0.0)]);
    Json(out)
}
async fn design(Json(g): Json<physics::Grain>) -> Json<Value> { Json(physics::design(&g)) }
async fn nozzle(Json(z): Json<physics::Noz>) -> Json<Value> { Json(physics::nozzle(&z)) }
async fn presets(State(a): S, Query(q): Q) -> Json<Value> {
    let c = a.db.lock().unwrap();
    let mut s = c.prepare("SELECT id,name,data FROM presets WHERE kind=?1 ORDER BY id").unwrap();
    let v: Vec<Value> = s.query_map(params![q.get("kind").cloned().unwrap_or_default()], |r| Ok(json!({"id": r.get::<_, i64>(0)?, "name": r.get::<_, String>(1)?,
        "data": serde_json::from_str::<Value>(&r.get::<_, String>(2)?).unwrap_or(json!({}))}))).unwrap().filter_map(|x| x.ok()).collect();
    Json(Value::Array(v))
}
async fn save_preset(State(a): S, Json(b): Json<Value>) -> StatusCode {
    let r = a.db.lock().unwrap().execute("INSERT OR REPLACE INTO presets(kind,name,data,user) VALUES(?1,?2,?3,1)", params![b["kind"].as_str().unwrap_or(""), b["name"].as_str().unwrap_or("Preset"), b["data"].to_string()]);
    if r.is_ok() { StatusCode::OK } else { StatusCode::BAD_REQUEST }
}
async fn save_motor(State(a): S, Json(b): Json<Value>) -> Json<Value> {
    let g = |k: &str| b[k].as_f64().unwrap_or(0.0);
    let r = a.db.lock().unwrap().execute("INSERT OR REPLACE INTO motors(name,diameter_mm,length_mm,total_mass_g,prop_mass_g,curve,user,design) VALUES(?1,?2,?3,?4,?5,?6,1,?7)",
        params![b["name"].as_str().unwrap_or("My motor"), g("diameter_mm"), g("length_mm"), g("total_mass_g"), g("prop_mass_g"), b["curve"].to_string(), b["design"].to_string()]);
    Json(json!({"ok": r.is_ok()}))
}
async fn motor_op(State(a): S, Json(b): Json<Value>) -> Json<Value> {
    let id = b["id"].as_i64().unwrap_or(-1);
    let c = a.db.lock().unwrap();
    let ok = match b["op"].as_str().unwrap_or("") {
        "delete" => c.execute("DELETE FROM motors WHERE id=?1 AND user=1", params![id]).is_ok(),
        "rename" => c.execute("UPDATE motors SET name=?2 WHERE id=?1 AND user=1", params![id, b["name"].as_str().unwrap_or("My motor")]).is_ok(),
        _ => false,
    };
    Json(json!({"ok": ok}))
}
async fn presets_all(State(a): S) -> Json<Value> {
    let c = a.db.lock().unwrap();
    let mut s = c.prepare("SELECT id,kind,name,user,data FROM presets ORDER BY kind,user,id").unwrap();
    let v: Vec<Value> = s.query_map([], |r| Ok(json!({"id": r.get::<_, i64>(0)?, "kind": r.get::<_, String>(1)?, "name": r.get::<_, String>(2)?, "user": r.get::<_, i64>(3)?,
        "data": serde_json::from_str::<Value>(&r.get::<_, String>(4)?).unwrap_or(json!({}))}))).unwrap().filter_map(|x| x.ok()).collect();
    Json(Value::Array(v))
}
async fn preset_op(State(a): S, Json(b): Json<Value>) -> Json<Value> {
    let id = b["id"].as_i64().unwrap_or(-1);
    let c = a.db.lock().unwrap();
    let ok = match b["op"].as_str().unwrap_or("") {
        "delete" => c.execute("DELETE FROM presets WHERE id=?1 AND user=1", params![id]).is_ok(),
        "rename" => c.execute("UPDATE presets SET name=?2 WHERE id=?1 AND user=1", params![id, b["name"].as_str().unwrap_or("Preset")]).is_ok(),
        "update" => c.execute("UPDATE presets SET data=?2 WHERE id=?1 AND user=1", params![id, b["data"].to_string()]).is_ok(),
        _ => false,
    };
    Json(json!({"ok": ok}))
}
async fn mesh(State(a): S, Query(q): Q, body: Bytes) -> (StatusCode, Json<Value>) {
    match cfd::parse_stl(&body) {
        Err(e) => (StatusCode::BAD_REQUEST, Json(json!({"error": e}))),
        Ok(t) => {
            let step = (t.len() / 2500).max(1);
            let prev: Vec<f32> = t.iter().step_by(step).flat_map(|x| x.to_vec()).collect();
            let (mut mn, mut mx) = ([f32::MAX; 3], [f32::MIN; 3]);
            for tr in &t { for i in 0..9 { mn[i % 3] = mn[i % 3].min(tr[i]); mx[i % 3] = mx[i % 3].max(tr[i]) } }
            let n = t.len();
            a.meshes.lock().unwrap().insert(q.get("name").cloned().unwrap_or("mesh".into()), t);
            (StatusCode::OK, Json(json!({"tris": n, "min": mn, "max": mx, "preview": prev})))
        }
    }
}
async fn run_cfd(State(a): S, Json(p): Json<cfd::Cfd>) -> (StatusCode, Json<Value>) {
    let m = p.mesh.as_ref().and_then(|n| a.meshes.lock().unwrap().get(n).cloned());
    match tokio::task::spawn_blocking(move || cfd::run(&p, m)).await.unwrap() {
        Ok((r, s)) => { *a.cfd.lock().unwrap() = Some(r); (StatusCode::OK, Json(s)) }
        Err(e) => (StatusCode::BAD_REQUEST, Json(json!({"error": e}))),
    }
}
async fn cfd_slice(State(a): S, Query(q): Q) -> Json<Value> {
    let g = a.cfd.lock().unwrap();
    let get = |k: &str| q.get(k).cloned().unwrap_or_default();
    Json(g.as_ref().map(|r| cfd::slice(r, &get("axis"), get("idx").parse().unwrap_or(0), &get("field"))).unwrap_or(json!({"w": 0, "h": 0, "data": [], "solid": []})))
}
async fn cfd_progress() -> Json<Value> { Json(json!({"step": cfd::STEP.load(Ordering::Relaxed), "total": cfd::TOTAL.load(Ordering::Relaxed)})) }
async fn cfd_cancel() -> StatusCode { cfd::CANCEL.store(true, Ordering::Relaxed); StatusCode::OK }
async fn cfd_frame(State(a): S, Query(q): Q) -> Json<Value> {
    let g = a.cfd.lock().unwrap();
    let get = |k: &str| q.get(k).cloned().unwrap_or_default();
    Json(g.as_ref().map(|r| cfd::slice_frame(r, &get("field"), get("k").parse().unwrap_or(0), get("vec") == "1")).unwrap_or(json!({"w": 0, "h": 0, "data": [], "solid": []})))
}
async fn save_bin(body: Bytes) -> StatusCode {
    let ok = tokio::task::spawn_blocking(move || rfd::FileDialog::new().add_filter("WebM video", &["webm"]).set_file_name("flow.webm").save_file()
        .map(|p| std::fs::write(p, &body).is_ok()).unwrap_or(false)).await.unwrap_or(false);
    if ok { StatusCode::OK } else { StatusCode::NO_CONTENT }
}
async fn save_file(Json(b): Json<Value>) -> StatusCode {
    let txt = b["text"].as_str().unwrap_or("").to_string();
    let ok = tokio::task::spawn_blocking(move || rfd::FileDialog::new().add_filter("NTAerospace project", &["nta"]).set_file_name("project.nta").save_file()
        .map(|p| std::fs::write(p, txt).is_ok()).unwrap_or(false)).await.unwrap_or(false);
    if ok { StatusCode::OK } else { StatusCode::NO_CONTENT }
}
async fn open_file() -> Json<Value> {
    let t = tokio::task::spawn_blocking(|| rfd::FileDialog::new().add_filter("NTAerospace project", &["nta"]).pick_file().and_then(|p| std::fs::read_to_string(p).ok())).await.unwrap_or(None);
    Json(json!({"text": t}))
}
async fn startup(State(a): S) -> Json<Value> { Json(json!({"text": a.startup})) }
fn curve(burn: f64, total: f64) -> String {
    let (t, f) = ([0.0, 0.03, 0.1, 0.3, 0.6, 0.9, 1.0], [0.0, 1.0, 0.7, 0.6, 0.55, 0.5, 0.0]);
    let mut area = 0.0;
    for i in 1..t.len() { area += 0.5 * (f[i] + f[i - 1]) * (t[i] - t[i - 1]) * burn }
    let s = total / area;
    let pts: Vec<String> = (0..t.len()).map(|i| format!("[{:.3},{:.2}]", t[i] * burn, f[i] * s)).collect();
    format!("[{}]", pts.join(","))
}
fn seed(c: &Connection, mig_p: bool, mig_m: bool) {
    // these motor and propellant numbers are only APPROXIMATE, check them with real data!
    let ins = "INSERT OR IGNORE INTO motors(name,diameter_mm,length_mm,total_mass_g,prop_mass_g,curve) VALUES(?1,?2,?3,?4,?5,?6)";
    let mut mnames: Vec<String> = vec![];
    for (n, d, l, tm, pm, cv) in [("A8 (approx.)", 18.0, 70.0, 16.2, 3.1, "[[0,0],[0.05,9.5],[0.15,6],[0.3,3.5],[0.55,2.5],[0.6,0]]"),
        ("C6 (approx.)", 18.0, 70.0, 24.0, 12.3, "[[0,0],[0.04,14],[0.1,10.5],[0.2,6],[0.4,5.2],[1.0,4.8],[1.6,4.5],[1.85,0]]"),
        ("D12 (approx.)", 24.0, 70.0, 43.8, 21.1, "[[0,0],[0.05,18],[0.2,16],[0.4,13],[0.8,11.5],[1.3,10],[1.6,9.5],[1.65,0]]")] {
        mnames.push(n.to_string());
        let _ = c.execute(ins, params![n, d, l, tm, pm, cv]);
    }
    // name, diameter mm, length mm, total mass g, propellant g, total impulse Ns, burn time s
    for (n, d, l, tm, pm, tot, burn) in [("13 mm A3 (approx.)", 13.0, 45.0, 8.0, 2.0, 2.2, 0.5), ("B4 (approx.)", 18.0, 70.0, 19.0, 6.2, 5.0, 1.1), ("B6 (approx.)", 18.0, 70.0, 18.5, 5.6, 5.0, 0.85),
        ("C5 (approx.)", 18.0, 70.0, 24.0, 12.0, 10.0, 1.9), ("C11 (approx.)", 18.0, 70.0, 23.0, 12.0, 10.0, 0.9), ("E9 (approx.)", 24.0, 95.0, 57.0, 27.0, 28.0, 3.1), ("E12 (approx.)", 24.0, 95.0, 58.0, 28.0, 29.0, 2.4),
        ("F15 (approx.)", 29.0, 124.0, 92.0, 42.0, 50.0, 3.3), ("F40 (approx.)", 29.0, 124.0, 96.0, 50.0, 76.0, 1.9),
        ("G generic (nominal)", 29.0, 124.0, 120.0, 65.0, 120.0, 1.6), ("H generic (nominal)", 38.0, 180.0, 250.0, 120.0, 240.0, 1.8), ("I generic (nominal)", 54.0, 250.0, 450.0, 240.0, 480.0, 2.2),
        ("J generic (nominal)", 54.0, 400.0, 800.0, 480.0, 960.0, 2.8), ("K generic (nominal)", 75.0, 480.0, 2000.0, 900.0, 1800.0, 3.5)] {
        mnames.push(n.to_string());
        let _ = c.execute(ins, params![n, d, l, tm, pm, curve(burn, tot)]);
    }
    if mig_m {
        let list = mnames.iter().map(|n| format!("'{}'", n.replace('\'', "''"))).collect::<Vec<_>>().join(",");
        let _ = c.execute(&format!("UPDATE motors SET user=1 WHERE name NOT IN ({})", list), []);
    }
    let rows: Vec<(&str, &str, &str)> = vec![
        ("body", "Model rocket (C6)", r#"{"motor":"2","dry":150,"dia":41,"cd":0.45,"ang":3,"wind":0,"rail":1,"chd":45,"dep":100,"rty":"parachute","grav":"","dens":"","v0":0,"h0":0,"area":""}"#),
        ("body", "High-power rocket (needs a big motor)", r#"{"motor":"none","dry":1800,"dia":54,"cd":0.5,"ang":3,"wind":0,"rail":2,"chd":90,"dep":300,"rty":"parachute","grav":"","dens":"","v0":0,"h0":0,"area":""}"#),
        ("body", "Cannonball (sea level)", r#"{"motor":"none","dry":2700,"dia":100,"cd":0.47,"ang":45,"wind":0,"rail":0,"chd":1,"dep":0,"rty":"none","grav":"","dens":"","v0":300,"h0":0,"area":""}"#),
        ("body", "Skydiver (belly-down)", r#"{"motor":"none","dry":80,"dia":300,"cd":1.0,"ang":0,"wind":0,"rail":0,"chd":1,"dep":0,"rty":"none","grav":"","dens":"","v0":0,"h0":4000,"area":0.7}"#),
        ("body", "Projectile on the Moon (vacuum)", r#"{"motor":"none","dry":1000,"dia":50,"cd":0.5,"ang":45,"wind":0,"rail":0,"chd":1,"dep":0,"rty":"none","grav":1.62,"dens":0,"v0":100,"h0":0,"area":""}"#),
        ("motor", "Small: 2 grains, 25 mm", r#"{"shape":"bates","n":2,"od":25,"ci":11,"len":50,"nt":5.5,"ne2":12}"#),
        ("motor", "Medium: 3 grains, 38 mm", r#"{"shape":"bates","n":3,"od":38,"ci":17,"len":70,"nt":10,"ne2":22}"#),
        ("motor", "Large: 4 grains, 54 mm", r#"{"shape":"bates","n":4,"od":54,"ci":24,"len":100,"nt":17,"ne2":37.5}"#),
        ("motor", "Star grain, 54 mm", r#"{"shape":"star","n":3,"od":54,"ci":16,"so":44,"np":5,"len":100,"nt":18.5,"ne2":40.5}"#),
        ("motor", "Finocyl, 54 mm", r#"{"shape":"finocyl","n":2,"od":54,"ci":20,"so":44,"np":4,"fw":4,"len":120,"nt":16,"ne2":35}"#),
        ("motor", "Moon burner, 54 mm", r#"{"shape":"moon","n":3,"od":54,"ci":26,"off":7,"len":100,"nt":14.5,"ne2":32}"#),
        ("motor", "Rod and tube, 54 mm", r#"{"shape":"rod","n":3,"od":54,"ci":36,"rod":16,"len":100,"nt":18.5,"ne2":40.5}"#),
        ("motor", "End burner, 38 mm", r#"{"shape":"endburner","n":1,"od":38,"len":120,"nt":2.5,"ne2":5.5}"#),
        ("propellant", "KNSU (approx.)", r#"{"rho":1800,"a":8.26,"ne":0.319,"k":1.133,"tc":1720,"mm":42,"law":"single"}"#),
        // "kndx" uses the table from Nakka. a and ne here only work from 2.57 to 5.93 MPa
        ("propellant", "KNDX (approx.)", r#"{"rho":1800,"a":3.841,"ne":0.688,"k":1.131,"tc":1710,"mm":42.42,"law":"kndx"}"#),
        ("nozzle", "Small conical, 15 degrees", r#"{"nt":5.5,"ne2":12,"nch":25,"nthc":30,"ntype":"cone","nthd":15,"nthn":30,"nthe":8,"nlf":80,"npc":5,"npa":101.3,"ntc":1720,"nk":1.133,"nr":198}"#),
        ("nozzle", "Medium bell, sea level", r#"{"nt":10,"ne2":22,"nch":38,"nthc":30,"ntype":"bell","nthd":15,"nthn":30,"nthe":8,"nlf":80,"npc":5,"npa":101.3,"ntc":1720,"nk":1.133,"nr":198}"#),
        ("nozzle", "High-expansion bell, upper stage", r#"{"nt":10,"ne2":40,"nch":38,"nthc":30,"ntype":"bell","nthd":15,"nthn":32,"nthe":6,"nlf":85,"npc":5,"npa":10,"ntc":1720,"nk":1.133,"nr":198}"#),
        ("cfd", "Sphere in air, 20 m/s", r#"{"shape":"sphere","len":0.1,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Ellipsoid, 2:1", r#"{"shape":"ellipsoid","len":0.2,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Cone, tip first", r#"{"shape":"cone","len":0.2,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Capsule", r#"{"shape":"capsule","len":0.3,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Cube", r#"{"shape":"box","len":0.1,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Blunt cylinder, axial", r#"{"shape":"cylinder","len":0.1,"dm":0.1,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Cylinder, cross-flow", r#"{"shape":"cylx","len":0.1,"dm":0.4,"uu":20,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "Rocket body in air, 30 m/s", r#"{"shape":"rocket","len":0.5,"dm":0.05,"uu":30,"rh":1.225,"mu":0.0000181,"res":12,"stp":200,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "NACA 0012, 0 degrees", r#"{"shape":"airfoil","len":0.2,"dm":0.8,"uu":30,"rh":1.225,"mu":0.0000181,"res":16,"stp":250,"fluid":"Air","thick":12,"camb":0,"aoa":0}"#),
        ("cfd", "NACA 0012, 8 degrees", r#"{"shape":"airfoil","len":0.2,"dm":0.8,"uu":30,"rh":1.225,"mu":0.0000181,"res":16,"stp":250,"fluid":"Air","thick":12,"camb":0,"aoa":8}"#),
        ("cfd", "NACA 2412, 4 degrees", r#"{"shape":"airfoil","len":0.2,"dm":0.8,"uu":30,"rh":1.225,"mu":0.0000181,"res":16,"stp":250,"fluid":"Air","thick":12,"camb":2,"aoa":4}"#),
        ("cfd", "Cylinder in water, 2 m/s", r#"{"shape":"cylinder","len":0.2,"dm":0.05,"uu":2,"rh":998,"mu":0.001,"res":12,"stp":200,"fluid":"Water","thick":12,"camb":0,"aoa":0}"#),
    ];
    if mig_p {
        // old presets didn't save who made them, so if it's not a built-in name it's the user's
        let list = rows.iter().map(|(k, n, _)| format!("'{}|{}'", k, n)).collect::<Vec<_>>().join(",");
        let _ = c.execute(&format!("UPDATE presets SET user=1 WHERE (kind||'|'||name) NOT IN ({})", list), []);
    }
    let _ = c.execute("DELETE FROM presets WHERE user=0", []);
    for (k, n, d) in rows { let _ = c.execute("INSERT OR IGNORE INTO presets(kind,name,data,user) VALUES(?1,?2,?3,0)", params![k, n, d]); }
}
fn main() {
    let base = std::env::var("APPDATA").or_else(|_| std::env::var("HOME").map(|h| format!("{h}/.local/share"))).unwrap_or(".".into());
    let dir = std::path::Path::new(&base).join("NTAerospace");
    let _ = std::fs::create_dir_all(&dir);
    let c = Connection::open(dir.join("ntaerospace.db")).unwrap();
    c.execute_batch("CREATE TABLE IF NOT EXISTS motors(id INTEGER PRIMARY KEY,name TEXT,diameter_mm REAL,length_mm REAL,total_mass_g REAL,prop_mass_g REAL,curve TEXT);
        CREATE TABLE IF NOT EXISTS sims(id INTEGER PRIMARY KEY,ts DATETIME DEFAULT CURRENT_TIMESTAMP,apogee REAL);
        CREATE TABLE IF NOT EXISTS presets(id INTEGER PRIMARY KEY,kind TEXT,name TEXT,data TEXT);").unwrap();
    let _ = c.execute_batch("CREATE UNIQUE INDEX IF NOT EXISTS ux_motor ON motors(name); CREATE UNIQUE INDEX IF NOT EXISTS ux_pre ON presets(kind,name);");
    let mig_p = c.execute("ALTER TABLE presets ADD COLUMN user INTEGER DEFAULT 0", []).is_ok();
    let mig_m = c.execute("ALTER TABLE motors ADD COLUMN user INTEGER DEFAULT 0", []).is_ok();
    let _ = c.execute("ALTER TABLE motors ADD COLUMN design TEXT", []);
    seed(&c, mig_p, mig_m);
    let startup_text = std::env::args().nth(1).filter(|p| p.to_lowercase().ends_with(".nta")).and_then(|p| std::fs::read_to_string(p).ok());
    let app = Arc::new(App { db: Mutex::new(c), meshes: Mutex::new(HashMap::new()), cfd: Mutex::new(None), startup: startup_text });
    let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    l.set_nonblocking(true).unwrap();
    let port = l.local_addr().unwrap().port();
    std::thread::spawn(move || {
        tokio::runtime::Runtime::new().unwrap().block_on(async move {
            let router = Router::new().route("/", get(index)).route("/api/motors", get(motors)).route("/api/motors/save", post(save_motor)).route("/api/motors/op", post(motor_op)).route("/api/presets/all", get(presets_all)).route("/api/presets/op", post(preset_op)).route("/api/simulate", post(simulate))
                .route("/api/design", post(design)).route("/api/nozzle", post(nozzle)).route("/api/presets", get(presets).post(save_preset))
                .route("/api/mesh", post(mesh)).route("/api/cfd", post(run_cfd)).route("/api/cfd/slice", get(cfd_slice)).route("/api/cfd/progress", get(cfd_progress)).route("/api/cfd/cancel", get(cfd_cancel)).route("/api/cfd/frame", get(cfd_frame)).route("/api/savebin", post(save_bin))
                .route("/api/save", post(save_file)).route("/api/open", get(open_file)).route("/api/startup", get(startup))
                
                .layer(DefaultBodyLimit::max(512 * 1024 * 1024)).with_state(app);
            axum::serve(tokio::net::TcpListener::from_std(l).unwrap(), router).await.unwrap();
        })
    });
    use tao::{event::{Event, WindowEvent}, event_loop::{ControlFlow, EventLoop}, window::WindowBuilder};
    let ev = EventLoop::new();
    let win = WindowBuilder::new().with_title("NTAerospace").with_inner_size(tao::dpi::LogicalSize::new(1360.0, 860.0)).build(&ev).unwrap();
    // WebView2 tries to write next to the exe, but we can't write in Program Files
    std::env::set_var("WEBVIEW2_USER_DATA_FOLDER", dir.join("webview"));
    let _wv = wry::WebViewBuilder::new().with_url(&format!("http://127.0.0.1:{port}/")).build(&win).unwrap();
    ev.run(move |e, _, cf| {
        *cf = ControlFlow::Wait;
        if let Event::WindowEvent { event: WindowEvent::CloseRequested, .. } = e { *cf = ControlFlow::Exit }
    });
}
