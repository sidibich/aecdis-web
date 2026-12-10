//! AECDIS 2000 Clone - Tauri Backend

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use tauri::{AppHandle, Emitter, Manager, State};
use tokio::sync::mpsc;
use tokio_serial::SerialPortBuilderExt;

// ============================================
// TYPES (matching frontend)
// ============================================

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct GeoPosition { lat: f64, lon: f64 }

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct AisTarget { mmsi: u32, name: String, position: GeoPosition, sog: f64, cog: f64, hdg: Option<f64>, cpa: f64, tcpa: f64, risk: String }

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct OwnShip { position: GeoPosition, sog: f64, cog: f64, hdg: f64 }

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct InstrumentReading { id: String, value: f64, unit: String, label: String }

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Alarm { id: String, priority: String, category: String, title: String, message: String, time: String, acknowledged: bool }

// ============================================
// NMEA PARSER
// ============================================

struct NmeaParser;

impl NmeaParser {
    fn parse(&self, line: &str) -> Option<NmeaSentence> {
        let line = line.trim();
        if !line.starts_with('$') && !line.starts_with('!') { return None; }
        let (sentence, checksum_str) = if let Some(idx) = line.rfind('*') { (&line[1..idx], &line[idx+1..]) } else { (&line[1..], \"\") };
        if !checksum_str.is_empty() {
            let expected = self.checksum(sentence);
            let actual = u8::from_str_radix(checksum_str, 16).ok()?;
            if expected != actual { return None; }
        }
        let parts: Vec<&str> = sentence.split(',').collect();
        if parts.is_empty() || parts[0].len() < 3 { return None; }
        let talker_type = parts[0];
        let talker = &talker_type[0..2];
        let sentence_type = &talker_type[2..];
        let fields = parts[1..].iter().map(|s| s.to_string()).collect();
        Some(NmeaSentence { talker: talker.to_string(), sentence_type: sentence_type.to_string(), fields, raw: line.to_string() })
    }
    fn checksum(&self, sentence: &str) -> u8 { let mut cs = 0u8; for b in sentence.bytes() { cs ^= b; } cs }
}

#[derive(Debug, Clone)]
struct NmeaSentence { talker: String, sentence_type: String, fields: Vec<String>, raw: String }

impl NmeaSentence {
    fn get(&self, index: usize) -> Option<&str> { self.fields.get(index).map(|s| s.as_str()) }
    fn get_parsed<T: std::str::FromStr>(&self, index: usize) -> Option<T> { self.get(index)?.parse().ok() }
}

// ============================================
// AIS COLLISION AVOIDANCE
// ============================================

struct AisCollisionEngine { own_ship: Option<OwnShipCa>, targets: HashMap<u32, EnhancedAisTarget>, config: CollisionConfig }

#[derive(Debug, Clone)] struct OwnShipCa { position: GeoPosition, sog: f64, cog: f64, hdg: f64, length: f64, beam: f64 }

#[derive(Debug, Clone)] struct EnhancedAisTarget { mmsi: u32, name: String, position: GeoPosition, sog: f64, cog: f64, hdg: Option<f64>, cpa: f64, tcpa: f64, risk: String, colregs: String, maneuver: Option<ManeuverRecommendation> }

#[derive(Debug, Clone)] struct ManeuverRecommendation { maneuver_type: String, course_change: f64, speed_change: f64, urgency: String, rule: u8, description: String }

#[derive(Debug, Clone)] struct CollisionConfig { cpa_limit: f64, tcpa_limit: f64, safe_cpa: f64, safe_tcpa: f64 }

impl Default for CollisionConfig { fn default() -> Self { Self { cpa_limit: 1.0, tcpa_limit: 12.0, safe_cpa: 0.5, safe_tcpa: 6.0 } } }

impl AisCollisionEngine {
    fn new(config: CollisionConfig) -> Self { Self { config, own_ship: None, targets: HashMap::new() } }
    fn set_own_ship(&mut self, ship: OwnShipCa) { self.own_ship = Some(ship); }
    fn update_target(&mut self, mmsi: u32, name: String, position: GeoPosition, sog: f64, cog: f64, hdg: Option<f64>) {
        if let Some(own) = &self.own_ship {
            let (cpa, tcpa) = self.calculate_cpa_tcpa(own, &position, sog, cog);
            let risk = self.assess_risk(cpa, tcpa);
            let colregs = self.determine_colregs(own, &position, cog);
            let maneuver = if risk == \"danger\" || risk == \"critical\" { Some(self.recommend_maneuver(own, &position, sog, cog, cpa, tcpa, &colregs)) } else { None };
            self.targets.insert(mmsi, EnhancedAisTarget { mmsi, name, position, sog, cog, hdg, cpa, tcpa, risk, colregs, maneuver });
        }
    }
    fn calculate_cpa_tcpa(&self, own: &OwnShipCa, target_pos: &GeoPosition, target_sog: f64, target_cog: f64) -> (f64, f64) {
        let (bearing, distance) = self.inverse(own.position, *target_pos);
        let own_vx = own.sog * own.cog.to_radians().sin(); let own_vy = own.sog * own.cog.to_radians().cos();
        let tgt_vx = target_sog * target_cog.to_radians().sin(); let tgt_vy = target_sog * target_cog.to_radians().cos();
        let rel_vx = tgt_vx - own_vx; let rel_vy = tgt_vy - own_vy; let rel_speed = (rel_vx * rel_vx + rel_vy * rel_vy).sqrt();
        if rel_speed < 0.1 { return (distance, 999.0); }
        let rel_pos_x = distance * bearing.to_radians().sin(); let rel_pos_y = distance * bearing.to_radians().cos();
        let tcpa_hours = -(rel_pos_x * rel_vx + rel_pos_y * rel_vy) / (rel_speed * rel_speed);
        let cpa_pos_x = rel_pos_x + rel_vx * tcpa_hours; let cpa_pos_y = rel_pos_y + rel_vy * tcpa_hours;
        let cpa = (cpa_pos_x * cpa_pos_x + cpa_pos_y * cpa_pos_y).sqrt();
        (cpa, tcpa_hours * 60.0)
    }
    fn inverse(&self, from: GeoPosition, to: GeoPosition) -> (f64, f64) {
        let lat1 = from.lat.to_radians(); let lon1 = from.lon.to_radians(); let lat2 = to.lat.to_radians(); let lon2 = to.lon.to_radians();
        let dlat = lat2 - lat1; let dlon = lon2 - lon1;
        let a = (dlat / 2.0).sin().powi(2) + lat1.cos() * lat2.cos() * (dlon / 2.0).sin().powi(2);
        let c = 2.0 * a.sqrt().atan2((1.0 - a).sqrt());
        let distance = 6371000.0 * c / 1852.0;
        let y = dlon.sin() * lat2.cos(); let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
        let bearing = y.atan2(x).to_degrees(); ((bearing + 360.0) % 360.0, distance)
    }
    fn assess_risk(&self, cpa: f64, tcpa: f64) -> String {
        if cpa < self.config.safe_cpa && tcpa < self.config.safe_tcpa && tcpa > 0.0 { \"critical\" }
        else if cpa < self.config.cpa_limit && tcpa < self.config.tcpa_limit && tcpa > 0.0 { \"danger\" }
        else if cpa < self.config.cpa_limit * 2.0 && tcpa < self.config.tcpa_limit * 2.0 && tcpa > 0.0 { \"caution\" }
        else { \"safe\" }
    }
    fn determine_colregs(&self, own: &OwnShipCa, target_pos: &GeoPosition, target_cog: f64) -> String {
        let (bearing_to_target, _) = self.inverse(own.position, *target_pos);
        let relative_bearing = (bearing_to_target - own.hdg + 360.0) % 360.0;
        let (bearing_from_target, _) = self.inverse(*target_pos, own.position);
        let target_aspect = (bearing_from_target - target_cog + 360.0) % 360.0;
        if relative_bearing < 5.0 || relative_bearing > 355.0 { if target_aspect > 175.0 && target_aspect < 185.0 { \"HeadOn (Rule 14)\" } else { \"Crossing (Rule 15)\" } }
        else if relative_bearing > 5.0 && relative_bearing < 112.5 { \"Crossing - Give Way (Rule 15)\" }
        else if relative_bearing > 247.5 && relative_bearing < 355.0 { \"Crossing - Stand On (Rule 15)\" }
        else { \"Overtaking (Rule 13)\" }
    }
    fn recommend_maneuver(&self, own: &OwnShipCa, target_pos: &GeoPosition, target_sog: f64, target_cog: f64, cpa: f64, tcpa: f64, colregs: &str) -> ManeuverRecommendation {
        if colregs.contains(\"HeadOn\") { ManeuverRecommendation { maneuver_type: \"CourseToStarboard\".to_string(), course_change: 30.0, speed_change: own.sog, urgency: \"Urgent\".to_string(), rule: 14, description: \"Head-on: Alter course to starboard (Rule 14)\".to_string() } }
        else if colregs.contains(\"Give Way\") { ManeuverRecommendation { maneuver_type: \"CourseToStarboard\".to_string(), course_change: 45.0, speed_change: own.sog * 0.8, urgency: \"Urgent\".to_string(), rule: 15, description: \"Crossing: Give way to starboard (Rule 15)\".to_string() } }
        else if colregs.contains(\"Overtaking\") { ManeuverRecommendation { maneuver_type: \"CourseToStarboard\".to_string(), course_change: 20.0, speed_change: own.sog, urgency: \"Advisory\".to_string(), rule: 13, description: \"Overtaking: Keep clear (Rule 13)\".to_string() } }
        else { ManeuverRecommendation { maneuver_type: \"ReduceSpeed\".to_string(), course_change: 0.0, speed_change: own.sog * 0.7, urgency: \"Advisory\".to_string(), rule: 17, description: \"Uncertain: Reduce speed and assess\".to_string() } }
    }
    fn get_targets(&self) -> Vec<AisTarget> { self.targets.values().map(|t| AisTarget { mmsi: t.mmsi, name: t.name.clone(), position: t.position.clone(), sog: t.sog, cog: t.cog, hdg: t.hdg, cpa: t.cpa, tcpa: t.tcpa, risk: t.risk.clone() }).collect() }
}

// ============================================
// SERIAL PORT MANAGER
// ============================================

struct SerialManager { ports: Arc<Mutex<HashMap<String, tokio::task::JoinHandle<()>>>> }

impl SerialManager {
    fn new() -> Self { Self { ports: Arc::new(Mutex::new(HashMap::new())) } }
    async fn list_ports(&self) -> Vec<String> { tokio_serial::available_ports().unwrap_or_default().into_iter().map(|p| p.port_name).collect() }
    fn open_port(&self, port_name: &str, baud_rate: u32, app: AppHandle) -> Result<(), String> {
        let port = tokio_serial::new(port_name, baud_rate).open_native_async().map_err(|e| e.to_string())?;
        let (mut reader, mut writer) = tokio::io::split(port);
        let parser = NmeaParser;
        let mut ais_engine = AisCollisionEngine::new(CollisionConfig::default());
        ais_engine.set_own_ship(OwnShipCa { position: GeoPosition { lat: 59.3293, lon: 18.0686 }, sog: 12.5, cog: 45.0, hdg: 47.0, length: 100.0, beam: 20.0 });
        let app_clone = app.clone();
        let handle = tokio::spawn(async move {
            let mut buf = vec![0u8; 1024]; let mut line_buf = String::new();
            loop {
                match reader.read(&mut buf).await {
                    Ok(0) => break, Ok(n) => {
                        line_buf.push_str(&String::from_utf8_lossy(&buf[..n]));
                        while let Some(idx) = line_buf.find('\n') {
                            let line = line_buf[..idx].trim_end_matches('\r').to_string(); line_buf = line_buf[idx + 1..].to_string();
                            if let Some(sentence) = parser.parse(&line) { Self::process_sentence(&sentence, &mut ais_engine, &app_clone).await; }
                        }
                    }
                    Err(e) => { eprintln!(\"Serial read error: {}\", e); break; }
                }
            }
        });
        self.ports.lock().unwrap().insert(port_name.to_string(), handle); Ok(())
    }
    async fn process_sentence(sentence: &NmeaSentence, ais_engine: &mut AisCollisionEngine, app: &AppHandle) {
        match sentence.sentence_type.as_str() {
            \"RMC\" | \"GGA\" | \"GNS\" => { if let Some(fix) = Self::parse_position(sentence) { let _ = app.emit(\"gnss-update\", &fix); } }
            \"HDT\" | \"HDG\" => { if let Some(hdg) = Self::parse_heading(sentence) { let _ = app.emit(\"heading-update\", &hdg); } }
            \"VTG\" => { if let Some((cog, sog)) = Self::parse_vtg(sentence) { let _ = app.emit(\"cog-sog-update\", &serde_json::json!({ \"cog\": cog, \"sog\": sog })); } }
            \"VDM\" | \"VDO\" => { if let Some(ais) = Self::parse_ais(sentence) { ais_engine.update_target(ais.mmsi, ais.name, ais.position, ais.sog, ais.cog, ais.hdg); let targets = ais_engine.get_targets(); let _ = app.emit(\"ais-targets\", &targets); for target in &targets { if target.risk == \"danger\" || target.risk == \"critical\" { let alarm = Alarm { id: uuid::Uuid::new_v4().to_string(), priority: if target.risk == \"critical\" { \"emergency\" } else { \"alarm\" }.to_string(), category: \"AIS\".to_string(), title: \"Collision Risk\".to_string(), message: format!(\"{} CPA: {:.2}nm TCPA: {:.0}min\", target.name, target.cpa, target.tcpa), time: chrono::Utc::now().to_rfc3339(), acknowledged: false }; let _ = app.emit(\"alarm\", &alarm); } } } }
            \"DPT\" => { if let Some(depth) = Self::parse_depth(sentence) { let _ = app.emit(\"depth-update\", &depth); } }
            \"MWV\" => { if let Some((speed, angle, is_true)) = Self::parse_wind(sentence) { let _ = app.emit(\"wind-update\", &serde_json::json!({ \"speed\": speed, \"angle\": angle, \"true\": is_true })); } }
            _ => {}
        }
    }
    fn parse_position(sentence: &NmeaSentence) -> Option<OwnShip> {
        if sentence.sentence_type == \"RMC\" { let status = sentence.get(1)?; if status != \"A\" { return None; } let lat = sentence.get_parsed::<f64>(2)? / 100.0; let lat_dir = sentence.get(3)?; let lon = sentence.get_parsed::<f64>(4)? / 100.0; let lon_dir = sentence.get(5)?; let sog = sentence.get_parsed::<f64>(6)?; let cog = sentence.get_parsed::<f64>(7)?; let mut lat = lat; let mut lon = lon; if lat_dir == \"S\" { lat = -lat; } if lon_dir == \"W\" { lon = -lon; } Some(OwnShip { position: GeoPosition { lat, lon }, sog, cog, hdg: cog }) } else if sentence.sentence_type == \"GGA\" { let lat = sentence.get_parsed::<f64>(1)? / 100.0; let lat_dir = sentence.get(2)?; let lon = sentence.get_parsed::<f64>(3)? / 100.0; let lon_dir = sentence.get(4)?; let mut lat = lat; let mut lon = lon; if lat_dir == \"S\" { lat = -lat; } if lon_dir == \"W\" { lon = -lon; } Some(OwnShip { position: GeoPosition { lat, lon }, sog: 0.0, cog: 0.0, hdg: 0.0 }) } else { None }
    }
    fn parse_heading(sentence: &NmeaSentence) -> Option<f64> {
        if sentence.sentence_type == \"HDT\" { sentence.get_parsed(0) } else if sentence.sentence_type == \"HDG\" { let hdg = sentence.get_parsed::<f64>(0)?; let dev = sentence.get_parsed::<f64>(2).unwrap_or(0.0); let var = sentence.get_parsed::<f64>(4).unwrap_or(0.0); let dev_dir = sentence.get(3).unwrap_or(\"E\"); let var_dir = sentence.get(5).unwrap_or(\"E\"); let mut true_hdg = hdg; if dev_dir == \"W\" { true_hdg -= dev; } else { true_hdg += dev; } if var_dir == \"W\" { true_hdg -= var; } else { true_hdg += var; } Some((true_hdg + 360.0) % 360.0) } else { None }
    }
    fn parse_vtg(sentence: &NmeaSentence) -> Option<(f64, f64)> { if sentence.sentence_type == \"VTG\" { let cog = sentence.get_parsed(0)?; let sog = sentence.get_parsed(4)?; Some((cog, sog)) } else { None } }
    fn parse_depth(sentence: &NmeaSentence) -> Option<f64> { if sentence.sentence_type == \"DPT\" { let depth = sentence.get_parsed::<f64>(0)?; let offset = sentence.get_parsed::<f64>(1).unwrap_or(0.0); Some(depth + offset) } else { None } }
    fn parse_wind(sentence: &NmeaSentence) -> Option<(f64, f64, bool)> { if sentence.sentence_type == \"MWV\" { let angle = sentence.get_parsed(0)?; let reference = sentence.get(1)?; let speed = sentence.get_parsed(2)?; let _units = sentence.get(3)?; Some((speed, angle, reference == \"T\")) } else { None } }
    fn parse_ais(sentence: &NmeaSentence) -> Option<serde_json::Value> { None }
    fn close_port(&self, port_name: &str) { if let Some(handle) = self.ports.lock().unwrap().remove(port_name) { handle.abort(); } }
}

// ============================================
// TAURI COMMANDS
// ============================================

#[tauri::command] async fn list_serial_ports(serial: State<'_, SerialManager>) -> Result<Vec<String>, String> { Ok(serial.list_ports().await) }
#[tauri::command] async fn open_serial_port(port: String, baud: u32, serial: State<'_, SerialManager>, app: AppHandle) -> Result<(), String> { serial.open_port(&port, baud, app) }
#[tauri::command] async fn close_serial_port(port: String, serial: State<'_, SerialManager>) -> Result<(), String> { serial.close_port(&port); Ok(()) }
#[tauri::command] async fn send_nmea(port: String, sentence: String, serial: State<'_, SerialManager>) -> Result<(), String> { Ok(()) }
#[tauri::command] async fn get_demo_ais_targets() -> Vec<AisTarget> { vec![ AisTarget { mmsi: 219012345, name: \"MAERSK ESSEX\".to_string(), position: GeoPosition { lat: 59.33, lon: 18.07 }, sog: 18.5, cog: 45.0, hdg: Some(47.0), cpa: 0.8, tcpa: 12.0, risk: \"caution\".to_string() }, AisTarget { mmsi: 265789012, name: \"STENA SCANDINAVICA\".to_string(), position: GeoPosition { lat: 59.31, lon: 18.12 }, sog: 22.0, cog: 225.0, hdg: Some(227.0), cpa: 0.3, tcpa: 8.0, risk: \"danger\".to_string() }, AisTarget { mmsi: 230123456, name: \"VIKING GRACE\".to_string(), position: GeoPosition { lat: 59.35, lon: 18.02 }, sog: 15.2, cog: 135.0, hdg: Some(137.0), cpa: 2.1, tcpa: 25.0, risk: \"safe\".to_string() }, AisTarget { mmsi: 219876543, name: \"COLUMBUS\".to_string(), position: GeoPosition { lat: 59.29, lon: 18.15 }, sog: 8.5, cog: 315.0, hdg: Some(317.0), cpa: 0.15, tcpa: 4.0, risk: \"critical\".to_string() } ] }
#[tauri::command] async fn get_demo_instruments() -> Vec<InstrumentReading> { vec![ InstrumentReading { id: \"sog\".to_string(), value: 12.5, unit: \"kn\".to_string(), label: \"SOG\".to_string() }, InstrumentReading { id: \"cog\".to_string(), value: 45.0, unit: \"°\".to_string(), label: \"COG\".to_string() }, InstrumentReading { id: \"hdg\".to_string(), value: 47.0, unit: \"°\".to_string(), label: \"HDG\".to_string() }, InstrumentReading { id: \"stw\".to_string(), value: 12.0, unit: \"kn\".to_string(), label: \"STW\".to_string() }, InstrumentReading { id: \"depth\".to_string(), value: 28.5, unit: \"m\".to_string(), label: \"Depth\".to_string() }, InstrumentReading { id: \"wind\".to_string(), value: 15.0, unit: \"kn\".to_string(), label: \"Wind\".to_string() }, InstrumentReading { id: \"rot\".to_string(), value: 0.0, unit: \"°/min\".to_string(), label: \"ROT\".to_string() }, InstrumentReading { id: \"xte\".to_string(), value: 0.05, unit: \"nm\".to_string(), label: \"XTE\".to_string() } ] }

// ============================================
// MAIN
// ============================================

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    tauri::Builder::default()
        .plugin(tauri_plugin_opener::init())
        .manage(SerialManager::new())
        .invoke_handler(tauri::generate_handler![
            list_serial_ports, open_serial_port, close_serial_port, send_nmea, get_demo_ais_targets, get_demo_instruments,
        ])
        .run(tauri::generate_context!())
        .expect(\"error while running tauri application\");
}

fn main() { run(); }
