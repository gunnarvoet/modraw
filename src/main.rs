use regex::bytes::Regex;
use std::env;
use std::fs::File;
use std::io::{self, Read};

// --- 1. Data Structures ---

#[derive(Debug, Default, Clone)]
pub struct Calibration {
    pub sn: String,
    pub ta0: f64,
    pub ta1: f64,
    pub ta2: f64,
    pub ta3: f64,
    pub toffset: f64,
    pub g: f64,
    pub h: f64,
    pub i: f64,
    pub j: f64,
    pub pcor: f64,
    pub tcor: f64,
    pub pa0: f64,
    pub pa1: f64,
    pub pa2: f64,
    pub ptca0: f64,
    pub ptca1: f64,
    pub ptca2: f64,
    pub ptcb0: f64,
    pub ptcb1: f64,
    pub ptcb2: f64,
    pub ptempa0: f64,
    pub ptempa1: f64,
    pub ptempa2: f64,
    pub poffset: f64,
}

struct CtdRecord {
    time: f64,
    temp: f64,
    cond: f64,
    pres: f64,
}

struct GpsRecord {
    time: f64,
    lat: f64,
    lon: f64,
}

// --- 2. The Processor (Logic & Conversion) ---

struct Processor {
    cal: Calibration,
}

impl Processor {
    fn new(header: &str) -> Self {
        Self {
            cal: parse_cal_v2(header),
        }
    }

    fn parse_ctd_chunk(&self, chunk: &[u8], unix_ts: f64) -> Option<CtdRecord> {
        if chunk.len() < 38 {
            return None;
        }
        let data_part = &chunk[16..];
        let t_raw = parse_hex(&data_part[0..6]);
        let c_raw = parse_hex(&data_part[6..12]);
        let p_raw = parse_hex(&data_part[12..18]);
        let pt_raw = parse_hex(&data_part[18..22]);

        if t_raw == 0 {
            return None;
        }

        let t = self.calc_temp(t_raw);
        let p = self.calc_pres(p_raw, pt_raw);
        let c = self.calc_cond(c_raw, t, p);

        Some(CtdRecord {
            time: unix_ts,
            temp: t,
            cond: c,
            pres: p,
        })
    }

    /// Searches the file header for a numeric time offset,
    /// ignoring Matlab-style comments starting with `%`.
    ///
    /// # Arguments
    /// * `header` - A string slice containing the .modraw header metadata.
    ///
    /// # Returns
    /// The numeric offset as an `f64`. Returns `0.0` if no valid offset is found.
    fn get_header_offset(header: &str) -> f64 {
        for line in header.lines() {
            let trimmed = line.trim();

            // 1. Skip comments and empty lines
            if trimmed.starts_with('%') || trimmed.is_empty() {
                continue;
            }

            // 2. Identify key lines (Case-Insensitive)
            let lower = trimmed.to_lowercase();
            if lower.contains("offset_time") || lower.contains("system_time") {
                // 3. Extract the value after the '='
                if let Some(val_part) = trimmed.split('=').nth(1) {
                    // Clean up spaces and Matlab quotes
                    let cleaned = val_part.trim().replace('\'', "");

                    if let Ok(val) = cleaned.parse::<f64>() {
                        // Success: We found a numeric value on a non-comment line
                        return val;
                    }
                }
            }
        }

        // Fallback if no valid offset is found
        eprintln!(
            "Warning: No valid numeric OFFSET_TIME found in header. Time may default to 1970."
        );
        0.0
    }

    fn parse_gps_gga(
        &self,
        raw_payload: &[u8],
        laptop_ts_raw: f64,
        header_offset: f64,
    ) -> Option<GpsRecord> {
        let s = std::str::from_utf8(raw_payload).unwrap_or("");
        let parts: Vec<&str> = s.split(',').collect();

        // GPGGA format: $GPGGA, UTC, Lat, N/S, Lon, E/W, Quality...
        if parts.len() < 6 {
            return None;
        }

        let lat = self.nmea_to_dd(parts[2], parts[3]);
        let lon = self.nmea_to_dd(parts[4], parts[5]);

        // Matlab logic: (Raw / 100) + Offset
        let unix_ts = (laptop_ts_raw / 100.0) + header_offset;

        Some(GpsRecord {
            time: unix_ts,
            lat,
            lon,
        })
    }

    fn nmea_to_dd(&self, value: &str, dir: &str) -> f64 {
        if value.len() < 4 {
            return 0.0;
        }
        let dot_idx = value.find('.').unwrap_or(0);
        let (deg_str, min_str) = value.split_at(dot_idx - 2);

        let d = deg_str.parse::<f64>().unwrap_or(0.0);
        let m = min_str.parse::<f64>().unwrap_or(0.0);
        let mut dd = d + (m / 60.0);
        if dir == "S" || dir == "W" {
            dd = -dd;
        }
        dd
    }

    // Mathematical formulas (calc_temp, calc_pres, calc_cond) remain as previously defined
    fn calc_temp(&self, t_raw: u32) -> f64 {
        let mv = (t_raw as f64 - 524288.0) / 1.6e7;
        let r = (mv * 2.295e10 + 9.216e8) / (6.144e4 - mv * 5.3e5);
        let log_r = r.ln();
        let res = self.cal.ta0
            + self.cal.ta1 * log_r
            + self.cal.ta2 * log_r.powi(2)
            + self.cal.ta3 * log_r.powi(3);
        (1.0 / res) - 273.15 + self.cal.toffset
    }

    fn calc_pres(&self, p_raw: u32, pt_raw: u32) -> f64 {
        let y = (pt_raw as f64) / 13107.0;
        let t = self.cal.ptempa0 + self.cal.ptempa1 * y + self.cal.ptempa2 * y.powi(2);
        let x = (p_raw as f64) - self.cal.ptca0 - self.cal.ptca1 * t - self.cal.ptca2 * t.powi(2);
        let n = (x * self.cal.ptcb0)
            / (self.cal.ptcb0 + self.cal.ptcb1 * t + self.cal.ptcb2 * t.powi(2));
        let p_psi = self.cal.pa0 + self.cal.pa1 * n + self.cal.pa2 * n.powi(2) - 14.7;
        p_psi * 0.689476 + self.cal.poffset
    }

    fn calc_cond(&self, c_raw: u32, t: f64, p: f64) -> f64 {
        let f = (c_raw as f64) / 256.0 / 1000.0;
        let num =
            self.cal.g + self.cal.h * f.powi(2) + self.cal.i * f.powi(3) + self.cal.j * f.powi(4);
        let den = 1.0 + self.cal.tcor * t + self.cal.pcor * p;
        num / den
    }
}

// --- 3. Helper Functions ---

fn parse_hex(bytes: &[u8]) -> u32 {
    let s = std::str::from_utf8(bytes).unwrap_or("0");
    u32::from_str_radix(s.trim(), 16).unwrap_or(0)
}

fn parse_cal_v2(header: &str) -> Calibration {
    let mut cal = Calibration::default();
    for line in header.lines() {
        let line = line.trim().to_lowercase();
        if !line.contains('=') {
            continue;
        }
        let parts: Vec<&str> = line.split('=').collect();
        let key = parts[0].trim();
        let val = parts[1].trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "serialno" | "serial no" => cal.sn = parts[1].trim().to_string(),
            "ta0" => cal.ta0 = val,
            "ta1" => cal.ta1 = val,
            "ta2" => cal.ta2 = val,
            "ta3" => cal.ta3 = val,
            "toffset" => cal.toffset = val,
            "g" | "cg" => cal.g = val,
            "h" | "ch" => cal.h = val,
            "i" | "ci" => cal.i = val,
            "j" | "cj" => cal.j = val,
            "tcor" | "ctcor" => cal.tcor = val,
            "pcor" | "cpcor" => cal.pcor = val,
            "pa0" => cal.pa0 = val,
            "pa1" => cal.pa1 = val,
            "pa2" => cal.pa2 = val,
            "ptca0" => cal.ptca0 = val,
            "ptca1" => cal.ptca1 = val,
            "ptca2" => cal.ptca2 = val,
            "ptcb0" => cal.ptcb0 = val,
            "ptcb1" => cal.ptcb1 = val,
            "ptcb2" => cal.ptcb2 = val,
            "ptempa0" => cal.ptempa0 = val,
            "ptempa1" => cal.ptempa1 = val,
            "ptempa2" => cal.ptempa2 = val,
            "poffset" => cal.poffset = val,
            _ => {}
        }
    }
    cal
}

fn write_results_to_netcdf(
    path: &str,
    cal: &Calibration,
    ctd: Vec<CtdRecord>,
    gps: Vec<GpsRecord>,
) -> Result<(), netcdf::Error> {
    let mut file = netcdf::create(path)?;
    file.add_attribute("sensor_sn", cal.sn.as_str())?;

    // CTD Section
    file.add_dimension("time", ctd.len())?;
    let mut v_time = file.add_variable::<f64>("time", &["time"])?;
    v_time.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
    v_time.put_values(&ctd.iter().map(|r| r.time).collect::<Vec<_>>(), ..)?;

    let mut v_temp = file.add_variable::<f64>("temperature", &["time"])?;
    v_temp.put_attribute("units", "degree_Celsius")?;
    v_temp.put_values(&ctd.iter().map(|r| r.temp).collect::<Vec<_>>(), ..)?;

    let mut v_cond = file.add_variable::<f64>("conductivity", &["time"])?;
    v_cond.put_attribute("units", "S/m")?;
    v_cond.put_values(&ctd.iter().map(|r| r.cond).collect::<Vec<_>>(), ..)?;

    let mut v_pres = file.add_variable::<f64>("pressure", &["time"])?;
    v_pres.put_attribute("units", "dbar")?;
    v_pres.put_values(&ctd.iter().map(|r| r.pres).collect::<Vec<_>>(), ..)?;

    // GPS Section
    if !gps.is_empty() {
        file.add_dimension("time_gps", gps.len())?;
        let mut vg_time = file.add_variable::<f64>("time_gps", &["time_gps"])?;
        vg_time.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        vg_time.put_values(&gps.iter().map(|r| r.time).collect::<Vec<_>>(), ..)?;

        let mut v_lat = file.add_variable::<f64>("latitude", &["time_gps"])?;
        v_lat.put_attribute("units", "degrees_north")?;
        v_lat.put_values(&gps.iter().map(|r| r.lat).collect::<Vec<_>>(), ..)?;

        let mut v_lon = file.add_variable::<f64>("longitude", &["time_gps"])?;
        v_lon.put_attribute("units", "degrees_east")?;
        v_lon.put_values(&gps.iter().map(|r| r.lon).collect::<Vec<_>>(), ..)?;
    }

    Ok(())
}

// --- 4. Main ---

fn main() -> io::Result<()> {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        println!("Usage: cargo run -- <input_file> [--header]");
        return Ok(());
    }

    let input_path = &args[1];
    let header_only = args.contains(&"--header".to_string());

    let mut file = File::open(input_path)?;
    let mut buffer = Vec::new();
    file.read_to_end(&mut buffer)?;

    let marker = b"END_FCTD_HEADER_START_RUN";
    let h_idx = buffer
        .windows(marker.len())
        .position(|w| w == marker)
        .unwrap_or(0);
    let header_str = String::from_utf8_lossy(&buffer[..h_idx]);

    if header_only {
        println!("--- modraw HEADER START ---");
        println!("{}", header_str);
        println!("--- modraw HEADER END ---");
        return Ok(());
    }

    let processor = Processor::new(&header_str);
    let mut ctd_list = Vec::new();
    let mut gps_list = Vec::new();

    // Regex for CTD blocks and GPS GGA blocks
    let re_ctd = Regex::new(r"\$SB49([\s\S]+?)\*[0-9A-Fa-f]{2}\r\n").unwrap();
    let re_gps = Regex::new(r"\$GPGGA([\s\S]+?)\*[0-9A-Fa-f]{2}\r\n").unwrap();

    // Parse CTD
    for caps in re_ctd.captures_iter(&buffer[h_idx..]) {
        let payload = &caps[1];
        let rec_size = 40;
        let p_len = payload.len();
        if p_len > 28 {
            let offset = if (p_len - 28) % rec_size == 39 {
                27
            } else {
                28
            };
            let end = if p_len > 11 { p_len - 11 } else { p_len };
            for chunk in payload[offset..end].chunks_exact(rec_size) {
                let ts_hex = std::str::from_utf8(&chunk[0..16]).unwrap_or("0");
                let unix_ts = u64::from_str_radix(ts_hex, 16).unwrap_or(0) as f64 / 1000.0;
                if let Some(rec) = processor.parse_ctd_chunk(chunk, unix_ts) {
                    ctd_list.push(rec);
                }
            }
        }
    }

    // Parse GPS
    let header_offset = Processor::get_header_offset(&header_str);
    // Use captures_iter to get access to the start/end positions in the buffer
    for caps in re_gps.captures_iter(&buffer[h_idx..]) {
        let full_match = caps.get(0).unwrap();
        let start_in_subset = full_match.start();

        // Find the 10 digits before the $GPGGA
        let ts_start = if start_in_subset >= 10 {
            start_in_subset - 10
        } else {
            0
        };
        let ts_bytes = &buffer[h_idx + ts_start..h_idx + start_in_subset];
        let ts_str = std::str::from_utf8(ts_bytes).unwrap_or("0");
        let laptop_ts_raw = ts_str.parse::<f64>().unwrap_or(0.0);

        let payload = &caps[1]; // The content of the GGA string
        if let Some(gps_rec) = processor.parse_gps_gga(payload, laptop_ts_raw, header_offset) {
            gps_list.push(gps_rec);
        }
    }

    if !ctd_list.is_empty() {
        write_results_to_netcdf("processed_ctd.nc", &processor.cal, ctd_list, gps_list)
            .expect("NetCDF Write Failed");
        println!("Success. Processed CTD and GPS data.");
    }

    Ok(())
}
