use std::env;
use std::fs::File;
use std::io::{self, Read};
use regex::bytes::Regex;

#[derive(Debug, Default, Clone)]
struct Calibration {
    sn: String,
    ta0: f64, ta1: f64, ta2: f64, ta3: f64, toffset: f64,
    g: f64, h: f64, i: f64, j: f64, pcor: f64, tcor: f64,
    pa0: f64, pa1: f64, pa2: f64,
    ptca0: f64, ptca1: f64, ptca2: f64,
    ptcb0: f64, ptcb1: f64, ptcb2: f64,
    ptempa0: f64, ptempa1: f64, ptempa2: f64, poffset: f64,
}

fn main() -> io::Result<()> {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        eprintln!("Usage: cargo run -- <input_file>");
        return Ok(());
    }

    let input_path = &args[1];
    let mut file = File::open(input_path)?;
    let mut buffer = Vec::new();
    file.read_to_end(&mut buffer)?;

    // 1. Parse Header & Calibration
    let marker = b"END_FCTD_HEADER_START_RUN";
    let header_end_idx = buffer.windows(marker.len())
        .position(|w| w == marker)
        .map(|pos| pos + marker.len())
        .unwrap_or(0);

    let header_str = String::from_utf8_lossy(&buffer[..header_end_idx]);
    let cal = parse_cal_v2(&header_str);
    println!("Loaded Calibration for S/N: {}", cal.sn);

    // 2. Data Storage Vectors
    let mut time_vec: Vec<f64> = Vec::new();
    let mut temp_vec: Vec<f64> = Vec::new();
    let mut cond_vec: Vec<f64> = Vec::new();
    let mut pres_vec: Vec<f64> = Vec::new();

    // 3. Regex Processing
    let re_block = Regex::new(r"\$SB49([\s\S]+?)\*[0-9A-Fa-f]{2}\r\n").unwrap();
    let data_start_offset = 28;
    let rec_size = 40;

    println!("Processing data blocks...");

    for caps in re_block.captures_iter(&buffer[header_end_idx..]) {
        let payload = &caps[1];
        if payload.len() < data_start_offset { continue; }

        let remaining_len = payload.len() - data_start_offset;
        let actual_offset = if remaining_len % rec_size == 39 { data_start_offset - 1 } else { data_start_offset };
        let records_end = if payload.len() > 11 { payload.len() - 11 } else { payload.len() };
        let records_area = &payload[actual_offset..records_end];

        for i_r in 0..(records_area.len() / rec_size) {
            let record = &records_area[i_r * rec_size .. (i_r + 1) * rec_size];

            // Time Conversion: Hex to Unix Seconds
            let rec_ts_hex = std::str::from_utf8(&record[0..16]).unwrap_or("0");
            let raw_ms = u64::from_str_radix(rec_ts_hex, 16).unwrap_or(0);
            // Convert to f64 for NetCDF
            let unix_ts = (raw_ms as f64) / 1000.0;

            // // Debug print for the first few records to verify
            // if i_b == 0 && i_r < 3 {
            //     println!("Hex: {} | Raw: {} | Unix: {}",
            //             rec_ts_hex, raw_val, unix_ts);
            // }


            let rec_data = &record[16..];
            if rec_data.len() >= 22 {
                let t_raw = parse_hex(&rec_data[0..6]);
                let c_raw = parse_hex(&rec_data[6..12]);
                let p_raw = parse_hex(&rec_data[12..18]);
                let pt_raw = parse_hex(&rec_data[18..22]);

                let temp = calculate_temp(t_raw, &cal);
                let pres = calculate_pres(p_raw, pt_raw, &cal);
                let cond = calculate_cond(c_raw, temp, pres, &cal);

                time_vec.push(unix_ts);
                temp_vec.push(temp);
                cond_vec.push(cond);
                pres_vec.push(pres);
            }
        }
    }

    // 4. Write to NetCDF
    let nc_path = "processed_ctd.nc";

    // Get the count BEFORE moving the vectors into the function
    let record_count = temp_vec.len();

    write_netcdf(nc_path, &cal, time_vec, temp_vec, cond_vec, pres_vec).expect("Failed to write NetCDF");

    println!("Successfully wrote {} records to {}", record_count, nc_path);
    Ok(())
}

fn write_netcdf(path: &str, cal: &Calibration, time: Vec<f64>, temp: Vec<f64>, cond: Vec<f64>, pres: Vec<f64>) -> Result<(), netcdf::Error> {
    let mut file = netcdf::create(path)?;

    // Global Attributes
    file.add_attribute("title", "SBE49 CTD Data")?;
    file.add_attribute("sensor_serial_number", cal.sn.as_str())?;

    // Dimension
    file.add_dimension("time", time.len())?;

    // Time Variable
    let mut v_time = file.add_variable::<f64>("time", &["time"])?;
    v_time.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
    v_time.put_attribute("calendar", "proleptic_gregorian")?;
    v_time.put_values(&time, ..)?;

    // Scientific Variables
    let mut v_temp = file.add_variable::<f64>("temperature", &["time"])?;
    v_temp.put_attribute("units", "degree_Celsius")?;
    v_temp.put_attribute("standard_name", "sea_water_temperature")?;
    v_temp.put_values(&temp, ..)?;

    let mut v_cond = file.add_variable::<f64>("conductivity", &["time"])?;
    v_cond.put_attribute("units", "S/m")?;
    v_cond.put_attribute("standard_name", "sea_water_electrical_conductivity")?;
    v_cond.put_values(&cond, ..)?;

    let mut v_pres = file.add_variable::<f64>("pressure", &["time"])?;
    v_pres.put_attribute("units", "dbar")?;
    v_pres.put_attribute("standard_name", "sea_water_pressure")?;
    v_pres.put_values(&pres, ..)?;

    Ok(())
}

// --- CALIBRATION & PARSING HELPERS (Same as previous step) ---

fn parse_cal_v2(header: &str) -> Calibration {
    let mut cal = Calibration::default();
    for line in header.lines() {
        let line = line.trim().to_lowercase();
        if !line.contains('=') { continue; }
        let parts: Vec<&str> = line.split('=').collect();
        let key = parts[0].trim();
        let val = parts[1].trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "serial no" | "serialno" => cal.sn = parts[1].trim().to_string(),
            "ta0" => cal.ta0 = val, "ta1" => cal.ta1 = val, "ta2" => cal.ta2 = val, "ta3" => cal.ta3 = val,
            "toffset" => cal.toffset = val,
            "g" | "cg" => cal.g = val, "h" | "ch" => cal.h = val, "i" | "ci" => cal.i = val, "j" | "cj" => cal.j = val,
            "tcor" | "ctcor" => cal.tcor = val, "pcor" | "cpcor" => cal.pcor = val,
            "pa0" => cal.pa0 = val, "pa1" => cal.pa1 = val, "pa2" => cal.pa2 = val,
            "ptca0" => cal.ptca0 = val, "ptca1" => cal.ptca1 = val, "ptca2" => cal.ptca2 = val,
            "ptcb0" => cal.ptcb0 = val, "ptcb1" => cal.ptcb1 = val, "ptcb2" => cal.ptcb2 = val,
            "ptempa0" => cal.ptempa0 = val, "ptempa1" => cal.ptempa1 = val, "ptempa2" => cal.ptempa2 = val,
            "poffset" => cal.poffset = val,
            _ => {}
        }
    }
    cal
}

fn calculate_temp(t_raw: u32, cal: &Calibration) -> f64 {
    if t_raw == 0 { return 0.0; }
    let mv = (t_raw as f64 - 524288.0) / 1.6e7;
    let r = (mv * 2.295e10 + 9.216e8) / (6.144e4 - mv * 5.3e5);
    let log_r = r.ln();
    let res = cal.ta0 + cal.ta1 * log_r + cal.ta2 * log_r.powi(2) + cal.ta3 * log_r.powi(3);
    (1.0 / res) - 273.15 + cal.toffset
}

fn calculate_cond(c_raw: u32, temp: f64, pres: f64, cal: &Calibration) -> f64 {
    if c_raw == 0 { return 0.0; }
    let f = (c_raw as f64) / 256.0 / 1000.0;
    let num = cal.g + cal.h * f.powi(2) + cal.i * f.powi(3) + cal.j * f.powi(4);
    let den = 1.0 + cal.tcor * temp + cal.pcor * pres;
    num / den
}

fn calculate_pres(p_raw: u32, pt_raw: u32, cal: &Calibration) -> f64 {
    let y = (pt_raw as f64) / 13107.0;
    let t = cal.ptempa0 + cal.ptempa1 * y + cal.ptempa2 * y.powi(2);
    let x = (p_raw as f64) - cal.ptca0 - cal.ptca1 * t - cal.ptca2 * t.powi(2);
    let n = (x * cal.ptcb0) / (cal.ptcb0 + cal.ptcb1 * t + cal.ptcb2 * t.powi(2));
    let p_psi = cal.pa0 + cal.pa1 * n + cal.pa2 * n.powi(2) - 14.7;
    p_psi * 0.689476 + cal.poffset
}

fn parse_hex(bytes: &[u8]) -> u32 {
    let s = std::str::from_utf8(bytes).unwrap_or("0");
    u32::from_str_radix(s.trim(), 16).unwrap_or(0)
}
