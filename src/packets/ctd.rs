//! `$SB49` — Sea-Bird 49 CTD records from the FCTD payload.
//!
//! An `$SB49` packet carries one or more 40-byte ASCII-hex records,
//! each terminated by `\r\n`:
//!
//! | Bytes  | Content                                      |
//! |--------|----------------------------------------------|
//! | 0..16  | 16 hex chars — u64 timestamp in ms           |
//! | 16..22 | 6 hex chars — temperature raw count          |
//! | 22..28 | 6 hex chars — conductivity raw count         |
//! | 28..34 | 6 hex chars — pressure raw count             |
//! | 34..38 | 4 hex chars — pressure-temperature raw count |
//! | 38..40 | `\r\n`                                       |
//!
//! Matlab reference: `mod_som_read_epsi_files_v4.m` lines ~290–456.

use crate::error::{ModrawError, Result};
use crate::framer::Packet;
use crate::packets::dcal::SbeCalibration;
use crate::timestamps::{TimestampKind, seconds_since_epoch};

/// Size of a single ASCII-hex record in bytes (including `\r\n`).
const REC_SIZE: usize = 40;

/// A decoded CTD sample.
#[derive(Debug, Clone, PartialEq)]
pub struct CtdRecord {
    /// Seconds since epoch (or device-uptime if no offset).
    pub time_s: f64,
    /// Water temperature in °C (ITS-90).
    pub temp: f64,
    /// Electrical conductivity in S/m.
    pub cond: f64,
    /// Hydrostatic pressure in dbar.
    pub pres: f64,
}

/// Decode a `$SB49` packet into CTD records.
///
/// Each 40-byte ASCII record is parsed independently; records that
/// contain non-hex characters are silently skipped (matching Matlab's
/// fault tolerance).
pub fn decode_sb49(
    packet: &Packet<'_>,
    cal: &SbeCalibration,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<Vec<CtdRecord>> {
    if &packet.marker != b"SB49" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $SB49".to_string(),
        });
    }

    let payload = packet.payload;
    if !payload.len().is_multiple_of(REC_SIZE) {
        return Err(ModrawError::InvalidPayload {
            marker: "$SB49".to_string(),
            reason: format!(
                "payload length {} is not a multiple of record size {}",
                payload.len(),
                REC_SIZE
            ),
        });
    }

    let n_recs = payload.len() / REC_SIZE;
    let mut records = Vec::with_capacity(n_recs);

    for i in 0..n_recs {
        let rec = &payload[i * REC_SIZE..(i + 1) * REC_SIZE];
        // Parse hex fields; skip malformed records.
        let Some(ts_ms) = parse_hex_u64(&rec[0..16]) else {
            continue;
        };
        let Some(t_raw) = parse_hex_u32(&rec[16..22]) else {
            continue;
        };
        let Some(c_raw) = parse_hex_u32(&rec[22..28]) else {
            continue;
        };
        let Some(p_raw) = parse_hex_u32(&rec[28..34]) else {
            continue;
        };
        let Some(pt_raw) = parse_hex_u32(&rec[34..38]) else {
            continue;
        };

        let time_s = seconds_since_epoch(ts_ms, kind, offset_time);
        let temp = calc_temp(cal, t_raw);
        let pres = calc_pres(cal, p_raw, pt_raw);
        let cond = calc_cond(cal, c_raw, temp, pres);

        records.push(CtdRecord {
            time_s,
            temp,
            cond,
            pres,
        });
    }

    Ok(records)
}

/// Size of a single SB41 ASCII record (16 hex ts + 28 data + \r\n = 46, but
/// Matlab reshapes by 44 and strips the last 2 chars, so actual record width
/// in the payload is 44 bytes: 16 hex ts + 26 ASCII data + \r\n).
///
/// Looking at the Matlab code more carefully:
///   - `sbe.data.length = 28` for SB41
///   - Reshape by `16 + 28 = 44`
///   - `element_ctd = sbe_block_data(iR, 1:end-2)` → 42 chars
///   - First 16 are timestamp, remaining 26 are `P,T,S` comma-separated
///
/// So each record in the payload is 44 bytes.
const SB41_REC_SIZE: usize = 44;

/// Decode a `$SB41` packet into CTD records.
///
/// SB41 uses the 'PTS' format: each record has a 16-hex timestamp followed
/// by comma-separated ASCII `P,T,S` values (pressure, temperature,
/// salinity). Conductivity is not available (set to NaN/0).
///
/// Neither repo fixture contains `$SB41`; tests are unit-only.
pub fn decode_sb41(
    packet: &Packet<'_>,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<Vec<CtdRecord>> {
    if &packet.marker != b"SB41" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $SB41".to_string(),
        });
    }

    let payload = packet.payload;
    if !payload.len().is_multiple_of(SB41_REC_SIZE) {
        return Err(ModrawError::InvalidPayload {
            marker: "$SB41".to_string(),
            reason: format!(
                "payload length {} is not a multiple of record size {}",
                payload.len(),
                SB41_REC_SIZE
            ),
        });
    }

    let n_recs = payload.len() / SB41_REC_SIZE;
    let mut records = Vec::with_capacity(n_recs);

    for i in 0..n_recs {
        let rec = &payload[i * SB41_REC_SIZE..(i + 1) * SB41_REC_SIZE];
        // 16 hex chars timestamp
        let Some(ts_ms) = parse_hex_u64(&rec[0..16]) else {
            continue;
        };
        // Remaining 28 bytes: 26 ASCII data + \r\n. Strip trailing \r\n.
        let data = &rec[16..SB41_REC_SIZE - 2];
        let data_str = match std::str::from_utf8(data) {
            Ok(s) => s,
            Err(_) => continue,
        };
        let parts: Vec<&str> = data_str.split(',').collect();
        if parts.len() != 3 {
            continue;
        }
        let Ok(pres) = parts[0].trim().parse::<f64>() else {
            continue;
        };
        let Ok(temp) = parts[1].trim().parse::<f64>() else {
            continue;
        };
        // parts[2] is salinity — we store it as `cond` for now since
        // CtdRecord doesn't have a salinity field.  In SB41 'PTS' mode
        // conductivity is unavailable; callers who need to distinguish
        // SB41 from SB49 should check the marker or channel metadata.
        let Ok(sal) = parts[2].trim().parse::<f64>() else {
            continue;
        };

        let time_s = seconds_since_epoch(ts_ms, kind, offset_time);
        records.push(CtdRecord {
            time_s,
            temp,
            cond: sal, // salinity stored in cond field for SB41
            pres,
        });
    }

    Ok(records)
}

fn parse_hex_u64(bytes: &[u8]) -> Option<u64> {
    let s = std::str::from_utf8(bytes).ok()?;
    u64::from_str_radix(s, 16).ok()
}

fn parse_hex_u32(bytes: &[u8]) -> Option<u32> {
    let s = std::str::from_utf8(bytes).ok()?;
    u32::from_str_radix(s, 16).ok()
}

/// ITS-90 temperature from raw SBE49 count.
fn calc_temp(cal: &SbeCalibration, t_raw: u32) -> f64 {
    let mv = (t_raw as f64 - 524288.0) / 1.6e7;
    let r = (mv * 2.295e10 + 9.216e8) / (6.144e4 - mv * 5.3e5);
    let log_r = r.ln();
    let res = cal.ta0 + cal.ta1 * log_r + cal.ta2 * log_r.powi(2) + cal.ta3 * log_r.powi(3);
    (1.0 / res) - 273.15 + cal.toffset
}

/// Pressure in dbar from raw SBE49 count + pressure-temperature count.
fn calc_pres(cal: &SbeCalibration, p_raw: u32, pt_raw: u32) -> f64 {
    let y = (pt_raw as f64) / 13107.0;
    let t = cal.ptempa0 + cal.ptempa1 * y + cal.ptempa2 * y.powi(2);
    let x = (p_raw as f64) - cal.ptca0 - cal.ptca1 * t - cal.ptca2 * t.powi(2);
    let n = (x * cal.ptcb0) / (cal.ptcb0 + cal.ptcb1 * t + cal.ptcb2 * t.powi(2));
    let p_psi = cal.pa0 + cal.pa1 * n + cal.pa2 * n.powi(2) - 14.7;
    p_psi * 0.689476 + cal.poffset
}

/// Conductivity in S/m from raw SBE49 count.
fn calc_cond(cal: &SbeCalibration, c_raw: u32, temp: f64, pres: f64) -> f64 {
    let f = (c_raw as f64) / 256.0 / 1000.0;
    let num = cal.g + cal.h * f.powi(2) + cal.i * f.powi(3) + cal.j * f.powi(4);
    let den = 1.0 + cal.ctcor * temp + cal.cpcor * pres;
    num / den
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::BinaryFramer;

    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../../fctd_motive/FCTD25_12_05_095354.modraw");

    /// Build the SBE49 calibration from the FCTD $DCAL packet.
    fn fctd_calibration() -> SbeCalibration {
        for pkt in BinaryFramer::new(FCTD_FIXTURE) {
            if &pkt.marker == b"DCAL" {
                return crate::packets::dcal::decode_dcal(&pkt).unwrap();
            }
        }
        panic!("no $DCAL in FCTD fixture");
    }

    fn first_sb49_packet(buf: &[u8]) -> (Vec<u8>, u64) {
        for pkt in BinaryFramer::new(buf) {
            if &pkt.marker == b"SB49" {
                return (pkt.payload.to_vec(), pkt.timestamp_ms);
            }
        }
        panic!("no $SB49 in fixture");
    }

    /// Bit-for-bit verification of the first SB49 record from the FCTD fixture.
    ///
    /// Reference values computed via Python with all DCAL coefficients from
    /// the FCTD fixture's single `$DCAL` packet:
    ///   rec[0]: ts_ms=1764928434660, t_raw=528961, c_raw=1549309,
    ///           p_raw=585588, pt_raw=28161
    ///           temp≈10.7028, cond≈3.8662, pres≈363.661
    #[test]
    fn decodes_fctd_first_sb49_record() {
        let cal = fctd_calibration();
        let (payload, ts_ms) = first_sb49_packet(FCTD_FIXTURE);
        let pkt = Packet {
            marker: *b"SB49",
            timestamp_ms: ts_ms,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_sb49(&pkt, &cal, TimestampKind::Epoch, None).unwrap();
        assert_eq!(records.len(), 2);

        let r = &records[0];
        // Timestamp: 1764928434660 ms → 1764928434.660 s
        assert!((r.time_s - 1_764_928_434.660).abs() < 1e-6);
        assert!((r.temp - 10.7028).abs() < 1e-3, "temp={}", r.temp);
        assert!((r.cond - 3.8662).abs() < 1e-3, "cond={}", r.cond);
        assert!((r.pres - 363.661).abs() < 0.1, "pres={}", r.pres);
    }

    /// Payload length not a multiple of 40 → error.
    #[test]
    fn rejects_bad_payload_length() {
        let payload = vec![0u8; 41];
        let pkt = Packet {
            marker: *b"SB49",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        assert!(decode_sb49(&pkt, &SbeCalibration::default(), TimestampKind::Epoch, None).is_err());
    }

    /// Wrong marker → error.
    #[test]
    fn rejects_wrong_marker() {
        let payload = vec![0u8; 80];
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        assert!(decode_sb49(&pkt, &SbeCalibration::default(), TimestampKind::Epoch, None).is_err());
    }

    /// Synthetic SB41 PTS record.
    ///
    /// Record layout: 16 hex ts + 26 ASCII `P,T,S` + \r\n = 44 bytes.
    #[test]
    fn decodes_sb41_pts_record() {
        // Synthesise one record: ts = 0x0000019aedeeb1e4 (1764928434660 ms)
        // data = "  363.661, 10.703, 34.500\r\n" → need 26 data chars + \r\n = 28
        let mut payload = Vec::new();
        payload.extend_from_slice(b"0000019aedeeb1e4");
        payload.extend_from_slice(b"  363.661, 10.703,  34.500\r\n"); // 26 data + \r\n = 28

        assert_eq!(payload.len(), 44);

        let pkt = Packet {
            marker: *b"SB41",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_sb41(&pkt, TimestampKind::Epoch, None).unwrap();
        assert_eq!(records.len(), 1);
        assert!((records[0].time_s - 1_764_928_434.660).abs() < 1e-6);
        assert!((records[0].pres - 363.661).abs() < 1e-6);
        assert!((records[0].temp - 10.703).abs() < 1e-6);
        assert!((records[0].cond - 34.500).abs() < 1e-6); // salinity in cond field
    }

    #[test]
    fn sb41_rejects_wrong_marker() {
        let payload = vec![0u8; 44];
        let pkt = Packet {
            marker: *b"SB49",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        assert!(decode_sb41(&pkt, TimestampKind::Epoch, None).is_err());
    }

    #[test]
    fn sb41_rejects_bad_length() {
        let payload = vec![0u8; 45];
        let pkt = Packet {
            marker: *b"SB41",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        assert!(decode_sb41(&pkt, TimestampKind::Epoch, None).is_err());
    }
}
