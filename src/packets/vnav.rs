//! `$VNMAR` / `$VNAV0` — VectorNav attitude data.
//!
//! `$VNMAR` is an NMEA-style sentence with 9 comma-separated fields:
//! yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z.
//!
//! `$VNAV0` is a binary-framed packet whose payload contains multiple
//! records, each being a 16-hex timestamp followed by a `$VNMAR,...*XX\r\n`
//! NMEA sentence.
//!
//! The decoder handles both paths:
//! - [`decode_vnmar`] for standalone NMEA sentences
//! - [`decode_vnav0`] for the binary-framed multi-record packet

use crate::framer::NmeaSentence;

/// A single VectorNav attitude record.
#[derive(Debug, Clone, PartialEq)]
pub struct VnavRecord {
    /// Yaw in degrees.
    pub yaw: f64,
    /// Pitch in degrees.
    pub pitch: f64,
    /// Roll in degrees.
    pub roll: f64,
    /// X-axis acceleration.
    pub accel_x: f64,
    /// Y-axis acceleration.
    pub accel_y: f64,
    /// Z-axis acceleration.
    pub accel_z: f64,
    /// X-axis angular rate.
    pub gyro_x: f64,
    /// Y-axis angular rate.
    pub gyro_y: f64,
    /// Z-axis angular rate.
    pub gyro_z: f64,
}

/// Decode a `$VNMAR` NMEA sentence.
pub fn decode_vnmar(sentence: &NmeaSentence<'_>) -> Option<VnavRecord> {
    let s = std::str::from_utf8(sentence.fields).ok()?;
    let p: Vec<&str> = s.split(',').collect();
    if p.len() < 9 {
        return None;
    }
    Some(VnavRecord {
        yaw: p[0].parse().ok()?,
        pitch: p[1].parse().ok()?,
        roll: p[2].parse().ok()?,
        accel_x: p[3].parse().ok()?,
        accel_y: p[4].parse().ok()?,
        accel_z: p[5].parse().ok()?,
        gyro_x: p[6].parse().ok()?,
        gyro_y: p[7].parse().ok()?,
        gyro_z: p[8].parse().ok()?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::NmeaScanner;

    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../../fctd_motive/FCTD25_12_05_095354.modraw");

    /// First $VNMAR from the FCTD fixture:
    /// $VNMAR,+00.3047,-00.0990,-00.0217,-03.896,-04.507,+08.428,
    ///        +00.002709,+00.006419,-00.176136*5B
    #[test]
    fn decodes_fctd_first_vnmar() {
        let mut found = false;
        for s in NmeaScanner::new(FCTD_FIXTURE) {
            if s.marker == b"VNMAR" {
                let rec = decode_vnmar(&s).unwrap();
                assert!((rec.yaw - 0.3047).abs() < 1e-4);
                assert!((rec.pitch - (-0.0990)).abs() < 1e-4);
                assert!((rec.roll - (-0.0217)).abs() < 1e-4);
                assert!((rec.accel_x - (-3.896)).abs() < 1e-3);
                assert!((rec.gyro_z - (-0.176136)).abs() < 1e-6);
                found = true;
                break;
            }
        }
        assert!(found, "no $VNMAR in fixture");
    }
}
