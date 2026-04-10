//! `$GPGGA` — GPS position from the GGA NMEA sentence.
//!
//! `$GPGGA` sentences arrive via the NMEA scanner (not the binary framer)
//! because they lack the 16-hex + 8-hex binary header. The decoder
//! operates on the comma-separated field slice that [`NmeaScanner`]
//! yields (everything between `<MARKER>,` and `*XX`).
//!
//! NMEA GGA fields (comma-separated):
//!   0: UTC time (HHMMSS.ss)
//!   1: Latitude (DDMM.mmmmm)
//!   2: N/S
//!   3: Longitude (DDDMM.mmmmm)
//!   4: E/W
//!   5: Fix quality
//!   6: Number of satellites
//!   7: HDOP
//!   8: Altitude
//!   9: Altitude units
//!   …
//!
//! Matlab reference: `mod_som_read_epsi_files_v4.m` GPS parsing sections.

use crate::framer::NmeaSentence;
use crate::timestamps;

/// A decoded GPS position.
#[derive(Debug, Clone, PartialEq)]
pub struct GpsRecord {
    /// Laptop-synchronized time in seconds since epoch.
    /// Derived from the T-prefix centisecond reading + offset_time.
    pub time_s: f64,
    /// UTC time from the NMEA sentence, anchored to the laptop day.
    pub nmea_time_s: f64,
    /// Latitude in decimal degrees (positive = North).
    pub lat: f64,
    /// Longitude in decimal degrees (positive = East).
    pub lon: f64,
}

/// Decode a `$GPGGA` (or `$INGGA`) NMEA sentence into a [`GpsRecord`].
///
/// `offset_time` is the file header's `OFFSET_TIME` value, used to
/// convert the laptop centisecond timestamp to wall-clock seconds.
///
/// Returns `None` if the sentence is too short or fields are unparseable.
pub fn decode_gpgga(sentence: &NmeaSentence<'_>, offset_time: f64) -> Option<GpsRecord> {
    let fields_str = std::str::from_utf8(sentence.fields).ok()?;
    let parts: Vec<&str> = fields_str.split(',').collect();
    if parts.len() < 6 {
        return None;
    }

    let lat = nmea_to_dd(parts[1], parts[2]);
    let lon = nmea_to_dd(parts[3], parts[4]);

    // Laptop time from T-prefix
    let laptop_ts_cs = sentence.laptop_ts_cs? as f64;
    let laptop_time = (laptop_ts_cs / 100.0) + offset_time;

    // NMEA UTC seconds-in-day
    let seconds_in_day_gps = timestamps::nmea_hms_to_seconds(parts[0])?;

    // Anchor GPS time to laptop's day
    let midnight = timestamps::align_gps_day_to_laptop(laptop_time, seconds_in_day_gps);
    let nmea_time_s = midnight + seconds_in_day_gps;

    Some(GpsRecord {
        time_s: laptop_time,
        nmea_time_s,
        lat,
        lon,
    })
}

/// Convert NMEA latitude/longitude (`DDMM.mmmmm` + `N`/`S`/`E`/`W`)
/// to decimal degrees.
fn nmea_to_dd(value: &str, direction: &str) -> f64 {
    if value.len() < 4 {
        return 0.0;
    }
    let dot_idx = match value.find('.') {
        Some(i) => i,
        None => return 0.0,
    };
    // Degrees are everything before the 2-digit minutes field.
    let (deg_str, min_str) = value.split_at(dot_idx - 2);
    let d = deg_str.parse::<f64>().unwrap_or(0.0);
    let m = min_str.parse::<f64>().unwrap_or(0.0);
    let mut dd = d + (m / 60.0);
    if direction == "S" || direction == "W" {
        dd = -dd;
    }
    dd
}

/// Decoded RMC (Recommended Minimum) sentence.
#[derive(Debug, Clone, PartialEq)]
pub struct RmcRecord {
    /// UTC time as seconds-in-day.
    pub utc_seconds: f64,
    /// A=active, V=void.
    pub status: char,
    pub lat: f64,
    pub lon: f64,
    /// Speed over ground in knots.
    pub speed_knots: f64,
    /// Course over ground in degrees.
    pub course_deg: f64,
    /// Date string (DDMMYY).
    pub date: String,
}

/// Decode a `$GPRMC` sentence.
pub fn decode_gprmc(sentence: &NmeaSentence<'_>) -> Option<RmcRecord> {
    let s = std::str::from_utf8(sentence.fields).ok()?;
    let p: Vec<&str> = s.split(',').collect();
    if p.len() < 9 {
        return None;
    }
    Some(RmcRecord {
        utc_seconds: timestamps::nmea_hms_to_seconds(p[0])?,
        status: p[1].chars().next().unwrap_or('V'),
        lat: nmea_to_dd(p[2], p[3]),
        lon: nmea_to_dd(p[4], p[5]),
        speed_knots: p[6].parse().unwrap_or(0.0),
        course_deg: p[7].parse().unwrap_or(0.0),
        date: p[8].to_string(),
    })
}

/// Decoded ZDA (Time & Date) sentence.
#[derive(Debug, Clone, PartialEq)]
pub struct ZdaRecord {
    pub utc_seconds: f64,
    pub day: u8,
    pub month: u8,
    pub year: u16,
}

/// Decode a `$GPZDA` sentence.
pub fn decode_gpzda(sentence: &NmeaSentence<'_>) -> Option<ZdaRecord> {
    let s = std::str::from_utf8(sentence.fields).ok()?;
    let p: Vec<&str> = s.split(',').collect();
    if p.len() < 4 {
        return None;
    }
    Some(ZdaRecord {
        utc_seconds: timestamps::nmea_hms_to_seconds(p[0])?,
        day: p[1].parse().ok()?,
        month: p[2].parse().ok()?,
        year: p[3].parse().ok()?,
    })
}

/// Decoded VTG (Track/Speed) sentence.
#[derive(Debug, Clone, PartialEq)]
pub struct VtgRecord {
    /// True course in degrees.
    pub course_true: f64,
    /// Magnetic course in degrees.
    pub course_mag: f64,
    /// Speed in knots.
    pub speed_knots: f64,
    /// Speed in km/h.
    pub speed_kmh: f64,
}

/// Decode a `$GPVTG` sentence.
pub fn decode_gpvtg(sentence: &NmeaSentence<'_>) -> Option<VtgRecord> {
    let s = std::str::from_utf8(sentence.fields).ok()?;
    let p: Vec<&str> = s.split(',').collect();
    if p.len() < 8 {
        return None;
    }
    Some(VtgRecord {
        course_true: p[0].parse().unwrap_or(0.0),
        course_mag: p[2].parse().unwrap_or(0.0),
        speed_knots: p[4].parse().unwrap_or(0.0),
        speed_kmh: p[6].parse().unwrap_or(0.0),
    })
}

/// Decoded GLL (Geographic Position) sentence.
#[derive(Debug, Clone, PartialEq)]
pub struct GllRecord {
    pub lat: f64,
    pub lon: f64,
    pub utc_seconds: f64,
    /// A=active, V=void.
    pub status: char,
}

/// Decode a `$GPGLL` sentence.
pub fn decode_gpgll(sentence: &NmeaSentence<'_>) -> Option<GllRecord> {
    let s = std::str::from_utf8(sentence.fields).ok()?;
    let p: Vec<&str> = s.split(',').collect();
    if p.len() < 6 {
        return None;
    }
    Some(GllRecord {
        lat: nmea_to_dd(p[0], p[1]),
        lon: nmea_to_dd(p[2], p[3]),
        utc_seconds: timestamps::nmea_hms_to_seconds(p[4])?,
        status: p[5].chars().next().unwrap_or('V'),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::NmeaScanner;

    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../../fctd_motive/FCTD25_12_05_095354.modraw");

    fn first_gpgga(buf: &[u8]) -> NmeaSentence<'_> {
        for s in NmeaScanner::new(buf) {
            if s.marker == b"GPGGA" {
                return s;
            }
        }
        panic!("no $GPGGA in fixture");
    }

    /// Bit-for-bit verification of the first GPGGA from the FCTD fixture.
    ///
    /// Sentence: $GPGGA,095403.00,0128.469512,N,14049.025236,W,...
    /// T-prefix: T2923883485
    /// offset_time: 1735689601.0
    ///
    /// Expected:
    ///   lat = 1 + 28.469512/60 = 1.474492...
    ///   lon = -(140 + 49.025236/60) = -140.817087...
    ///   laptop_time = 2923883485/100 + 1735689601 = 1764928435.85
    ///   nmea_seconds_in_day = 35643.0
    #[test]
    fn decodes_fctd_first_gpgga() {
        let s = first_gpgga(FCTD_FIXTURE);
        assert_eq!(s.laptop_ts_cs, Some(2_923_883_485));

        let rec = decode_gpgga(&s, 1_735_689_601.0).unwrap();

        assert!((rec.lat - 1.4744918667).abs() < 1e-8);
        assert!((rec.lon - (-140.8170872667)).abs() < 1e-8);
        assert!((rec.time_s - 1_764_928_435.85).abs() < 1e-6);
        // nmea_time: midnight(1764928435.85) + 35643.0 = 1764892800 + 35643 = 1764928443.0
        assert!((rec.nmea_time_s - 1_764_928_443.0).abs() < 1e-3);
    }

    /// NMEA-to-DD conversion.
    #[test]
    fn nmea_to_dd_north() {
        let dd = nmea_to_dd("0128.469512", "N");
        assert!((dd - 1.4744918667).abs() < 1e-8);
    }

    #[test]
    fn nmea_to_dd_west() {
        let dd = nmea_to_dd("14049.025236", "W");
        assert!((dd - (-140.8170872667)).abs() < 1e-8);
    }

    /// No T-prefix → None.
    #[test]
    fn no_t_prefix_returns_none() {
        let s = NmeaSentence {
            marker: b"GPGGA",
            fields: b"095403.00,0128.469512,N,14049.025236,W,5,26,0.49,31.665,M,0.000,M,5.3,0000",
            laptop_ts_cs: None,
            range: 0..0,
        };
        assert!(decode_gpgga(&s, 1_735_689_601.0).is_none());
    }

    /// Too few fields → None.
    #[test]
    fn too_few_fields_returns_none() {
        let s = NmeaSentence {
            marker: b"GPGGA",
            fields: b"095403.00,0128",
            laptop_ts_cs: Some(100),
            range: 0..0,
        };
        assert!(decode_gpgga(&s, 0.0).is_none());
    }

    /// FCTD fixture first $GPRMC.
    #[test]
    fn decodes_fctd_gprmc() {
        let mut found = false;
        for s in NmeaScanner::new(FCTD_FIXTURE) {
            if s.marker == b"GPRMC" {
                let rec = decode_gprmc(&s).unwrap();
                assert!((rec.utc_seconds - 35642.0).abs() < 1.0); // 09:54:02
                assert_eq!(rec.status, 'A');
                assert!((rec.lat - 1.4745).abs() < 0.001);
                assert!((rec.lon - (-140.817)).abs() < 0.001);
                assert_eq!(rec.date, "051225");
                found = true;
                break;
            }
        }
        assert!(found, "no $GPRMC in fixture");
    }

    /// FCTD fixture first $GPZDA.
    #[test]
    fn decodes_fctd_gpzda() {
        let mut found = false;
        for s in NmeaScanner::new(FCTD_FIXTURE) {
            if s.marker == b"GPZDA" {
                let rec = decode_gpzda(&s).unwrap();
                assert_eq!(rec.day, 5);
                assert_eq!(rec.month, 12);
                assert_eq!(rec.year, 2025);
                found = true;
                break;
            }
        }
        assert!(found, "no $GPZDA in fixture");
    }

    /// FCTD fixture first $GPVTG.
    #[test]
    fn decodes_fctd_gpvtg() {
        let mut found = false;
        for s in NmeaScanner::new(FCTD_FIXTURE) {
            if s.marker == b"GPVTG" {
                let rec = decode_gpvtg(&s).unwrap();
                assert!((rec.course_true - 308.6).abs() < 0.1);
                assert!(rec.speed_knots >= 0.0);
                found = true;
                break;
            }
        }
        assert!(found, "no $GPVTG in fixture");
    }

    /// FCTD fixture first $GPGLL.
    #[test]
    fn decodes_fctd_gpgll() {
        let mut found = false;
        for s in NmeaScanner::new(FCTD_FIXTURE) {
            if s.marker == b"GPGLL" {
                let rec = decode_gpgll(&s).unwrap();
                assert!((rec.lat - 1.4745).abs() < 0.001);
                assert!((rec.lon - (-140.817)).abs() < 0.001);
                assert_eq!(rec.status, 'A');
                found = true;
                break;
            }
        }
        assert!(found, "no $GPGLL in fixture");
    }
}
