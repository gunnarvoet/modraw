//! Writes decoded `.modraw` data to a NetCDF file.
//!
//! The writer accepts a [`Dataset`] struct containing all decoded sections
//! (EFE, CTD, GPS, …) and produces a single `.nc` file. Each section is
//! optional and only emitted when the corresponding `Vec` is non-empty.
//!
//! Variable names and units preserve backward compatibility with the
//! original Matlab implementation:
//!
//! | Variable       | Dimension  | Units / comment                          |
//! |----------------|------------|------------------------------------------|
//! | `efe_time`     | `efe_time` | `seconds since 1970-01-01 00:00:00`      |
//! | `{ch}_count`   | `efe_time` | raw ADC counts (u32), per channel        |
//! | `{ch}_volt`    | `efe_time` | V (non-accelerometer channels)           |
//! | `{ch}_g`       | `efe_time` | g (accelerometer channels)               |
//! | `time`         | `time`     | `seconds since 1970-01-01 00:00:00`      |
//! | `temperature`  | `time`     | `degree_Celsius`                         |
//! | `conductivity` | `time`     | `S/m`                                    |
//! | `pressure`     | `time`     | `dbar`                                   |
//! | `time_gps`     | `time_gps` | `seconds since 1970-01-01 00:00:00`      |
//! | `time_gps_utc` | `time_gps` | UTC from NMEA sentence                   |
//! | `latitude`     | `time_gps` | `degrees_north`                          |
//! | `longitude`    | `time_gps` | `degrees_east`                           |

use std::path::Path;

use crate::error::Result;
use crate::file_header::FileHeader;
use crate::packets::{CtdRecord, EcopRecord, GpsRecord, SbeCalibration, VnavRecord};
use crate::packets::altimeter::{AltRecord, IsapRecord};
use crate::packets::efe::{count_to_volt, volt_to_g};
use crate::setup::MetaData;

/// Columnar storage for EFE data — zero per-record heap allocation.
///
/// Timestamps are stored in a flat `Vec<f64>` and ADC counts in a flat
/// row-major `Vec<u32>` with stride `n_channels`. This layout eliminates
/// the per-record `Vec<u32>` allocation that dominated parse time, and
/// allows the NetCDF writer to emit `efe_counts` in a single bulk call
/// instead of 32M+ individual C FFI calls.
#[derive(Debug, Default, Clone)]
pub struct EfeData {
    /// Epoch timestamps, one per record.
    pub times: Vec<f64>,
    /// Flat row-major ADC counts: `times.len() * n_channels` elements.
    pub counts: Vec<u32>,
    /// Number of ADC channels (stride for `counts`). Set by the first
    /// [`decode_efe4_into`](crate::packets::efe::decode_efe4_into) call.
    pub n_channels: usize,
}

impl EfeData {
    /// Number of EFE records (one per timestamp).
    pub fn len(&self) -> usize {
        self.times.len()
    }

    /// Returns `true` when no records have been decoded.
    pub fn is_empty(&self) -> bool {
        self.times.is_empty()
    }
}

/// All decoded sections from a `.modraw` file, ready for netCDF output.
///
/// Every field is optional — the writer silently skips empty sections.
#[derive(Debug, Default)]
pub struct Dataset {
    /// ASCII text header fields (FCTD files only; `None` for modsom).
    pub file_header: Option<FileHeader>,
    /// `$SOM3` setup metadata.
    pub metadata: Option<MetaData>,
    /// `$DCAL` SBE49 calibration (for `sensor_sn` attribute).
    pub calibration: Option<SbeCalibration>,
    /// Decoded `$EFE4` records in columnar layout.
    pub efe: EfeData,
    /// Decoded `$SB49` / `$SB41` CTD records.
    pub ctd: Vec<CtdRecord>,
    /// Decoded `$GPGGA` / `$INGGA` GPS records.
    pub gps: Vec<GpsRecord>,
    /// Decoded `$VNMAR` attitude records.
    pub vnav: Vec<VnavRecord>,
    /// Decoded `$ECOP` raw-payload records.
    pub ecop: Vec<EcopRecord>,
    /// Decoded `$ALT` altimeter records.
    pub alt: Vec<AltRecord>,
    /// Decoded `$ISAP` ISA500 records.
    pub isap: Vec<IsapRecord>,
}

/// Write a [`Dataset`] to a NetCDF file at `path`.
///
/// Creates the file (overwriting if it already exists). Sections are
/// written in order: global attributes → EFE. Later plan steps add
/// CTD, GPS, and remaining sections.
pub fn write_netcdf<P: AsRef<Path>>(path: P, ds: &Dataset) -> Result<()> {
    let mut file = netcdf::create(path.as_ref())?;

    // ── Global attributes from FileHeader ──────────────────────────
    if let Some(hdr) = &ds.file_header {
        if let Some(v) = hdr.offset_time {
            file.add_attribute("offset_time", v)?;
        }
        if let Some(v) = hdr.system_time {
            file.add_attribute("system_time", v)?;
        }
        if let Some(s) = &hdr.gm_time {
            file.add_attribute("gm_time", s.as_str())?;
        }
        if let Some(s) = &hdr.cruise {
            file.add_attribute("cruise", s.as_str())?;
        }
        if let Some(s) = &hdr.survey {
            file.add_attribute("survey", s.as_str())?;
        }
        if let Some(s) = &hdr.vessel {
            file.add_attribute("vessel", s.as_str())?;
        }
    }

    // ── sensor_sn from $DCAL calibration ──────────────────────────
    if let Some(cal) = &ds.calibration {
        file.add_attribute("sensor_sn", cal.serial_no.as_str())?;
    }

    // ── EFE section ────────────────────────────────────────────────
    if !ds.efe.is_empty() {
        if ds.efe.n_channels == 0 {
            return Err(crate::error::ModrawError::InvalidPayload {
                marker: "$EFE4".to_string(),
                reason: "EfeData has records but n_channels == 0".to_string(),
            });
        }

        let n_records = ds.efe.len();
        let n_channels = ds.efe.n_channels;

        file.add_dimension("efe_time", n_records)?;

        // efe_time — 1D f64, single bulk write
        let mut v_time = file.add_variable::<f64>("efe_time", &["efe_time"])?;
        v_time.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v_time.put_values(&ds.efe.times, ..)?;

        if let Some(meta) = &ds.metadata {
            // Per-channel 1D variables with counts-to-physical conversion.
            for (i, sensor) in meta.sensors.iter().enumerate() {
                // Extract column i from the flat row-major counts array.
                let col: Vec<u32> = (0..n_records)
                    .map(|r| ds.efe.counts[r * n_channels + i])
                    .collect();

                // Write {name}_count
                let count_name = format!("{}_count", sensor.name);
                let mut v = file.add_variable::<u32>(&count_name, &["efe_time"])?;
                v.put_attribute("long_name", format!("{} raw ADC count", sensor.name).as_str())?;
                v.put_values(&col, ..)?;

                // Convert counts to volts, then to final physical unit.
                let volts: Vec<f64> = col
                    .iter()
                    .map(|&c| count_to_volt(c, sensor.full_range, sensor.adc_conf))
                    .collect();

                if sensor.full_range == 1.8 {
                    // Accelerometer: write {name}_g (drop _volt).
                    let gs: Vec<f64> = volts.iter().map(|&v| volt_to_g(v)).collect();
                    let g_name = format!("{}_g", sensor.name);
                    let mut v = file.add_variable::<f64>(&g_name, &["efe_time"])?;
                    v.put_attribute("units", "g")?;
                    v.put_values(&gs, ..)?;
                } else {
                    // Non-accelerometer: write {name}_volt.
                    let volt_name = format!("{}_volt", sensor.name);
                    let mut v = file.add_variable::<f64>(&volt_name, &["efe_time"])?;
                    v.put_attribute("units", "V")?;
                    v.put_values(&volts, ..)?;
                }
            }
        } else {
            // Fallback: no metadata — write raw 2D efe_counts.
            file.add_dimension("efe_channel", n_channels)?;
            let mut v_counts =
                file.add_variable::<u32>("efe_counts", &["efe_time", "efe_channel"])?;
            v_counts.put_attribute("long_name", "raw ADC counts")?;
            v_counts.put_values(&ds.efe.counts, ..)?;
        }
    }

    // ── CTD section (backward-compatible variable names) ─────────
    if !ds.ctd.is_empty() {
        file.add_dimension("time", ds.ctd.len())?;

        let mut v = file.add_variable::<f64>("time", &["time"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_values(&ds.ctd.iter().map(|r| r.time_s).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("temperature", &["time"])?;
        v.put_attribute("units", "degree_Celsius")?;
        v.put_values(&ds.ctd.iter().map(|r| r.temp).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("conductivity", &["time"])?;
        v.put_attribute("units", "S/m")?;
        v.put_values(&ds.ctd.iter().map(|r| r.cond).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("pressure", &["time"])?;
        v.put_attribute("units", "dbar")?;
        v.put_values(&ds.ctd.iter().map(|r| r.pres).collect::<Vec<_>>(), ..)?;
    }

    // ── GPS section (backward-compatible variable names) ───────
    if !ds.gps.is_empty() {
        file.add_dimension("time_gps", ds.gps.len())?;

        let mut v = file.add_variable::<f64>("time_gps", &["time_gps"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_values(&ds.gps.iter().map(|r| r.time_s).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("time_gps_utc", &["time_gps"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_attribute("comment", "UTC time derived from GPGGA NMEA sentence")?;
        v.put_values(&ds.gps.iter().map(|r| r.nmea_time_s).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("latitude", &["time_gps"])?;
        v.put_attribute("units", "degrees_north")?;
        v.put_values(&ds.gps.iter().map(|r| r.lat).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("longitude", &["time_gps"])?;
        v.put_attribute("units", "degrees_east")?;
        v.put_values(&ds.gps.iter().map(|r| r.lon).collect::<Vec<_>>(), ..)?;
    }

    // ── VNAV section ──────────────────────────────────────────────
    if !ds.vnav.is_empty() {
        file.add_dimension("time_vnav", ds.vnav.len())?;

        let mut v = file.add_variable::<f64>("vnav_yaw", &["time_vnav"])?;
        v.put_attribute("units", "degrees")?;
        v.put_values(&ds.vnav.iter().map(|r| r.yaw).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("vnav_pitch", &["time_vnav"])?;
        v.put_attribute("units", "degrees")?;
        v.put_values(&ds.vnav.iter().map(|r| r.pitch).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("vnav_roll", &["time_vnav"])?;
        v.put_attribute("units", "degrees")?;
        v.put_values(&ds.vnav.iter().map(|r| r.roll).collect::<Vec<_>>(), ..)?;
    }

    // ── ECOP section ──────────────────────────────────────────────
    if !ds.ecop.is_empty() {
        file.add_dimension("time_ecop", ds.ecop.len())?;

        let mut v = file.add_variable::<f64>("time_ecop", &["time_ecop"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_values(&ds.ecop.iter().map(|r| r.time_s).collect::<Vec<_>>(), ..)?;
    }

    // ── ALT section ───────────────────────────────────────────────
    if !ds.alt.is_empty() {
        file.add_dimension("time_alt", ds.alt.len())?;

        let mut v = file.add_variable::<f64>("time_alt", &["time_alt"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_values(&ds.alt.iter().map(|r| r.time_s).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("alt_distance", &["time_alt"])?;
        v.put_attribute("units", "m")?;
        v.put_values(&ds.alt.iter().map(|r| r.distance_m).collect::<Vec<_>>(), ..)?;
    }

    // ── ISAP section ──────────────────────────────────────────────
    if !ds.isap.is_empty() {
        file.add_dimension("time_isap", ds.isap.len())?;

        let mut v = file.add_variable::<f64>("time_isap", &["time_isap"])?;
        v.put_attribute("units", "seconds since 1970-01-01 00:00:00")?;
        v.put_values(&ds.isap.iter().map(|r| r.time_s).collect::<Vec<_>>(), ..)?;

        let mut v = file.add_variable::<f64>("isap_distance", &["time_isap"])?;
        v.put_attribute("units", "m")?;
        v.put_values(&ds.isap.iter().map(|r| r.distance_m).collect::<Vec<_>>(), ..)?;
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Round-trip: write a small EFE dataset with per-channel variables,
    /// read it back and verify counts, volts, and g values.
    #[test]
    fn roundtrip_efe_section() {
        use crate::setup::{AdcConf, SensorMeta};

        let dir = std::env::temp_dir().join("modraw_nc_test");
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("test_efe.nc");

        let ds = Dataset {
            file_header: Some(FileHeader {
                offset_time: Some(1_735_689_601.0),
                system_time: Some(2_923_883_398.0),
                gm_time: Some("12/5/2025 9:53:54".to_string()),
                cruise: Some("MOTIVE".to_string()),
                vessel: Some("FCTD1".to_string()),
                survey: Some("25_1205_d07".to_string()),
                raw: String::new(),
            }),
            metadata: Some(MetaData {
                n_channels: 3,
                channels: vec!["t1".into(), "s1".into(), "a1".into()],
                sensors: vec![
                    SensorMeta { name: "t1".into(), adc_conf: AdcConf::Unipolar, full_range: 2.5 },
                    SensorMeta { name: "s1".into(), adc_conf: AdcConf::Bipolar, full_range: 2.5 },
                    SensorMeta { name: "a1".into(), adc_conf: AdcConf::Unipolar, full_range: 1.8 },
                ],
                recs_per_block: 80,
            }),
            efe: EfeData {
                times: vec![1000.0, 1001.0],
                counts: vec![100, 200, 300, 110, 210, 310],
                n_channels: 3,
            },
            ..Default::default()
        };

        write_netcdf(&path, &ds).unwrap();

        // Read back and verify.
        let f = netcdf::open(&path).unwrap();

        // Global attrs
        assert_eq!(
            f.attribute("offset_time").unwrap().value().unwrap(),
            netcdf::AttributeValue::Double(1_735_689_601.0)
        );
        assert_eq!(
            f.attribute("cruise").unwrap().value().unwrap(),
            netcdf::AttributeValue::Str("MOTIVE".into())
        );

        // No more efe_channel dimension or efe_channel_names attribute.
        assert!(f.dimension("efe_channel").is_none());
        assert!(f.attribute("efe_channel_names").is_none());
        assert!(f.variable("efe_counts").is_none());

        // Dimensions
        assert_eq!(f.dimension("efe_time").unwrap().len(), 2);

        // efe_time variable
        let v_time = f.variable("efe_time").unwrap();
        let times: Vec<f64> = v_time.get_values(..).unwrap();
        assert_eq!(times, vec![1000.0, 1001.0]);

        // Per-channel count variables
        let t1_count: Vec<u32> = f.variable("t1_count").unwrap().get_values(..).unwrap();
        assert_eq!(t1_count, vec![100, 110]);

        let s1_count: Vec<u32> = f.variable("s1_count").unwrap().get_values(..).unwrap();
        assert_eq!(s1_count, vec![200, 210]);

        let a1_count: Vec<u32> = f.variable("a1_count").unwrap().get_values(..).unwrap();
        assert_eq!(a1_count, vec![300, 310]);

        // t1_volt (Unipolar, FR=2.5): 100 → 2.5 * 100 / 2^24
        let t1_volt: Vec<f64> = f.variable("t1_volt").unwrap().get_values(..).unwrap();
        let expected_t1_v0 = 2.5 * 100.0 / (1u32 << 24) as f64;
        assert!((t1_volt[0] - expected_t1_v0).abs() < 1e-12);

        // s1_volt (Bipolar, FR=2.5): 200 → 2.5 * (200 / 2^23 - 1)
        let s1_volt: Vec<f64> = f.variable("s1_volt").unwrap().get_values(..).unwrap();
        let expected_s1_v0 = 2.5 * (200.0 / (1u32 << 23) as f64 - 1.0);
        assert!((s1_volt[0] - expected_s1_v0).abs() < 1e-12);

        // a1 gets _g, not _volt (Unipolar, FR=1.8)
        assert!(f.variable("a1_volt").is_none());
        let a1_g: Vec<f64> = f.variable("a1_g").unwrap().get_values(..).unwrap();
        let expected_a1_volt = 1.8 * 300.0 / (1u32 << 24) as f64;
        let expected_a1_g = (expected_a1_volt - 0.9) / 0.4;
        assert!((a1_g[0] - expected_a1_g).abs() < 1e-12);
    }

    /// Empty EFE vec → no EFE dimensions/variables created.
    #[test]
    fn empty_efe_produces_no_efe_section() {
        let dir = std::env::temp_dir().join("modraw_nc_test");
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("test_empty.nc");

        let ds = Dataset::default();
        write_netcdf(&path, &ds).unwrap();

        let f = netcdf::open(&path).unwrap();
        assert!(f.dimension("efe_time").is_none());
        assert!(f.variable("efe_counts").is_none());
    }

    /// No FileHeader or MetaData → no global header attributes; EFE falls
    /// back to 2D `efe_counts` layout.
    #[test]
    fn no_header_produces_no_header_attrs() {
        let dir = std::env::temp_dir().join("modraw_nc_test");
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("test_no_hdr.nc");

        let ds = Dataset {
            file_header: None,
            metadata: None,
            efe: EfeData {
                times: vec![42.0],
                counts: vec![1],
                n_channels: 1,
            },
            ..Default::default()
        };
        write_netcdf(&path, &ds).unwrap();

        let f = netcdf::open(&path).unwrap();
        assert!(f.attribute("offset_time").is_none());
        assert!(f.attribute("cruise").is_none());
        // EFE section still written — fallback 2D layout
        assert_eq!(f.dimension("efe_time").unwrap().len(), 1);
        assert_eq!(f.dimension("efe_channel").unwrap().len(), 1);
        let counts: Vec<u32> = f.variable("efe_counts").unwrap().get_values(..).unwrap();
        assert_eq!(counts, vec![1]);
    }
}
