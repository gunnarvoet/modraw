//! Timestamp conversions and classifiers shared across decoders.
//!
//! The `.modraw` format mixes two very different time bases in the same
//! `u64` slot:
//!
//! - **Epoch-ms** — milliseconds since `1970-01-01T00:00:00Z`, written
//!   whenever the device has a real-time clock synced with the laptop.
//!   Values look like `1.7e12`.
//! - **Uptime-ms** — milliseconds since the firmware powered on. Used on
//!   standalone EPSI deployments that never see a clock-sync message.
//!   Values stay below a few hundred million.
//!
//! Matlab v4 (`mod_som_read_epsi_files_v4.m:425`) disambiguates the two
//! by taking the median of the timestamp array: `> 1e9` → epoch,
//! otherwise uptime. We expose the same rule here for single values and
//! for slices.

/// Which time base a `u64` timestamp slot is speaking in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimestampKind {
    /// Milliseconds since the POSIX epoch.
    Epoch,
    /// Milliseconds since firmware power-on. Must be added to the
    /// `offset_time` from the file's ASCII header to land on a wall
    /// clock.
    Uptime,
}

/// Classify a single timestamp value. Mirrors Matlab v4 line 425.
///
/// The cutoff is `1e9` ms = ~11.57 days, which sits comfortably between
/// any realistic device uptime (hours to days) and any realistic epoch
/// timestamp (`~1.7e12` ms, mid-2020s).
pub fn classify(ts_ms: u64) -> TimestampKind {
    if ts_ms > 1_000_000_000 {
        TimestampKind::Epoch
    } else {
        TimestampKind::Uptime
    }
}

/// Classify a slice of timestamps using the median — the robust version
/// Matlab v4 uses. Returns `Uptime` for an empty slice (the neutral
/// default; callers will still need an `offset_time` to do anything
/// useful with it).
pub fn classify_slice(samples: &[u64]) -> TimestampKind {
    if samples.is_empty() {
        return TimestampKind::Uptime;
    }
    let mut sorted: Vec<u64> = samples.to_vec();
    sorted.sort_unstable();
    classify(sorted[sorted.len() / 2])
}

/// Convert a `u64` timestamp-in-milliseconds to `f64` seconds since the
/// POSIX epoch.
///
/// For [`TimestampKind::Epoch`] the conversion is just `ts_ms / 1000`.
/// For [`TimestampKind::Uptime`] it is `ts_ms / 1000 + offset_time`,
/// where `offset_time` must be supplied (e.g. from
/// [`FileHeader::offset_time`](crate::file_header::FileHeader::offset_time))
/// for the result to be wall-clock meaningful. If `offset_time` is
/// `None` the function returns the uptime seconds unmodified — callers
/// should treat that as "seconds since power-on" rather than a wall
/// clock.
pub fn seconds_since_epoch(
    ts_ms: u64,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> f64 {
    let secs = ts_ms as f64 / 1000.0;
    match kind {
        TimestampKind::Epoch => secs,
        TimestampKind::Uptime => secs + offset_time.unwrap_or(0.0),
    }
}

/// Parse an NMEA `HHMMSS.ss` UTC time field into seconds since midnight.
///
/// Returns `None` if the input is malformed (shorter than 6 chars, or
/// any component fails to parse).
pub fn nmea_hms_to_seconds(hms: &str) -> Option<f64> {
    if hms.len() < 6 {
        return None;
    }
    let h = hms.get(0..2)?.parse::<f64>().ok()?;
    let m = hms.get(2..4)?.parse::<f64>().ok()?;
    let s = hms.get(4..)?.parse::<f64>().ok()?;
    Some(h * 3600.0 + m * 60.0 + s)
}

/// Compute the "midnight" POSIX timestamp for the UTC day that aligns
/// with a GPS `seconds_in_day_gps` reading, given a laptop POSIX
/// timestamp `laptop_ts_s`.
///
/// Most of the time the laptop and GPS are on the same day and this is
/// just `floor(laptop_ts_s / 86400) * 86400`. The interesting case is
/// the midnight rollover: if the laptop says `23:59:59` and the GPS
/// reads `00:00:01`, the GPS sentence is in the NEXT day; the mirror
/// case applies at the other boundary. The 400-second guard matches
/// the current Rust implementation and is big enough to cover realistic
/// GPS-vs-laptop clock skew without accidentally rolling a mid-day
/// reading.
///
/// Returns the midnight POSIX-seconds value such that
/// `midnight + seconds_in_day_gps` is the wall-clock UTC timestamp the
/// GPS sentence refers to.
pub fn align_gps_day_to_laptop(laptop_ts_s: f64, seconds_in_day_gps: f64) -> f64 {
    const DAY: f64 = 86_400.0;
    const ROLLOVER_GUARD: f64 = 400.0;

    let seconds_since_midnight = laptop_ts_s.rem_euclid(DAY);
    let mut midnight = laptop_ts_s - seconds_since_midnight;

    if seconds_since_midnight > DAY - ROLLOVER_GUARD && seconds_in_day_gps < ROLLOVER_GUARD {
        midnight += DAY;
    } else if seconds_since_midnight < ROLLOVER_GUARD
        && seconds_in_day_gps > DAY - ROLLOVER_GUARD
    {
        midnight -= DAY;
    }
    midnight
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classify_single_values() {
        // Just above the cutoff — epoch.
        assert_eq!(classify(1_000_000_001), TimestampKind::Epoch);
        // Realistic mid-2025 epoch-ms.
        assert_eq!(classify(1_735_689_601_000), TimestampKind::Epoch);
        // Below cutoff — uptime.
        assert_eq!(classify(500_000_000), TimestampKind::Uptime);
        // Cutoff value itself is NOT classified as epoch (strict `>`).
        assert_eq!(classify(1_000_000_000), TimestampKind::Uptime);
    }

    #[test]
    fn classify_slice_uses_median() {
        // One outlier near epoch values shouldn't flip a mostly-uptime
        // array. Median of [100, 200, 1_999_999_999_999, 400, 500] is
        // 500 → Uptime.
        let samples = [100u64, 200, 1_999_999_999_999, 400, 500];
        assert_eq!(classify_slice(&samples), TimestampKind::Uptime);

        // Conversely, a mostly-epoch slice classifies as Epoch.
        let samples = [1_700_000_000_000u64, 1_700_000_001_000, 50, 1_700_000_002_000];
        assert_eq!(classify_slice(&samples), TimestampKind::Epoch);

        // Empty slice → Uptime (neutral default).
        assert_eq!(classify_slice(&[]), TimestampKind::Uptime);
    }

    #[test]
    fn seconds_since_epoch_epoch_path() {
        // Just the `ms / 1000` conversion; offset_time is ignored.
        let s = seconds_since_epoch(1_735_689_601_000, TimestampKind::Epoch, Some(999.0));
        assert_eq!(s, 1_735_689_601.0);
    }

    #[test]
    fn seconds_since_epoch_uptime_path() {
        // 1000 ms uptime + FCTD fixture's OFFSET_TIME.
        let s = seconds_since_epoch(
            1_000,
            TimestampKind::Uptime,
            Some(1_735_689_601.0),
        );
        assert_eq!(s, 1_735_689_602.0);

        // Without an offset, uptime seconds pass through raw.
        let s = seconds_since_epoch(2_500, TimestampKind::Uptime, None);
        assert_eq!(s, 2.5);
    }

    #[test]
    fn nmea_hms_parses_standard_form() {
        // 09:53:54 → 35_634 s.
        assert_eq!(nmea_hms_to_seconds("095354"), Some(35_634.0));
        // Fractional seconds.
        assert_eq!(nmea_hms_to_seconds("095354.25"), Some(35_634.25));
    }

    #[test]
    fn nmea_hms_rejects_short_input() {
        assert_eq!(nmea_hms_to_seconds("0953"), None);
        assert_eq!(nmea_hms_to_seconds(""), None);
    }

    #[test]
    fn gps_day_alignment_no_rollover() {
        // Laptop and GPS agree on the day — midnight is just the floor.
        // Anchor to a clean UTC midnight (2025-01-01 00:00:00 = 1_735_689_600).
        let day_start = 1_735_689_600.0;
        let laptop = day_start + 12.0 * 3600.0; // noon
        let gps_sod = 12.0 * 3600.0; // also noon
        let midnight = align_gps_day_to_laptop(laptop, gps_sod);
        assert_eq!(midnight, day_start);
        assert_eq!(midnight + gps_sod, laptop);
    }

    #[test]
    fn gps_day_alignment_rolls_forward() {
        // Laptop says 23:59:59 (just before midnight), GPS says 00:00:01.
        let laptop_day_start = 1_735_689_601_f64 - (1_735_689_601_f64 % 86_400.0);
        let laptop = laptop_day_start + 86_399.0;
        let gps_sod = 1.0;
        let midnight = align_gps_day_to_laptop(laptop, gps_sod);
        // The GPS reading belongs to the NEXT day, so midnight should
        // have advanced by 86_400.
        assert_eq!(midnight, laptop_day_start + 86_400.0);
    }

    #[test]
    fn gps_day_alignment_rolls_backward() {
        // Laptop says 00:00:01, GPS says 23:59:59.
        let laptop_day_start = 1_735_689_601_f64 - (1_735_689_601_f64 % 86_400.0);
        let laptop = laptop_day_start + 1.0;
        let gps_sod = 86_399.0;
        let midnight = align_gps_day_to_laptop(laptop, gps_sod);
        assert_eq!(midnight, laptop_day_start - 86_400.0);
    }
}
