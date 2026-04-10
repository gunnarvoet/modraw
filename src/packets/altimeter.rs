//! `$ALT` and `$ISAP` — Altimeter / ISA500 distance readings.
//!
//! ## `$ALT`
//! The altimeter repurposes the binary frame's 8-hex "payload length"
//! field as a decimal altimeter reading in units of 10 µs. The actual
//! payload may be empty. Because the BinaryFramer interprets that field
//! as a hex length, ALT packets cannot be framed correctly by the generic
//! framer. The decoder therefore takes a pre-extracted `alt_reading_usec`
//! value rather than a `Packet`.
//!
//! Matlab reference: `mod_som_read_epsi_files_v4.m` lines 660–747.
//!
//! ## `$ISAP`
//! The ISA500 sends a distance reading in meters as ASCII text inside the
//! binary payload. Matlab reference: lines 749–845.
//!
//! Neither marker appears in the two repo fixtures; tests are unit-only.

use crate::error::{ModrawError, Result};
use crate::framer::Packet;
use crate::timestamps::{TimestampKind, seconds_since_epoch};

/// A single altimeter reading.
#[derive(Debug, Clone, PartialEq)]
pub struct AltRecord {
    /// Seconds since epoch (or device-uptime if no offset).
    pub time_s: f64,
    /// Raw distance reading in meters, derived from the 10-µs count
    /// (`count × 1e-5 × 1500 m/s`).
    pub distance_m: f64,
}

/// A single ISA500 distance reading.
#[derive(Debug, Clone, PartialEq)]
pub struct IsapRecord {
    /// Seconds since epoch (or device-uptime if no offset).
    pub time_s: f64,
    /// Distance in meters (ISA500 sends meters directly).
    pub distance_m: f64,
}

/// Decode an `$ALT` reading from its frame-header fields.
///
/// The 8-char "length" field is a decimal integer representing tens of
/// microseconds of two-way travel time. The conversion is:
/// `distance_m = reading * 1e-5 * 1500`.
///
/// `alt_length_str` is the raw 8-character ASCII string from the frame
/// header's length position.
pub fn decode_alt(
    timestamp_ms: u64,
    alt_length_str: &str,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<AltRecord> {
    let reading: f64 = alt_length_str.trim().parse().map_err(|_| {
        ModrawError::InvalidPayload {
            marker: "$ALT ".to_string(),
            reason: format!("cannot parse altimeter reading '{alt_length_str}' as number"),
        }
    })?;
    let time_s = seconds_since_epoch(timestamp_ms, kind, offset_time);
    let distance_m = reading * 1e-5 * 1500.0;
    Ok(AltRecord { time_s, distance_m })
}

/// Decode an `$ISAP` packet's distance reading.
///
/// The ISA500 embeds a decimal distance (in meters) as ASCII text in its
/// payload. Matlab v4 line 798 extracts the text from a specific offset;
/// we parse the entire payload as a decimal float.
pub fn decode_isap(
    packet: &Packet<'_>,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<IsapRecord> {
    if &packet.marker != b"ISAP" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $ISAP".to_string(),
        });
    }

    let text = std::str::from_utf8(packet.payload).map_err(|_| ModrawError::InvalidPayload {
        marker: "$ISAP".to_string(),
        reason: "payload is not valid ASCII".to_string(),
    })?;

    let distance_m: f64 = text.trim().parse().map_err(|_| ModrawError::InvalidPayload {
        marker: "$ISAP".to_string(),
        reason: format!("cannot parse ISAP distance '{text}' as number"),
    })?;

    let time_s = seconds_since_epoch(packet.timestamp_ms, kind, offset_time);
    Ok(IsapRecord { time_s, distance_m })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alt_converts_ten_usec_to_meters() {
        // 10000 × 10µs × 1500 m/s = 10000 * 1e-5 * 1500 = 150.0 m
        let rec = decode_alt(0, "00010000", TimestampKind::Uptime, None).unwrap();
        assert_eq!(rec.distance_m, 150.0);
        assert_eq!(rec.time_s, 0.0);
    }

    #[test]
    fn alt_with_epoch_timestamp() {
        let rec = decode_alt(
            1_735_689_601_000,
            "00005000",
            TimestampKind::Epoch,
            None,
        )
        .unwrap();
        assert_eq!(rec.time_s, 1_735_689_601.0);
        assert_eq!(rec.distance_m, 75.0); // 5000 * 1e-5 * 1500
    }

    #[test]
    fn alt_rejects_non_numeric() {
        assert!(decode_alt(0, "DEADBEEF", TimestampKind::Uptime, None).is_err());
    }

    #[test]
    fn isap_parses_meter_reading() {
        let payload = b"  12.345 ";
        let pkt = Packet {
            marker: *b"ISAP",
            timestamp_ms: 1_735_689_601_000,
            laptop_ts_cs: None,
            payload: payload.as_slice(),
        };
        let rec = decode_isap(&pkt, TimestampKind::Epoch, None).unwrap();
        assert_eq!(rec.time_s, 1_735_689_601.0);
        assert!((rec.distance_m - 12.345).abs() < 1e-10);
    }

    #[test]
    fn isap_rejects_wrong_marker() {
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: b"10.0",
        };
        assert!(decode_isap(&pkt, TimestampKind::Uptime, None).is_err());
    }
}
