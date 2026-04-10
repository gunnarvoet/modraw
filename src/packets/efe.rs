//! `$EFE4` — Analog front-end samples from the EPSI/FCTD payload.
//!
//! An `$EFE4` packet carries exactly **80 records**, each of which is:
//!
//! | Bytes              | Content                              |
//! |--------------------|--------------------------------------|
//! | 0..8               | LE `u64` timestamp in milliseconds   |
//! | 8..8+3*n_channels  | BE 3-byte ADC counts, one per channel|
//!
//! Record stride is therefore `8 + 3 * n_channels` bytes and the total
//! payload length is `80 * stride`. For the 7-channel fixtures in this
//! repo that works out to `80 * 29 = 2320` bytes, which matches every
//! `$EFE4` packet in both `modsom_0.modraw` and the FCTD fixture.
//!
//! Matlab reference: `mod_som_read_epsi_files_v4.m` lines 283–456 —
//! particularly line 304 (`recs_per_block = 80`), line 343 (length
//! check), line 348 (unsigned 24-bit counts), line 374 (LE timestamp
//! layout), and line 381 (BE 3-byte sample layout).

use crate::error::{ModrawError, Result};
use crate::framer::Packet;
use crate::setup::AdcConf;
use crate::timestamps::{TimestampKind, seconds_since_epoch};

/// Number of records in a single `$EFE4` block. Hard-coded in Matlab
/// v4 line 304 and matched by every block in both sample fixtures.
pub const RECS_PER_BLOCK: usize = 80;

/// Length of the per-record timestamp field in bytes.
pub const TIMESTAMP_LEN: usize = 8;

/// Width of a single ADC sample in bytes (24-bit unsigned, big-endian).
pub const SAMPLE_LEN: usize = 3;

/// Convert a raw 24-bit ADC count to voltage.
///
/// - **Unipolar**: `volt = full_range / gain * counts / 2^24`
/// - **Bipolar**:  `volt = full_range / gain * (counts / 2^23 - 1)`
///
/// Gain is always 1. Reference: `mod_som_read_epsi_files_v4.m` lines 391–407.
pub fn count_to_volt(count: u32, full_range: f64, adc_conf: AdcConf) -> f64 {
    match adc_conf {
        AdcConf::Unipolar => full_range * (count as f64) / (1u32 << 24) as f64,
        AdcConf::Bipolar => full_range * ((count as f64) / (1u32 << 23) as f64 - 1.0),
    }
}

/// Convert accelerometer voltage to g-units.
///
/// `g = (volt - acc_offset) / acc_factor` where `acc_offset = 0.9 V`
/// (half of 1.8 V full range) and `acc_factor = 0.4` (400 mV/g).
///
/// Reference: `mod_som_read_epsi_files_v4.m` lines 409–413.
pub fn volt_to_g(volt: f64) -> f64 {
    (volt - 0.9) / 0.4
}

/// One EFE sample block (80 of these per `$EFE4` packet).
#[derive(Debug, Clone, PartialEq)]
pub struct EfeRecord {
    /// Seconds since `1970-01-01T00:00:00Z`. The conversion uses the
    /// `TimestampKind` + `offset_time` supplied to [`decode_efe4`]; if
    /// the file is uptime-based and no offset was passed, this is
    /// "seconds since power-on" instead.
    pub time_s: f64,
    /// Raw ADC counts, one per channel, in channel order as reported by
    /// `$SOM3`. Stored unsigned (Matlab v4 line 348) — no volt / g-unit
    /// conversion is applied at this layer.
    pub counts: Vec<u32>,
}

/// Decode a single `$EFE4` packet into its 80 records.
///
/// `n_channels` must match what the setup parser reported for this
/// file. A payload whose length doesn't satisfy
/// `80 * (8 + 3 * n_channels)` is rejected with
/// [`ModrawError::InvalidPayload`] — the Matlab reference logs and
/// skips such blocks, and the caller should generally do the same
/// (continue iterating rather than aborting the whole file).
pub fn decode_efe4(
    packet: &Packet<'_>,
    n_channels: u32,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<Vec<EfeRecord>> {
    if &packet.marker != b"EFE4" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $EFE4".to_string(),
        });
    }
    if n_channels == 0 {
        return Err(ModrawError::InvalidPayload {
            marker: "$EFE4".to_string(),
            reason: "n_channels must be > 0".to_string(),
        });
    }

    let n_ch = n_channels as usize;
    let rec_size = TIMESTAMP_LEN + SAMPLE_LEN * n_ch;
    let expected = RECS_PER_BLOCK * rec_size;
    if packet.payload.len() != expected {
        return Err(ModrawError::InvalidPayload {
            marker: "$EFE4".to_string(),
            reason: format!(
                "payload length {} != expected {} ({} records × {} bytes)",
                packet.payload.len(),
                expected,
                RECS_PER_BLOCK,
                rec_size
            ),
        });
    }

    let mut records = Vec::with_capacity(RECS_PER_BLOCK);
    for r in 0..RECS_PER_BLOCK {
        let rec = &packet.payload[r * rec_size..(r + 1) * rec_size];
        // SAFETY: `rec_size >= 8` because `n_channels > 0`; slice
        // length is guaranteed by the length check above.
        let ts_bytes: [u8; 8] = rec[..TIMESTAMP_LEN].try_into().unwrap();
        let ts_ms = u64::from_le_bytes(ts_bytes);
        let time_s = seconds_since_epoch(ts_ms, kind, offset_time);

        let mut counts = Vec::with_capacity(n_ch);
        for c in 0..n_ch {
            let off = TIMESTAMP_LEN + c * SAMPLE_LEN;
            let b0 = rec[off] as u32;
            let b1 = rec[off + 1] as u32;
            let b2 = rec[off + 2] as u32;
            counts.push((b0 << 16) | (b1 << 8) | b2);
        }
        records.push(EfeRecord { time_s, counts });
    }

    Ok(records)
}

/// Decode a single `$EFE4` packet directly into columnar [`EfeData`]
/// buffers, avoiding per-record `Vec<u32>` allocations.
///
/// On the first call (when `efe_data` is empty), `n_channels` is stored
/// in `efe_data.n_channels`. Subsequent calls assert consistency.
pub fn decode_efe4_into(
    packet: &Packet<'_>,
    n_channels: u32,
    kind: TimestampKind,
    offset_time: Option<f64>,
    efe_data: &mut crate::netcdf_writer::EfeData,
) -> Result<()> {
    if &packet.marker != b"EFE4" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $EFE4".to_string(),
        });
    }
    if n_channels == 0 {
        return Err(ModrawError::InvalidPayload {
            marker: "$EFE4".to_string(),
            reason: "n_channels must be > 0".to_string(),
        });
    }

    let n_ch = n_channels as usize;

    // Set or verify channel count.
    if efe_data.is_empty() {
        efe_data.n_channels = n_ch;
    } else {
        debug_assert_eq!(
            efe_data.n_channels, n_ch,
            "n_channels changed mid-stream: was {}, now {}",
            efe_data.n_channels, n_ch
        );
    }

    let rec_size = TIMESTAMP_LEN + SAMPLE_LEN * n_ch;
    let expected = RECS_PER_BLOCK * rec_size;
    if packet.payload.len() != expected {
        return Err(ModrawError::InvalidPayload {
            marker: "$EFE4".to_string(),
            reason: format!(
                "payload length {} != expected {} ({} records × {} bytes)",
                packet.payload.len(),
                expected,
                RECS_PER_BLOCK,
                rec_size
            ),
        });
    }

    for r in 0..RECS_PER_BLOCK {
        let rec = &packet.payload[r * rec_size..(r + 1) * rec_size];
        let ts_bytes: [u8; 8] = rec[..TIMESTAMP_LEN].try_into().unwrap();
        let ts_ms = u64::from_le_bytes(ts_bytes);
        efe_data.times.push(seconds_since_epoch(ts_ms, kind, offset_time));

        for c in 0..n_ch {
            let off = TIMESTAMP_LEN + c * SAMPLE_LEN;
            let b0 = rec[off] as u32;
            let b1 = rec[off + 1] as u32;
            let b2 = rec[off + 2] as u32;
            efe_data.counts.push((b0 << 16) | (b1 << 8) | b2);
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::BinaryFramer;

    const MODSOM_FIXTURE: &[u8] = include_bytes!("../../tests/fixtures/modsom_mini.modraw");

    /// Pull the first `$EFE4` packet out of the modsom fixture.
    fn first_efe4_packet(buf: &[u8]) -> (Vec<u8>, u64) {
        for pkt in BinaryFramer::new(buf) {
            if &pkt.marker == b"EFE4" {
                return (pkt.payload.to_vec(), pkt.timestamp_ms);
            }
        }
        panic!("no $EFE4 in fixture");
    }

    /// Hand-decoded reference values from the first record of the
    /// first `$EFE4` packet in `raw/modsom_0.modraw`. These were
    /// computed by dumping the raw bytes with Python and applying
    /// `byte1*65536 + byte2*256 + byte3` per Matlab v4 line 381.
    ///
    /// Bytes (hex): `62 96 26 | 64 1a ab | 7f cf 79 | 7f d8 8c |
    ///               7e 74 9e | 8f 11 19 | b4 5c a5`
    #[test]
    fn decodes_modsom0_first_efe4_record_bit_for_bit() {
        let (payload, _) = first_efe4_packet(MODSOM_FIXTURE);
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();
        assert_eq!(records.len(), RECS_PER_BLOCK);
        assert_eq!(records[0].counts.len(), 7);
        assert_eq!(
            records[0].counts,
            vec![6_460_966, 6_560_427, 8_376_185, 8_378_508, 8_287_390, 9_376_025, 11_820_197]
        );
    }

    /// First-record timestamp comes out of the payload as a
    /// ~Aug 2024 epoch-ms value, which converts to ~1.72e9 s.
    #[test]
    fn decodes_modsom0_first_timestamp_as_epoch() {
        let (payload, _) = first_efe4_packet(MODSOM_FIXTURE);
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();

        // Hand-computed: rec[0] timestamp bytes are 86 2c dc 39 91 01 00 00
        // LE = 0x0000_0191_39dc_2c86 = 1_723_252_616_326 ms
        // ÷ 1000 = 1_723_252_616.326 s since epoch → mid-2024.
        assert_eq!(records[0].time_s, 1_723_252_616.326);
    }

    /// Timestamps within a block are monotonic — sanity check for the
    /// record stride and LE decoding.
    #[test]
    fn timestamps_are_monotonic_within_block() {
        let (payload, _) = first_efe4_packet(MODSOM_FIXTURE);
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();
        for pair in records.windows(2) {
            assert!(
                pair[1].time_s >= pair[0].time_s,
                "non-monotonic timestamps: {} -> {}",
                pair[0].time_s,
                pair[1].time_s
            );
        }
    }

    /// A payload whose length doesn't match the expected stride must
    /// be rejected — mirrors Matlab v4 line 343.
    #[test]
    fn rejects_wrong_length_payload() {
        let payload = vec![0u8; 80 * 29 - 1];
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let err = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap_err();
        match err {
            ModrawError::InvalidPayload { marker, reason } => {
                assert_eq!(marker, "$EFE4");
                assert!(reason.contains("payload length"));
            }
            other => panic!("expected InvalidPayload, got {other:?}"),
        }
    }

    /// A packet with the wrong marker is refused up front.
    #[test]
    fn rejects_wrong_marker() {
        let payload = vec![0u8; 80 * 29];
        let pkt = Packet {
            marker: *b"SB49",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let err = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap_err();
        assert!(matches!(err, ModrawError::InvalidPayload { .. }));
    }

    /// Uptime-kind timestamps pick up the caller's `offset_time`
    /// baseline so they land on a wall clock.
    #[test]
    fn uptime_offset_is_applied() {
        // Synthesize a packet whose first record has ts = 2500 ms
        // (uptime) and 7 channels of counts = 0.
        let rec_size = 8 + 3 * 7;
        let mut payload = vec![0u8; 80 * rec_size];
        payload[0..8].copy_from_slice(&2_500u64.to_le_bytes());

        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };
        let records = decode_efe4(
            &pkt,
            7,
            TimestampKind::Uptime,
            Some(1_735_689_601.0),
        )
        .unwrap();
        // 2.5 s uptime + 1_735_689_601 s offset.
        assert_eq!(records[0].time_s, 1_735_689_603.5);
    }

    /// `decode_efe4_into` produces identical results to `decode_efe4`.
    #[test]
    fn decode_into_matches_decode() {
        use crate::netcdf_writer::EfeData;

        let (payload, _) = first_efe4_packet(MODSOM_FIXTURE);
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &payload,
        };

        let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();

        let mut efe_data = EfeData::default();
        decode_efe4_into(&pkt, 7, TimestampKind::Epoch, None, &mut efe_data).unwrap();

        assert_eq!(efe_data.len(), records.len());
        assert_eq!(efe_data.n_channels, 7);
        for (i, rec) in records.iter().enumerate() {
            assert_eq!(efe_data.times[i], rec.time_s);
            let start = i * 7;
            assert_eq!(&efe_data.counts[start..start + 7], &rec.counts[..]);
        }
    }

    // ── Conversion function tests ────────────────────────────────

    #[test]
    fn count_to_volt_unipolar_midscale() {
        // Unipolar: count 2^23 at FR=2.5 → 2.5 * 2^23 / 2^24 = 1.25 V
        use crate::setup::AdcConf;
        let v = count_to_volt(1 << 23, 2.5, AdcConf::Unipolar);
        assert!((v - 1.25).abs() < 1e-12, "got {v}");
    }

    #[test]
    fn count_to_volt_bipolar_midscale() {
        // Bipolar: count 2^23 at FR=2.5 → 2.5 * (2^23 / 2^23 - 1) = 0.0 V
        use crate::setup::AdcConf;
        let v = count_to_volt(1 << 23, 2.5, AdcConf::Bipolar);
        assert!(v.abs() < 1e-12, "got {v}");
    }

    #[test]
    fn count_to_volt_unipolar_zero() {
        use crate::setup::AdcConf;
        let v = count_to_volt(0, 2.5, AdcConf::Unipolar);
        assert!(v.abs() < 1e-12, "got {v}");
    }

    #[test]
    fn count_to_volt_bipolar_full() {
        // Bipolar: count 2^24-1 at FR=2.5 → ~2.5 * (2^24-1 / 2^23 - 1) ≈ 2.5
        use crate::setup::AdcConf;
        let v = count_to_volt((1 << 24) - 1, 2.5, AdcConf::Bipolar);
        assert!((v - 2.5).abs() < 1e-5, "got {v}");
    }

    #[test]
    fn volt_to_g_zero() {
        // 0.9 V → 0.0 g (midpoint of 1.8 V range)
        let g = volt_to_g(0.9);
        assert!(g.abs() < 1e-12, "got {g}");
    }

    #[test]
    fn volt_to_g_one() {
        // 1.3 V → 1.0 g
        let g = volt_to_g(1.3);
        assert!((g - 1.0).abs() < 1e-12, "got {g}");
    }
}
