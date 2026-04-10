//! `$ECOP` — ECO-Puck fluorometer / backscatter records.
//!
//! `$ECOP` packets are binary-framed. For now the decoder emits the raw
//! payload and timestamps without semantic interpretation. The payload
//! appears to be ASCII hex records (one per block) in the FCTD fixture.
//!
//! Matlab reference: this packet type is processed downstream but the
//! v4 reader simply collects it; semantic decoding is deferred.

use crate::error::{ModrawError, Result};
use crate::framer::Packet;
use crate::timestamps::{TimestampKind, seconds_since_epoch};

/// A minimally-decoded ECO-Puck record.
#[derive(Debug, Clone, PartialEq)]
pub struct EcopRecord {
    /// Seconds since epoch (or device-uptime if no offset).
    pub time_s: f64,
    /// Optional laptop timestamp in centiseconds.
    pub laptop_ts_cs: Option<u64>,
    /// Raw payload bytes, preserved verbatim for downstream processing.
    pub raw_payload: Vec<u8>,
}

/// Decode an `$ECOP` packet into an [`EcopRecord`].
///
/// Semantic decoding of the payload is deferred — this function only
/// extracts the timestamp and preserves the raw bytes.
pub fn decode_ecop(
    packet: &Packet<'_>,
    kind: TimestampKind,
    offset_time: Option<f64>,
) -> Result<EcopRecord> {
    if !matches!(&packet.marker, b"ECOP") {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $ECOP".to_string(),
        });
    }

    let time_s = seconds_since_epoch(packet.timestamp_ms, kind, offset_time);
    Ok(EcopRecord {
        time_s,
        laptop_ts_cs: packet.laptop_ts_cs,
        raw_payload: packet.payload.to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::BinaryFramer;

    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../../fctd_motive/FCTD25_12_05_095354.modraw");

    /// First $ECOP from the FCTD fixture has a 28-byte ASCII payload.
    #[test]
    fn decodes_fctd_first_ecop() {
        let mut found = false;
        for pkt in BinaryFramer::new(FCTD_FIXTURE) {
            if pkt.marker.starts_with(b"ECOP") {
                let rec = decode_ecop(&pkt, TimestampKind::Epoch, None).unwrap();
                assert_eq!(rec.raw_payload.len(), 28);
                assert!(rec.time_s > 1e9); // epoch timestamp
                found = true;
                break;
            }
        }
        assert!(found, "no $ECOP in FCTD fixture");
    }

    /// Wrong marker → error.
    #[test]
    fn rejects_wrong_marker() {
        let pkt = Packet {
            marker: *b"SB49",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: &[],
        };
        assert!(decode_ecop(&pkt, TimestampKind::Epoch, None).is_err());
    }
}
