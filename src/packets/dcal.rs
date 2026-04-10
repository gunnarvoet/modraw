//! `$DCAL` — Sea-Bird CTD calibration coefficients.
//!
//! On FCTD files a single `$DCAL` packet carries the SBE49 calibration
//! as an ASCII blob (763 bytes in the sample fixture). The grammar is a
//! loose set of `KEY = value` lines, plus a one-off `SERIAL NO. <sn>`
//! line and descriptive section headers that we silently ignore:
//!
//! ```text
//!   SERIAL NO. 0537
//! temperature:  14-feb-25
//!     TA0 = 7.906934e-04
//!     TA1 = 2.938320e-04
//!     ...
//! conductivity:  14-feb-25
//!     G = -1.005065e+00
//!     H = 1.325720e-01
//!     ...
//! pressure S/N = 5021146, range = 2900 psia:  06-feb-25
//!     PA0 = -5.312621e-02
//!     ...
//! ```
//!
//! The same grammar is re-usable for the modsom-style ASCII text header
//! in files where the SBE cal is inlined (Matlab v4 `get_CalSBE_v2`
//! handles that path). [`parse_cal_text`] is a pure string parser; the
//! binary-packet wrapper is [`decode_dcal`].

use crate::error::{ModrawError, Result};
use crate::framer::Packet;

/// Sea-Bird 49 calibration coefficients.
///
/// Names mirror the SBE `.cal` file / `$DCAL` payload conventions, with
/// two small renames made for the sake of the Matlab reference reader:
/// `CTCOR` / `CPCOR` (from the DCAL blob) are stored as `ctcor` / `cpcor`
/// rather than `tcor` / `pcor`.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct SbeCalibration {
    pub serial_no: String,
    // temperature
    pub ta0: f64,
    pub ta1: f64,
    pub ta2: f64,
    pub ta3: f64,
    pub toffset: f64,
    // conductivity
    pub g: f64,
    pub h: f64,
    pub i: f64,
    pub j: f64,
    pub ctcor: f64,
    pub cpcor: f64,
    pub cslope: f64,
    // pressure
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

/// Decode a `$DCAL` binary packet into an [`SbeCalibration`].
///
/// Validates the marker, converts the payload to a UTF-8 string, and
/// hands it to [`parse_cal_text`]. Fails with
/// [`ModrawError::InvalidPayload`] if the marker doesn't match or the
/// payload isn't valid UTF-8.
pub fn decode_dcal(packet: &Packet<'_>) -> Result<SbeCalibration> {
    if &packet.marker != b"DCAL" {
        return Err(ModrawError::InvalidPayload {
            marker: format!("${}", String::from_utf8_lossy(&packet.marker)),
            reason: "expected marker $DCAL".to_string(),
        });
    }
    let text = std::str::from_utf8(packet.payload).map_err(|_| ModrawError::InvalidPayload {
        marker: "$DCAL".to_string(),
        reason: "payload is not valid UTF-8".to_string(),
    })?;
    Ok(parse_cal_text(text))
}

/// Parse an SBE calibration block from an ASCII string.
///
/// Unknown keys, comment-y section headers, and malformed values are
/// silently ignored — the Matlab reference reader has the same
/// permissive behavior and treats missing fields as zero. Fields that
/// don't appear in `text` retain their [`Default::default`] value.
///
/// The grammar recognizes two line shapes:
///
/// 1. `KEY = value` — the standard form. `KEY` matches case-insensitively
///    against the `SbeCalibration` field names (with the SBE aliases
///    `TCOR`/`PCOR` folded into `ctcor`/`cpcor`, and `SERIALNO` into
///    `serial_no`). `value` must parse as `f64` for numeric fields.
/// 2. `SERIAL NO. <sn>` — the non-standard form the `$DCAL` blob uses
///    for the serial number. Whatever follows the period is taken
///    verbatim (trimmed) as the serial number string.
pub fn parse_cal_text(text: &str) -> SbeCalibration {
    let mut cal = SbeCalibration::default();

    for raw_line in text.lines() {
        let line = raw_line.trim_end_matches('\r').trim();
        if line.is_empty() {
            continue;
        }

        // Non-`=` form: `SERIAL NO. <sn>`.
        let upper = line.to_ascii_uppercase();
        if let Some(rest) = upper.strip_prefix("SERIAL NO.") {
            // Grab the corresponding slice from the original (case-preserved)
            // line so the serial number retains any non-ASCII-safe chars.
            let start = line.len() - rest.len();
            cal.serial_no = line[start..].trim().to_string();
            continue;
        }

        // Standard `KEY = value` form.
        let Some(eq) = line.find('=') else { continue };
        let key = line[..eq].trim();
        let value_str = line[eq + 1..].trim();
        let key_lower = key.to_ascii_lowercase();

        // SERIALNO=<sn> — legacy form, no dot.
        if key_lower == "serialno" || key_lower == "serial no" || key_lower == "sn" {
            cal.serial_no = value_str.to_string();
            continue;
        }

        let Ok(value) = value_str.parse::<f64>() else {
            continue;
        };

        match key_lower.as_str() {
            "ta0" => cal.ta0 = value,
            "ta1" => cal.ta1 = value,
            "ta2" => cal.ta2 = value,
            "ta3" => cal.ta3 = value,
            "toffset" => cal.toffset = value,
            "g" | "cg" => cal.g = value,
            "h" | "ch" => cal.h = value,
            "i" | "ci" => cal.i = value,
            "j" | "cj" => cal.j = value,
            "ctcor" | "tcor" => cal.ctcor = value,
            "cpcor" | "pcor" => cal.cpcor = value,
            "cslope" | "slope" => cal.cslope = value,
            "pa0" => cal.pa0 = value,
            "pa1" => cal.pa1 = value,
            "pa2" => cal.pa2 = value,
            "ptca0" => cal.ptca0 = value,
            "ptca1" => cal.ptca1 = value,
            "ptca2" => cal.ptca2 = value,
            "ptcb0" => cal.ptcb0 = value,
            "ptcb1" => cal.ptcb1 = value,
            "ptcb2" => cal.ptcb2 = value,
            "ptempa0" => cal.ptempa0 = value,
            "ptempa1" => cal.ptempa1 = value,
            "ptempa2" => cal.ptempa2 = value,
            "poffset" => cal.poffset = value,
            _ => {}
        }
    }

    cal
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::BinaryFramer;

    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../../fctd_motive/FCTD25_12_05_095354.modraw");

    /// Pull the first `$DCAL` packet out of the FCTD fixture.
    ///
    /// `$DCAL` sits inside the ASCII text header region (at offset 3066
    /// in the fixture), so the framer has to scan from the start of the
    /// buffer — it doesn't know that the region in front of it is
    /// "header", it just byte-by-byte resyncs until it finds a valid
    /// marker.
    fn first_dcal_payload() -> Vec<u8> {
        for pkt in BinaryFramer::new(FCTD_FIXTURE) {
            if &pkt.marker == b"DCAL" {
                return pkt.payload.to_vec();
            }
        }
        panic!("no $DCAL in FCTD fixture");
    }

    /// Happy path: the real 763-byte $DCAL payload from the fixture
    /// decodes to the verified coefficients.
    #[test]
    fn parses_fctd_dcal_payload_bit_for_bit() {
        let payload = first_dcal_payload();
        assert_eq!(payload.len(), 763);
        let text = std::str::from_utf8(&payload).unwrap();
        let cal = parse_cal_text(text);

        assert_eq!(cal.serial_no, "0537");

        // Temperature.
        assert_eq!(cal.ta0, 7.906934e-04);
        assert_eq!(cal.ta1, 2.938320e-04);
        assert_eq!(cal.ta2, -3.317254e-06);
        assert_eq!(cal.ta3, 2.369378e-07);
        assert_eq!(cal.toffset, 0.0);

        // Conductivity.
        assert_eq!(cal.g, -1.005065e+00);
        assert_eq!(cal.h, 1.325720e-01);
        assert_eq!(cal.i, -9.989038e-05);
        assert_eq!(cal.j, 2.811205e-05);
        assert_eq!(cal.cpcor, -9.570000e-08);
        assert_eq!(cal.ctcor, 3.250000e-06);
        assert_eq!(cal.cslope, 1.0);

        // Pressure.
        assert_eq!(cal.pa0, -5.312621e-02);
        assert_eq!(cal.pa1, 8.981492e-03);
        assert_eq!(cal.pa2, 4.060338e-11);
        assert_eq!(cal.ptca0, 5.252602e+05);
        assert_eq!(cal.ptca1, -8.509373e+00);
        assert_eq!(cal.ptca2, 3.786065e-01);
        assert_eq!(cal.ptcb0, 1.027653e+02);
        assert_eq!(cal.ptcb1, 4.177845e-03);
        assert_eq!(cal.ptcb2, 0.0);
        assert_eq!(cal.ptempa0, -8.653358e+01);
        assert_eq!(cal.ptempa1, 4.111889e+01);
        assert_eq!(cal.ptempa2, 1.235626e+00);
        assert_eq!(cal.poffset, 0.0);
    }

    /// The binary-packet wrapper validates the marker and rejects a
    /// packet that claims a different type.
    #[test]
    fn decode_dcal_rejects_wrong_marker() {
        let payload = b"TA0 = 1.0\r\n";
        let pkt = Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: payload.as_slice(),
        };
        let err = decode_dcal(&pkt).unwrap_err();
        assert!(matches!(err, ModrawError::InvalidPayload { .. }));
    }

    /// The binary-packet wrapper happily decodes a well-formed `$DCAL`
    /// packet synthesized from a static payload.
    #[test]
    fn decode_dcal_accepts_matching_marker() {
        let payload = b"  SERIAL NO. 1234\r\n    TA0 = 1.5e-3\r\n";
        let pkt = Packet {
            marker: *b"DCAL",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload: payload.as_slice(),
        };
        let cal = decode_dcal(&pkt).unwrap();
        assert_eq!(cal.serial_no, "1234");
        assert_eq!(cal.ta0, 1.5e-3);
    }

    /// Malformed numeric values should be silently ignored (matching
    /// the Matlab reference behavior) rather than erroring out the
    /// whole parse.
    #[test]
    fn unparseable_values_default_to_zero() {
        let text = "TA0 = not-a-float\nTA1 = 1.0\n";
        let cal = parse_cal_text(text);
        assert_eq!(cal.ta0, 0.0);
        assert_eq!(cal.ta1, 1.0);
    }

    /// Unknown keys don't break parsing or pollute other fields.
    #[test]
    fn unknown_keys_are_ignored() {
        let text = "MYSTERY = 42\nTA0 = 1.0\n";
        let cal = parse_cal_text(text);
        assert_eq!(cal.ta0, 1.0);
    }

    /// Legacy `SERIALNO=...` form (no dot) must also work so the same
    /// parser can consume modsom-style inlined cals.
    #[test]
    fn legacy_serialno_equals_form_works() {
        let text = "SERIALNO=9999\nTA0=1.0\n";
        let cal = parse_cal_text(text);
        assert_eq!(cal.serial_no, "9999");
        assert_eq!(cal.ta0, 1.0);
    }
}
