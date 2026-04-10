//! FCTD-style ASCII text header parser.
//!
//! Some `.modraw` fixtures begin with a plain-ASCII metadata block before
//! the first binary packet. On `raw/modsom_*.modraw` this header is absent
//! and the file starts directly at `$SOM3`; on `fctd_motive/FCTD*.modraw`
//! the header is the primary source of file-level metadata
//! (`OFFSET_TIME`, `SYSTEM_TIME`, `GM_TIME`, cruise / vessel / survey
//! names) and is bounded by
//!
//! ```text
//! ****START_FCTD_HEADER_START_RUN*****
//! …
//! *****END_FCTD_HEADER_START_RUN*****
//! \n\x00
//! ```
//!
//! The `\n\x00` pair terminates the text region; the first binary packet
//! begins immediately after.
//!
//! Matlab reference: `mod_som_read_epsi_files_v4.m` lines 2200–2242
//! (`parse_header_for_Meta_Data`) for the field grammar, and line 2276
//! (`strfind(str,'END_FCTD_HEADER_START_RUN')`) for the end-of-header
//! detection.

use crate::error::{ModrawError, Result};

/// The marker that opens the FCTD text header.
pub const HEADER_START_MARKER: &[u8] = b"****START_FCTD_HEADER_START_RUN*****";
/// The marker that closes the FCTD text header. Followed by `\n` and
/// (optionally) `\x00`, then the first binary packet.
pub const HEADER_END_MARKER: &[u8] = b"*****END_FCTD_HEADER_START_RUN*****";

/// Parsed view of the ASCII text header.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct FileHeader {
    /// `OFFSET_TIME = ...` — POSIX seconds from `1970-01-01T00:00:00Z` to
    /// the start of the current year (per the Matlab reference comment,
    /// lines 2202–2215 of the v4 reader).
    pub offset_time: Option<f64>,
    /// `SYSTEM_TIME = ...` — hundredths of a second since the start of the
    /// current year.
    pub system_time: Option<f64>,
    /// `GM_TIME = '...'` — human-readable start timestamp.
    pub gm_time: Option<String>,
    /// `CTD.cruise='...'`
    pub cruise: Option<String>,
    /// `CTD.vehicle='...'` — the FCTD / EPSI vehicle identifier.
    pub vessel: Option<String>,
    /// `CTD.survey='...'`
    pub survey: Option<String>,
    /// Entire header text, including the trailing `\n`. Kept verbatim so it
    /// can be forwarded to netCDF as a file-level attribute.
    pub raw: String,
}

/// Result of detecting and parsing a text header.
#[derive(Debug, Clone, PartialEq)]
pub struct ParsedHeader {
    pub header: FileHeader,
    /// Byte offset at which the binary region begins (i.e., the first `$`
    /// of the first binary packet). This is the header length including
    /// the trailing `\n` and the `\x00` separator when present.
    pub binary_start: usize,
}

/// Detect and parse an FCTD-style text header at the front of `buf`.
///
/// Returns `Ok(None)` when `buf` does not begin with a text header
/// (modsom-style files, which start directly with `$SOM3`). Returns
/// `Ok(Some(_))` when a complete header is found and parsed. Returns
/// `Err(InvalidFileHeader(_))` if the header is partially present but
/// malformed — e.g., `END_FCTD_HEADER_START_RUN` appears without a
/// preceding `START` marker, or the expected trailing `\n` is missing.
pub fn detect_and_parse(buf: &[u8]) -> Result<Option<ParsedHeader>> {
    // Fast path: modsom-style files start directly with `$`.
    if buf.first() == Some(&b'$') {
        return Ok(None);
    }

    // Locate the END marker. Bound the scan to keep pathological inputs
    // from paying the cost of a full-buffer window walk; real FCTD headers
    // are a few kilobytes at most.
    let scan_limit = buf.len().min(MAX_HEADER_SCAN);
    let Some(end_pos) = find_subslice(&buf[..scan_limit], HEADER_END_MARKER) else {
        // No text header — caller should treat the buffer as all-binary.
        return Ok(None);
    };

    // The END marker must be preceded somewhere by the START marker.
    if find_subslice(&buf[..end_pos], HEADER_START_MARKER).is_none() {
        return Err(ModrawError::InvalidFileHeader(
            "found END_FCTD_HEADER_START_RUN without a matching START marker".to_string(),
        ));
    }

    // Expect `\n` immediately after the END marker. The `\x00` separator
    // is optional: real FCTD files carry it, but tests that feed in just
    // the ASCII region (without the binary-side separator) should still
    // parse cleanly.
    let after_end = end_pos + HEADER_END_MARKER.len();
    if buf.get(after_end) != Some(&b'\n') {
        return Err(ModrawError::InvalidFileHeader(format!(
            "expected '\\n' after END_FCTD_HEADER_START_RUN at offset {after_end}"
        )));
    }
    let nl_pos = after_end;
    let binary_start = if buf.get(nl_pos + 1) == Some(&b'\0') {
        nl_pos + 2
    } else {
        nl_pos + 1
    };

    // Raw text region is [0..=nl_pos] — includes the trailing newline,
    // excludes the `\x00` separator.
    let raw_bytes = &buf[..=nl_pos];
    let raw = String::from_utf8_lossy(raw_bytes).into_owned();
    let header = parse_fields(&raw);

    Ok(Some(ParsedHeader { header, binary_start }))
}

/// Upper bound for the END-marker search. Real FCTD headers are well
/// under 100 KB; the cap just guards against pathological inputs.
const MAX_HEADER_SCAN: usize = 128 * 1024;

fn parse_fields(raw: &str) -> FileHeader {
    let mut header = FileHeader {
        raw: raw.to_string(),
        ..FileHeader::default()
    };

    for line in raw.lines() {
        // Tolerate stray `\r` from CRLF-tainted calibration blobs.
        let line = line.trim_end_matches('\r').trim();
        // Matlab-style comments.
        if line.is_empty() || line.starts_with('%') {
            continue;
        }
        // Structural markers from the header frame.
        if line.starts_with("****") {
            continue;
        }

        let Some(eq) = line.find('=') else { continue };
        let key = line[..eq].trim();
        let value = line[eq + 1..].trim();

        match key {
            "OFFSET_TIME" => header.offset_time = value.parse::<f64>().ok(),
            "SYSTEM_TIME" => header.system_time = value.parse::<f64>().ok(),
            "GM_TIME" => header.gm_time = Some(strip_quotes(value).to_string()),
            "CTD.cruise" => header.cruise = Some(strip_quotes(value).to_string()),
            "CTD.vehicle" => header.vessel = Some(strip_quotes(value).to_string()),
            "CTD.survey" => header.survey = Some(strip_quotes(value).to_string()),
            _ => {}
        }
    }

    header
}

/// Strip a single pair of surrounding single quotes, the convention the
/// FCTD setup file uses for string values (`CTD.cruise='MOTIVE'`).
fn strip_quotes(value: &str) -> &str {
    value
        .strip_prefix('\'')
        .and_then(|v| v.strip_suffix('\''))
        .unwrap_or(value)
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || haystack.len() < needle.len() {
        return None;
    }
    haystack.windows(needle.len()).position(|w| w == needle)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MODSOM_FIXTURE: &[u8] = include_bytes!("../tests/fixtures/modsom_mini.modraw");
    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../tests/fixtures/fctd_mini.modraw");

    /// modsom files start directly at `$SOM3` — the detector must report
    /// "no text header" without error.
    #[test]
    fn modsom_fixture_has_no_text_header() {
        let result = detect_and_parse(MODSOM_FIXTURE).unwrap();
        assert!(
            result.is_none(),
            "modsom_0.modraw should not be detected as having a text header"
        );
    }

    /// Synthetic modsom-shaped buffer: first byte is `$`, so the fast path
    /// should short-circuit and return `None`.
    #[test]
    fn dollar_first_byte_short_circuits() {
        let buf = b"$SOM3000000000000000000000000368*XX";
        assert!(detect_and_parse(buf).unwrap().is_none());
    }

    /// Happy path against the real FCTD header. Verifies both the parsed
    /// field values and the `binary_start` offset (which must point at the
    /// first `$` of `$SOM3`).
    #[test]
    fn fctd_fixture_header_parses_fields_and_offset() {
        let parsed = detect_and_parse(FCTD_FIXTURE)
            .expect("header detect")
            .expect("header present");

        // `$SOM3` begins at byte 3952 in the FCTD fixture; header region
        // including the `\n\x00` separator is exactly that many bytes.
        assert_eq!(parsed.binary_start, 3952);
        assert_eq!(&FCTD_FIXTURE[parsed.binary_start..parsed.binary_start + 5], b"$SOM3");

        let h = &parsed.header;
        assert_eq!(h.offset_time, Some(1_735_689_601.0));
        assert_eq!(h.system_time, Some(2_923_883_398.0));
        assert_eq!(h.gm_time.as_deref(), Some("12/5/2025 9:53:54"));
        assert_eq!(h.cruise.as_deref(), Some("MOTIVE"));
        assert_eq!(h.vessel.as_deref(), Some("FCTD1"));
        assert_eq!(h.survey.as_deref(), Some("25_1205_d07_FCTD1_FrontStation"));
        // `raw` should contain the opening and closing markers verbatim.
        assert!(h.raw.contains("****START_FCTD_HEADER_START_RUN*****"));
        assert!(h.raw.contains("*****END_FCTD_HEADER_START_RUN*****"));
    }

    /// Parsing the real header without its `\x00` separator (i.e., just
    /// the 3951 bytes of ASCII text ending at `\n`) should still yield the
    /// same parsed fields; `binary_start` advances only past the `\n`.
    #[test]
    fn fctd_header_without_null_separator_still_parses() {
        // 3951 bytes = the text region up to and including the final `\n`.
        let text_only = &FCTD_FIXTURE[..3951];
        let parsed = detect_and_parse(text_only)
            .expect("header detect")
            .expect("header present");
        assert_eq!(parsed.binary_start, 3951);
        assert_eq!(parsed.header.cruise.as_deref(), Some("MOTIVE"));
    }

    /// A buffer that contains the END marker but not the START marker
    /// should be rejected — this would indicate a corrupt or mis-sliced
    /// file, not a modsom-style layout.
    #[test]
    fn end_marker_without_start_marker_is_error() {
        let buf = b"garbage\n*****END_FCTD_HEADER_START_RUN*****\n\0rest";
        let err = detect_and_parse(buf).unwrap_err();
        assert!(
            matches!(err, ModrawError::InvalidFileHeader(_)),
            "expected InvalidFileHeader, got {err:?}"
        );
    }

    /// Comment lines (`%`) and structural marker lines (`****`) must not
    /// corrupt the parsed fields even when they sit adjacent to real
    /// `KEY = value` entries.
    #[test]
    fn comments_and_markers_are_ignored() {
        let buf: Vec<u8> = concat!(
            "header_file_size_inbytes =  42\n",
            "****START_FCTD_HEADER_START_RUN*****\n",
            "%OFFSET_TIME: bogus comment that should not match\n",
            "OFFSET_TIME = 1000000000\n",
            "% a stray comment\n",
            "CTD.cruise='TEST_CRUISE'\n",
            "*****END_FCTD_HEADER_START_RUN*****\n\0",
        )
        .bytes()
        .collect();

        let parsed = detect_and_parse(&buf).unwrap().unwrap();
        assert_eq!(parsed.header.offset_time, Some(1_000_000_000.0));
        assert_eq!(parsed.header.cruise.as_deref(), Some("TEST_CRUISE"));
        // No SYSTEM_TIME in this synthetic input — must stay None, not
        // get polluted by the `%OFFSET_TIME:` comment line.
        assert_eq!(parsed.header.system_time, None);
    }
}
