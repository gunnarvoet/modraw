//! Binary frame parser for `.modraw` packets.
//!
//! Wire format (per `mod_som_read_epsi_files_v4.m` lines 94–128):
//!
//! ```text
//! $<MARKER>                  5 bytes  (one '$' + 4 ASCII chars)
//! <16 hex chars>             uint64 timestamp, ms since epoch (or uptime)
//! <8 hex chars>              uint32 payload length in bytes
//! *<2 hex chars>             header checksum (3 bytes incl. '*')
//! <payload>                  length bytes, binary or ASCII depending on marker
//! *<2 hex chars>\r\n         trailer checksum (5 bytes incl. '*' + CRLF)
//! ```
//!
//! Every binary marker in the EPSI + FCTD fixture scope is `$` followed by
//! exactly four ASCII alphanumeric bytes (`SOM3`, `DCAL`, `EFE4`, `SB49`,
//! `SB41`, `ECOP`, `ALT `, `ISAP`), so `Packet::marker` is a fixed `[u8; 4]`.
//!
//! On FCTD files every packet except the very first `$SOM3` is preceded by a
//! `T<10 ASCII digits>` laptop-clock prefix (SYSTEM_TIME in centiseconds). The
//! prefix is per-packet optional: even inside an FCTD file, the first `$SOM3`
//! that follows the ASCII text header's `\x00` terminator has none. The
//! framer therefore detects the prefix opportunistically and surfaces it as
//! [`Packet::laptop_ts_cs`] when found.
//!
//! Matlab v4 does not verify the header/trailer checksum bytes, and neither
//! do we — we merely require them to be ASCII hex digits so that a `$` byte
//! accidentally sitting inside a binary payload cannot be misread as a frame
//! header.

use crate::error::{ModrawError, Result};
use regex::bytes::Regex;
use std::ops::Range;
use std::sync::LazyLock;

/// Bytes from the leading `$` up to (but not including) the payload:
/// `$` + 4-char marker + 16-char timestamp + 8-char length + `*` + 2-char
/// header checksum.
pub const FRAME_HEADER_LEN: usize = 1 + 4 + 16 + 8 + 1 + 2; // 32

/// Bytes after the payload: `*` + 2-char trailer checksum + `\r\n`.
pub const FRAME_TRAILER_LEN: usize = 1 + 2 + 2; // 5

/// Total framing overhead per packet (header + trailer).
pub const FRAME_OVERHEAD: usize = FRAME_HEADER_LEN + FRAME_TRAILER_LEN; // 37

/// Length of the optional `T<10-digit>` laptop-timestamp prefix.
pub const T_PREFIX_LEN: usize = 1 + 10; // 'T' + 10 digits

/// A single binary-framed packet discovered by [`BinaryFramer`].
///
/// The `payload` slice borrows directly from the input buffer — the framer
/// never copies payload bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Four ASCII bytes following the leading `$`, e.g. `*b"EFE4"`.
    pub marker: [u8; 4],
    /// 16-hex-digit timestamp field from the frame header. Matlab v4 line 425
    /// classifies this as epoch-ms when median > 1e9, otherwise uptime-ms.
    pub timestamp_ms: u64,
    /// Optional laptop-clock reading (SYSTEM_TIME in centiseconds) from the
    /// `T<10-digit>` prefix that precedes most packets in FCTD-layout files.
    pub laptop_ts_cs: Option<u64>,
    /// The packet payload, borrowed from the input buffer.
    pub payload: &'a [u8],
}

/// Iterator over successfully-framed binary packets in a `.modraw` buffer.
///
/// On failure the framer advances one byte at a time looking for the next
/// `$` — matching Matlab's "just find the next marker" resync behaviour. The
/// scan position only advances forward past a successfully-decoded frame, so
/// a `$` byte that happens to live inside a binary payload cannot be mistaken
/// for the start of a new frame.
pub struct BinaryFramer<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> BinaryFramer<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    /// Byte offset of the next region the framer is allowed to scan. This
    /// only moves forward past fully-decoded frames.
    pub fn pos(&self) -> usize {
        self.pos
    }

    /// Try to frame a packet anchored at `dollar` (a `$` byte in `buf`).
    /// Returns the decoded [`Packet`] and the byte offset one past the frame
    /// trailer, or an error describing why the bytes did not frame cleanly.
    fn try_frame_at(&self, dollar: usize) -> Result<(Packet<'a>, usize)> {
        let buf = self.buf;
        if dollar + FRAME_HEADER_LEN > buf.len() {
            return Err(ModrawError::InvalidFrame(
                "buffer too short for header".into(),
            ));
        }

        // --- marker ---
        let marker_bytes = &buf[dollar + 1..dollar + 5];
        if !marker_bytes.iter().all(|b| b.is_ascii_alphanumeric()) {
            return Err(ModrawError::InvalidFrame(
                "marker not alphanumeric".into(),
            ));
        }
        let mut marker = [0u8; 4];
        marker.copy_from_slice(marker_bytes);

        // --- 16-hex timestamp ---
        let ts_start = dollar + 5;
        let ts_bytes = &buf[ts_start..ts_start + 16];
        if !ts_bytes.iter().all(|b| b.is_ascii_hexdigit()) {
            return Err(ModrawError::InvalidFrame("timestamp not hex".into()));
        }
        // SAFETY: ts_bytes is all ASCII hexdigits, so from_utf8_unchecked
        // would also be safe, but the performance difference is irrelevant.
        let ts_str = std::str::from_utf8(ts_bytes)
            .map_err(|_| ModrawError::InvalidFrame("timestamp utf8".into()))?;
        let timestamp_ms = u64::from_str_radix(ts_str, 16)
            .map_err(|_| ModrawError::InvalidFrame("timestamp parse".into()))?;

        // --- 8-hex payload length ---
        let len_start = ts_start + 16;
        let len_bytes = &buf[len_start..len_start + 8];
        if !len_bytes.iter().all(|b| b.is_ascii_hexdigit()) {
            return Err(ModrawError::InvalidFrame("length not hex".into()));
        }
        let len_str = std::str::from_utf8(len_bytes)
            .map_err(|_| ModrawError::InvalidFrame("length utf8".into()))?;
        let payload_len = u64::from_str_radix(len_str, 16)
            .map_err(|_| ModrawError::InvalidFrame("length parse".into()))?
            as usize;

        // --- header checksum: '*' + 2 hex ---
        let header_cs_star = len_start + 8;
        if buf[header_cs_star] != b'*' {
            return Err(ModrawError::InvalidFrame("missing header *".into()));
        }
        if !buf[header_cs_star + 1..header_cs_star + 3]
            .iter()
            .all(|b| b.is_ascii_hexdigit())
        {
            return Err(ModrawError::InvalidFrame(
                "header checksum not hex".into(),
            ));
        }

        // --- payload bounds + trailer '*' + 2 hex + \r\n ---
        let payload_start = dollar + FRAME_HEADER_LEN;
        let payload_end = payload_start
            .checked_add(payload_len)
            .ok_or_else(|| ModrawError::InvalidFrame("payload length overflow".into()))?;
        if payload_end + FRAME_TRAILER_LEN > buf.len() {
            return Err(ModrawError::InvalidFrame(
                "buffer too short for payload + trailer".into(),
            ));
        }
        if buf[payload_end] != b'*' {
            return Err(ModrawError::InvalidFrame("missing trailer *".into()));
        }
        if !buf[payload_end + 1..payload_end + 3]
            .iter()
            .all(|b| b.is_ascii_hexdigit())
        {
            return Err(ModrawError::InvalidFrame(
                "trailer checksum not hex".into(),
            ));
        }
        if &buf[payload_end + 3..payload_end + 5] != b"\r\n" {
            return Err(ModrawError::InvalidFrame("missing trailer CRLF".into()));
        }

        let frame_end = payload_end + FRAME_TRAILER_LEN;
        let laptop_ts_cs = self.detect_t_prefix(dollar);
        let packet = Packet {
            marker,
            timestamp_ms,
            laptop_ts_cs,
            payload: &buf[payload_start..payload_end],
        };
        Ok((packet, frame_end))
    }

    /// Look back from `dollar` for a `T<10-digit>` prefix. The prefix must
    /// lie entirely within `[self.pos .. dollar]` so that a `T` byte inside a
    /// previously-decoded binary payload cannot be mistaken for a prefix.
    fn detect_t_prefix(&self, dollar: usize) -> Option<u64> {
        if dollar < T_PREFIX_LEN {
            return None;
        }
        let prefix_start = dollar - T_PREFIX_LEN;
        if prefix_start < self.pos {
            return None;
        }
        let prefix = &self.buf[prefix_start..dollar];
        if prefix[0] != b'T' {
            return None;
        }
        if !prefix[1..].iter().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let s = std::str::from_utf8(&prefix[1..]).ok()?;
        s.parse::<u64>().ok()
    }
}

impl<'a> Packet<'a> {
    /// Byte range of the payload within its originating buffer. The frame
    /// itself (including header, T-prefix if any, and trailer) can be
    /// derived by extending this range outward using [`FRAME_HEADER_LEN`],
    /// [`FRAME_TRAILER_LEN`], and [`T_PREFIX_LEN`].
    pub fn payload_range(&self, buf: &[u8]) -> Range<usize> {
        let start = self.payload.as_ptr() as usize - buf.as_ptr() as usize;
        start..start + self.payload.len()
    }

    /// Byte range the frame occupies in `buf`: from the leading `$` through
    /// the trailing `\n`. Does **not** include a preceding `T<10-digit>`
    /// prefix even when [`Packet::laptop_ts_cs`] is `Some`.
    pub fn frame_range(&self, buf: &[u8]) -> Range<usize> {
        let p = self.payload_range(buf);
        p.start - FRAME_HEADER_LEN..p.end + FRAME_TRAILER_LEN
    }
}

impl<'a> Iterator for BinaryFramer<'a> {
    type Item = Packet<'a>;

    fn next(&mut self) -> Option<Packet<'a>> {
        let mut search_from = self.pos;
        while search_from < self.buf.len() {
            // Scan forward for the next '$' within the allowed region.
            let rel = self.buf[search_from..].iter().position(|&b| b == b'$')?;
            let dollar = search_from + rel;
            match self.try_frame_at(dollar) {
                Ok((packet, frame_end)) => {
                    self.pos = frame_end;
                    return Some(packet);
                }
                Err(_) => {
                    // Byte-by-byte resync: step past this '$' and keep
                    // looking. `self.pos` stays put, so detect_t_prefix still
                    // refuses to peek into earlier regions on the next
                    // successful frame.
                    search_from = dollar + 1;
                }
            }
        }
        None
    }
}

// --- NMEA scanner ---

/// A single NMEA-style ASCII sentence discovered by [`NmeaScanner`].
///
/// NMEA sentences in `.modraw` files follow the grammar
/// `$<MARKER>,<comma-separated fields>*<2 hex chars>\r\n`, which shares
/// nothing with the binary frame layout — NMEA has no 16-hex timestamp and
/// no 8-hex length, so it cannot be found by [`BinaryFramer`] and needs a
/// dedicated scanner.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NmeaSentence<'a> {
    /// Everything between `$` and the first `,`. NMEA talkers are typically
    /// 5 characters (`GPGGA`, `VNMAR`, `GPRMC`) but may vary.
    pub marker: &'a [u8],
    /// Raw field bytes from just after `<MARKER>,` up to (but not including)
    /// the `*` before the checksum.
    pub fields: &'a [u8],
    /// Optional `T<10-digit>` laptop-clock prefix.
    pub laptop_ts_cs: Option<u64>,
    /// Byte range the sentence (not including a T-prefix) occupies in the
    /// source buffer, from the leading `$` through the trailing `\n`.
    pub range: Range<usize>,
}

static NMEA_RE: LazyLock<Regex> = LazyLock::new(|| {
    // `$MARKER,...*XX\r\n` — marker is ASCII uppercase/digits, fields
    // contain anything except `*`, `\r`, `\n`, and `$` (so a stray `$` can't
    // be swallowed into a field and hide the start of the next sentence).
    Regex::new(r"\$([A-Z][A-Z0-9]{3,5}),([^*\r\n$]*)\*([0-9A-Fa-f]{2})\r\n").unwrap()
});

/// Regex-based scanner that yields every NMEA sentence in `buf`.
///
/// The scanner walks the whole buffer; callers that want to exclude
/// sentences whose start lies inside a binary-framed payload should filter
/// the iterator against the list of frame ranges collected from
/// [`BinaryFramer`].
pub struct NmeaScanner<'a> {
    buf: &'a [u8],
    iter: regex::bytes::CaptureMatches<'static, 'a>,
}

impl<'a> NmeaScanner<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self {
            buf,
            iter: NMEA_RE.captures_iter(buf),
        }
    }
}

impl<'a> Iterator for NmeaScanner<'a> {
    type Item = NmeaSentence<'a>;

    fn next(&mut self) -> Option<NmeaSentence<'a>> {
        let caps = self.iter.next()?;
        let whole = caps.get(0).unwrap();
        let marker = caps.get(1).unwrap().as_bytes();
        let fields = caps.get(2).unwrap().as_bytes();
        let range = whole.start()..whole.end();

        // Look back 11 bytes for a `T<10-digit>` prefix.
        let laptop_ts_cs = if range.start >= T_PREFIX_LEN {
            let prefix = &self.buf[range.start - T_PREFIX_LEN..range.start];
            if prefix[0] == b'T' && prefix[1..].iter().all(|b| b.is_ascii_digit()) {
                std::str::from_utf8(&prefix[1..])
                    .ok()
                    .and_then(|s| s.parse::<u64>().ok())
            } else {
                None
            }
        } else {
            None
        };

        Some(NmeaSentence {
            marker,
            fields,
            laptop_ts_cs,
            range,
        })
    }
}

// --- Marker census ---

/// Histogram of every marker encountered in `buf`, combining binary-framed
/// packets and NMEA sentences. Binary markers are keyed as `$XXXX` (five
/// bytes: `$` + four ASCII chars); NMEA markers are keyed as `$` + the
/// variable-length marker.
///
/// The NMEA scanner runs over the entire buffer, including bytes that
/// belong to binary-frame payloads. This is intentional: on FCTD files the
/// `$VNAV` binary frame is a container whose payload holds ten `$VNMAR`
/// NMEA sentences per frame, and those would otherwise be invisible to the
/// census. The NMEA regex is specific enough (`$<MARKER>,<fields>*<hex>\r\n`)
/// that accidental matches inside pure-binary payloads (`$EFE4`, `$ECOP`)
/// are vanishingly rare; the test against both fixtures confirms the
/// histogram matches the plan exactly.
pub fn marker_census(buf: &[u8]) -> Vec<(Vec<u8>, usize)> {
    use std::collections::BTreeMap;

    let mut counts: BTreeMap<Vec<u8>, usize> = BTreeMap::new();

    for packet in BinaryFramer::new(buf) {
        let mut key = Vec::with_capacity(5);
        key.push(b'$');
        key.extend_from_slice(&packet.marker);
        *counts.entry(key).or_insert(0) += 1;
    }

    for sentence in NmeaScanner::new(buf) {
        let mut key = Vec::with_capacity(1 + sentence.marker.len());
        key.push(b'$');
        key.extend_from_slice(sentence.marker);
        *counts.entry(key).or_insert(0) += 1;
    }

    let mut out: Vec<(Vec<u8>, usize)> = counts.into_iter().collect();
    out.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    /// Build a minimal valid binary frame around `payload` with the given
    /// 4-byte `marker` and `timestamp_ms`. Checksums are filled with dummy
    /// `*00`; the framer never verifies them, only their shape.
    fn synth_frame(marker: [u8; 4], timestamp_ms: u64, payload: &[u8]) -> Vec<u8> {
        let mut v = Vec::with_capacity(FRAME_OVERHEAD + payload.len());
        v.push(b'$');
        v.extend_from_slice(&marker);
        v.extend_from_slice(format!("{:016x}", timestamp_ms).as_bytes());
        v.extend_from_slice(format!("{:08x}", payload.len()).as_bytes());
        v.extend_from_slice(b"*00");
        v.extend_from_slice(payload);
        v.extend_from_slice(b"*00\r\n");
        v
    }

    /// `T<10-digit>` prefix.
    fn t_prefix(cs: u64) -> Vec<u8> {
        format!("T{:010}", cs).into_bytes()
    }

    #[test]
    fn frames_first_efe4_in_modsom0() {
        // First $EFE4 in raw/modsom_0.modraw starts at offset 933.
        // Frame length = 5 + 16 + 8 + 3 + 2320 + 5 = 2357 bytes.
        let file = fs::read("raw/modsom_0.modraw").expect("modsom_0.modraw fixture");
        let slice = &file[933..933 + 2357];
        let mut framer = BinaryFramer::new(slice);
        let p = framer.next().expect("framed first $EFE4");
        assert_eq!(&p.marker, b"EFE4");
        assert_eq!(p.timestamp_ms, 0x0000_0191_39dc_2d7a);
        assert_eq!(p.laptop_ts_cs, None);
        assert_eq!(p.payload.len(), 2320);
        assert!(framer.next().is_none());
    }

    #[test]
    fn frames_first_sb49_in_fctd_with_t_prefix() {
        // First $SB49 in fctd_motive/FCTD25_12_05_095354.modraw starts at
        // offset 5197 and is preceded by an 11-byte `T<10-digit>` prefix.
        // Frame length = 32 + 80 + 5 = 117; T prefix + frame = 128.
        let file = fs::read("fctd_motive/FCTD25_12_05_095354.modraw")
            .expect("FCTD fixture");
        // Start 11 bytes earlier so the framer can see the T prefix.
        let slice = &file[5197 - T_PREFIX_LEN..5197 + 117];
        let mut framer = BinaryFramer::new(slice);
        let p = framer.next().expect("framed first $SB49");
        assert_eq!(&p.marker, b"SB49");
        // Timestamp from xxd at 5202: `0000019aedeeb225`.
        assert_eq!(p.timestamp_ms, 0x0000_019a_edee_b225);
        assert!(p.laptop_ts_cs.is_some(), "expected T prefix");
        assert_eq!(p.payload.len(), 80);
        assert!(framer.next().is_none());
    }

    #[test]
    fn frames_first_som3_in_fctd_without_t_prefix() {
        // First $SOM3 in FCTD file follows the ASCII text header's `\x00`
        // terminator directly — no T prefix, even though every subsequent
        // packet in the file has one.
        let file = fs::read("fctd_motive/FCTD25_12_05_095354.modraw")
            .expect("FCTD fixture");
        // Frame length = 32 + 872 + 5 = 909.
        // Include 16 bytes of preceding ASCII header so the framer has room
        // to look back and correctly reject a spurious T prefix match.
        let start = 3952 - 16;
        let slice = &file[start..3952 + 909];
        let mut framer = BinaryFramer::new(slice);
        let p = framer.next().expect("framed first $SOM3");
        assert_eq!(&p.marker, b"SOM3");
        assert_eq!(
            p.laptop_ts_cs, None,
            "first $SOM3 on FCTD files has no T prefix"
        );
        assert_eq!(p.payload.len(), 872);
        assert!(framer.next().is_none());
    }

    #[test]
    fn truncated_trailing_frame_is_skipped() {
        // Valid frame followed by a partial frame (truncated before trailer).
        let frame = synth_frame(*b"AAAA", 0x1234, b"hello");
        let mut truncated = synth_frame(*b"BBBB", 0x5678, b"world");
        truncated.truncate(truncated.len() - 3); // cut into the trailer
        let mut buf = Vec::new();
        buf.extend_from_slice(&frame);
        buf.extend_from_slice(&truncated);

        let mut framer = BinaryFramer::new(&buf);
        let p = framer.next().expect("first frame parses");
        assert_eq!(&p.marker, b"AAAA");
        assert_eq!(p.payload, b"hello");
        assert!(
            framer.next().is_none(),
            "truncated second frame must not yield a packet"
        );
    }

    #[test]
    fn embedded_frame_in_payload_is_not_decoded() {
        // Build a payload that is itself a syntactically valid frame. If the
        // framer ever re-scanned the previous frame's payload bytes, it
        // would find this inner frame and yield it. It must not.
        let inner = synth_frame(*b"EVIL", 0x9999, b"should not be yielded");
        let frame1 = synth_frame(*b"AAAA", 0x1111, &inner);
        let frame2 = synth_frame(*b"BBBB", 0x2222, b"clean");
        let mut buf = Vec::new();
        buf.extend_from_slice(&frame1);
        buf.extend_from_slice(&frame2);

        let framer = BinaryFramer::new(&buf);
        let markers: Vec<[u8; 4]> = framer.map(|p| p.marker).collect();
        assert_eq!(markers, vec![*b"AAAA", *b"BBBB"]);
    }

    #[test]
    fn t_prefix_is_consumed_on_synthetic_frame() {
        // T prefix directly followed by a valid frame.
        let mut buf = Vec::new();
        buf.extend_from_slice(&t_prefix(2_923_883_397));
        buf.extend_from_slice(&synth_frame(*b"CCCC", 0x3333, b"payload"));
        let mut framer = BinaryFramer::new(&buf);
        let p = framer.next().expect("framed packet");
        assert_eq!(&p.marker, b"CCCC");
        assert_eq!(p.laptop_ts_cs, Some(2_923_883_397));
    }

    #[test]
    fn nmea_scanner_finds_gpgga_with_t_prefix() {
        let sentence = b"T2923883397$GPGGA,095354.00,3249.12345,N,11714.56789,W,1,08,1.0,10.0,M,-33.0,M,,*47\r\n";
        let scanner = NmeaScanner::new(sentence);
        let collected: Vec<_> = scanner.collect();
        assert_eq!(collected.len(), 1);
        let s = &collected[0];
        assert_eq!(s.marker, b"GPGGA");
        assert_eq!(s.laptop_ts_cs, Some(2_923_883_397));
    }

    #[test]
    fn marker_census_modsom0_matches_plan_histogram() {
        // Plan specifies exactly {$SOM3: 1, $EFE4: 14640} for modsom_0.
        let file = fs::read("raw/modsom_0.modraw").expect("modsom_0 fixture");
        let hist = marker_census(&file);
        let map: std::collections::HashMap<String, usize> = hist
            .into_iter()
            .map(|(k, v)| (String::from_utf8_lossy(&k).into_owned(), v))
            .collect();
        assert_eq!(map.get("$SOM3").copied(), Some(1));
        assert_eq!(map.get("$EFE4").copied(), Some(14_640));
        // Nothing else should appear.
        let extras: Vec<_> = map
            .keys()
            .filter(|k| k.as_str() != "$SOM3" && k.as_str() != "$EFE4")
            .collect();
        assert!(extras.is_empty(), "unexpected markers: {:?}", extras);
    }

    #[test]
    fn marker_census_fctd_matches_plan_histogram() {
        let file = fs::read("fctd_motive/FCTD25_12_05_095354.modraw")
            .expect("FCTD fixture");
        let hist = marker_census(&file);
        let map: std::collections::HashMap<String, usize> = hist
            .into_iter()
            .map(|(k, v)| (String::from_utf8_lossy(&k).into_owned(), v))
            .collect();
        // Binary-framed packets
        assert_eq!(map.get("$SOM3").copied(), Some(1));
        assert_eq!(map.get("$DCAL").copied(), Some(1));
        assert_eq!(map.get("$EFE4").copied(), Some(1_126));
        assert_eq!(map.get("$SB49").copied(), Some(2_214));
        assert_eq!(map.get("$ECOP").copied(), Some(8_277));
        // $VNAV is a binary-framed container holding ten $VNMAR NMEA
        // sentences per packet. The plan's histogram printed it as
        // "$VNAV0 1 107" because that tool grouped by the first five
        // characters after `$` and the timestamp field starts with `0`;
        // the actual on-wire marker is the 4-byte `VNAV`.
        assert_eq!(map.get("$VNAV").copied(), Some(1_107));
        // NMEA sentences
        assert_eq!(map.get("$VNMAR").copied(), Some(11_070));
        assert_eq!(map.get("$GPGGA").copied(), Some(276));
        // $GPRMC/$GPZDA/$GPVTG/$GPGLL ≈ 277 each (plan "≈")
        for m in ["$GPRMC", "$GPZDA", "$GPVTG", "$GPGLL"] {
            let c = map.get(m).copied().unwrap_or(0);
            assert!(
                (275..=279).contains(&c),
                "{m} count {c} outside expected range"
            );
        }
    }

    #[test]
    fn t_prefix_rejected_if_wrong_shape() {
        // Looks almost like a T prefix but has a non-digit, so it must not
        // be claimed.
        let mut buf = Vec::new();
        buf.extend_from_slice(b"Tabcdefghij"); // T followed by 10 letters
        buf.extend_from_slice(&synth_frame(*b"DDDD", 0x4444, b"x"));
        let mut framer = BinaryFramer::new(&buf);
        let p = framer.next().expect("frame still parses");
        assert_eq!(&p.marker, b"DDDD");
        assert_eq!(p.laptop_ts_cs, None);
    }
}
