//! One-time utility to extract mini test fixtures from the full `.modraw` files.
//!
//! Usage:
//!   cargo run --example extract_fixtures
//!
//! Requires `raw/modsom_0.modraw` and `fctd_motive/FCTD25_12_05_095354.modraw`
//! to be present. Writes:
//!   tests/fixtures/modsom_mini.modraw   (~8 KB)
//!   tests/fixtures/fctd_mini.modraw     (~15 KB)

use rust_modraw::framer::{BinaryFramer, NmeaScanner, Packet, NmeaSentence, T_PREFIX_LEN};
use rust_modraw::file_header;
use std::collections::HashSet;
use std::fs;
use std::path::Path;

/// Extract the raw frame bytes for a binary packet, including T-prefix if present.
fn binary_frame_bytes<'a>(buf: &'a [u8], pkt: &Packet) -> &'a [u8] {
    let range = pkt.frame_range(buf);
    let start = if pkt.laptop_ts_cs.is_some() {
        range.start - T_PREFIX_LEN
    } else {
        range.start
    };
    &buf[start..range.end]
}

/// Extract the raw bytes for an NMEA sentence, including T-prefix if present.
fn nmea_bytes<'a>(buf: &'a [u8], s: &NmeaSentence) -> &'a [u8] {
    let start = if s.laptop_ts_cs.is_some() {
        s.range.start - T_PREFIX_LEN
    } else {
        s.range.start
    };
    &buf[start..s.range.end]
}

fn extract_modsom(src: &Path, dst: &Path) {
    let buf = fs::read(src).expect("read modsom fixture");

    let mut output = Vec::new();
    let mut som3_done = false;
    let mut efe_count = 0u32;

    for pkt in BinaryFramer::new(&buf) {
        match &pkt.marker {
            b"SOM3" if !som3_done => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                som3_done = true;
            }
            b"EFE4" if efe_count < 3 => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                efe_count += 1;
            }
            _ => {}
        }
        if som3_done && efe_count >= 3 {
            break;
        }
    }

    assert!(som3_done, "no $SOM3 found");
    assert_eq!(efe_count, 3, "fewer than 3 $EFE4 found");

    fs::write(dst, &output).expect("write modsom mini");
    println!("  {} ({} bytes)", dst.display(), output.len());
}

fn extract_fctd(src: &Path, dst: &Path) {
    let buf = fs::read(src).expect("read fctd fixture");

    let mut output = Vec::new();

    // Copy the ASCII text header (up to binary_start).
    let parsed = file_header::detect_and_parse(&buf)
        .expect("detect header")
        .expect("FCTD must have header");
    output.extend_from_slice(&buf[..parsed.binary_start]);

    // Binary packets to collect. Skip packets inside the header region
    // (e.g. $DCAL at offset 3066 is already included in the header bytes).
    let binary_start = parsed.binary_start;
    // Note: $DCAL lives inside the header region (offset ~3066) and is
    // already included in the header bytes copied above.
    let mut som3_done = false;
    let mut efe_count = 0u32;
    let mut sb49_count = 0u32;
    let mut ecop_done = false;

    for pkt in BinaryFramer::new(&buf) {
        let frame = pkt.frame_range(&buf);
        if frame.start < binary_start {
            continue;
        }
        match &pkt.marker {
            b"SOM3" if !som3_done => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                som3_done = true;
            }
            b"EFE4" if efe_count < 3 => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                efe_count += 1;
            }
            b"SB49" if sb49_count < 2 => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                sb49_count += 1;
            }
            _ if pkt.marker.starts_with(b"ECOP") && !ecop_done => {
                output.extend_from_slice(binary_frame_bytes(&buf, &pkt));
                ecop_done = true;
            }
            _ => {}
        }
    }

    // NMEA sentences: first of each type.
    let nmea_types: Vec<&[u8]> = vec![
        b"GPGGA", b"VNMAR", b"GPRMC", b"GPZDA", b"GPVTG", b"GPGLL",
    ];
    let mut seen = HashSet::new();
    for s in NmeaScanner::new(&buf) {
        if nmea_types.contains(&s.marker) && seen.insert(s.marker.to_vec()) {
            output.extend_from_slice(nmea_bytes(&buf, &s));
        }
        if seen.len() == nmea_types.len() {
            break;
        }
    }

    assert!(som3_done, "no $SOM3 found");
    assert_eq!(efe_count, 3, "fewer than 3 $EFE4 found");
    assert_eq!(sb49_count, 2, "fewer than 2 $SB49 found");
    assert!(ecop_done, "no $ECOP found");
    assert_eq!(seen.len(), nmea_types.len(), "missing NMEA types");

    fs::write(dst, &output).expect("write fctd mini");
    println!("  {} ({} bytes)", dst.display(), output.len());
}

fn main() {
    let fixtures_dir = Path::new("tests/fixtures");
    fs::create_dir_all(fixtures_dir).expect("create fixtures dir");

    println!("Extracting mini fixtures...");

    extract_modsom(
        Path::new("raw/modsom_0.modraw"),
        &fixtures_dir.join("modsom_mini.modraw"),
    );

    extract_fctd(
        Path::new("fctd_motive/FCTD25_12_05_095354.modraw"),
        &fixtures_dir.join("fctd_mini.modraw"),
    );

    println!("Done.");
}
