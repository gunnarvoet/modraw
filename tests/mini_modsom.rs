//! Integration test against the mini modsom fixture (~8 KB).
//!
//! This test runs as part of `cargo test` (no `#[ignore]`).

use rust_modraw::{
    BinaryFramer, TimestampKind, decode_efe4, file_header::detect_and_parse, parse_som3,
};

const FIXTURE: &[u8] = include_bytes!("fixtures/modsom_mini.modraw");

#[test]
fn no_text_header() {
    let result = detect_and_parse(FIXTURE).unwrap();
    assert!(result.is_none(), "modsom files have no text header");
}

#[test]
fn som3_setup() {
    let mut meta = None;
    for pkt in BinaryFramer::new(FIXTURE) {
        if &pkt.marker == b"SOM3" {
            meta = Some(parse_som3(pkt.payload).expect("parse $SOM3"));
            break;
        }
    }
    let meta = meta.expect("must have $SOM3");
    assert_eq!(meta.n_channels, 7);
    assert_eq!(
        meta.channels,
        vec!["t1", "t2", "s1", "s2", "a1", "a2", "a3"]
    );
    assert_eq!(meta.recs_per_block, 80);
}

#[test]
fn efe4_block_count_and_records() {
    let meta = BinaryFramer::new(FIXTURE)
        .find(|p| &p.marker == b"SOM3")
        .map(|p| parse_som3(p.payload).unwrap())
        .unwrap();

    let mut block_count = 0usize;
    let mut total_records = 0usize;

    for pkt in BinaryFramer::new(FIXTURE) {
        if &pkt.marker == b"EFE4" {
            block_count += 1;
            let records =
                decode_efe4(&pkt, meta.n_channels, TimestampKind::Epoch, None).unwrap();
            assert_eq!(records.len(), 80);
            total_records += records.len();
        }
    }

    assert_eq!(block_count, 3, "EFE4 block count");
    assert_eq!(total_records, 3 * 80, "total EFE4 records");
}

#[test]
fn first_efe4_record_bit_for_bit() {
    let pkt = BinaryFramer::new(FIXTURE)
        .find(|p| &p.marker == b"EFE4")
        .unwrap();
    let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();
    assert_eq!(records[0].counts.len(), 7);
    assert_eq!(
        records[0].counts,
        vec![6_460_966, 6_560_427, 8_376_185, 8_378_508, 8_287_390, 9_376_025, 11_820_197]
    );
}

#[test]
fn timestamps_monotonic() {
    for pkt in BinaryFramer::new(FIXTURE) {
        if &pkt.marker == b"EFE4" {
            let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();
            for pair in records.windows(2) {
                assert!(
                    pair[1].time_s >= pair[0].time_s,
                    "non-monotonic: {} -> {}",
                    pair[0].time_s,
                    pair[1].time_s
                );
            }
        }
    }
}
