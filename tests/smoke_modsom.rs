//! Integration test #1: end-to-end against `raw/modsom_0.modraw`.
//!
//! Gated with `#[ignore]` because the fixture is 34 MB — out of the
//! normal `cargo test` path. Run explicitly with:
//!
//! ```sh
//! cargo test --test smoke_modsom -- --ignored
//! ```

use rust_modraw::{
    BinaryFramer, FileHeader, MetaData, TimestampKind, decode_efe4, file_header::detect_and_parse,
    parse_som3,
};

const MODSOM_FIXTURE: &[u8] = include_bytes!("../raw/modsom_0.modraw");

/// Plan step 9: verify the whole library pipeline on the reference
/// modsom fixture.
#[test]
#[ignore = "34 MB fixture; run explicitly with --ignored"]
fn smoke_modsom_end_to_end() {
    // (1) File-header detection: modsom files start directly at
    // `$SOM3`, so there is no ASCII text header.
    let header: Option<FileHeader> = detect_and_parse(MODSOM_FIXTURE)
        .expect("header detect")
        .map(|p| p.header);
    assert!(header.is_none(), "modsom_0 should have no text header");

    // (2) Walk the binary frame stream and collect the first `$SOM3`
    // plus every `$EFE4` payload for later decoding.
    let mut meta: Option<MetaData> = None;
    let mut efe_packets: Vec<(usize, usize)> = Vec::new(); // (payload start, payload end) in the global buffer
    let mut efe_block_count = 0usize;

    for pkt in BinaryFramer::new(MODSOM_FIXTURE) {
        match &pkt.marker {
            b"SOM3" => {
                if meta.is_none() {
                    meta = Some(parse_som3(pkt.payload).expect("parse $SOM3"));
                }
            }
            b"EFE4" => {
                efe_block_count += 1;
                let start = pkt.payload.as_ptr() as usize
                    - MODSOM_FIXTURE.as_ptr() as usize;
                efe_packets.push((start, start + pkt.payload.len()));
            }
            _ => {}
        }
    }

    // (3) Setup assertions.
    let meta = meta.expect("modsom_0 must carry a $SOM3 setup packet");
    assert_eq!(meta.n_channels, 7);
    assert_eq!(
        meta.channels,
        vec!["t1", "t2", "s1", "s2", "a1", "a2", "a3"]
    );
    assert_eq!(meta.recs_per_block, 80);

    // (4) Block count — verified by full-file scan.
    assert_eq!(efe_block_count, 14_640, "EFE4 block count");

    // (5) Decode every block and check the total record count.
    let mut total_records: usize = 0;
    for &(s, e) in &efe_packets {
        let payload = &MODSOM_FIXTURE[s..e];
        let pkt = rust_modraw::Packet {
            marker: *b"EFE4",
            timestamp_ms: 0,
            laptop_ts_cs: None,
            payload,
        };
        let records = decode_efe4(&pkt, meta.n_channels, TimestampKind::Epoch, None)
            .expect("decode $EFE4 block");
        assert_eq!(records.len(), 80);

        // Within-block monotonicity. Per Matlab v4 line 298 the
        // sample frequency is 320 Hz for n_channels > 3, so deltas
        // should cluster around `1/320 s ≈ 0.003125 s`. Individual
        // deltas vary by ±1 ms because the firmware timestamps
        // records in whole milliseconds, so we only assert
        // monotonicity + a loose upper bound on the delta.
        for pair in records.windows(2) {
            let delta = pair[1].time_s - pair[0].time_s;
            assert!(
                delta >= 0.0,
                "non-monotonic timestamps: {} -> {}",
                pair[0].time_s,
                pair[1].time_s
            );
            assert!(
                delta < 0.010,
                "per-record delta {delta} is unreasonably large (expected ≈ 1/320 s)"
            );
        }
        total_records += records.len();
    }
    assert_eq!(
        total_records,
        14_640 * 80,
        "efe_records.len() should be 14_640 * 80 = 1_171_200"
    );
}
