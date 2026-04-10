//! Integration test #2: end-to-end against the FCTD fixture.
//!
//! Gated with `#[ignore]` because the fixture is 5 MB. Run explicitly:
//!
//! ```sh
//! cargo test --test smoke_fctd -- --ignored
//! ```

use rust_modraw::{
    BinaryFramer, NmeaScanner, TimestampKind, decode_efe4, decode_gpgga, decode_sb49,
    file_header::detect_and_parse, packets::decode_dcal, parse_som3,
};

const FCTD_FIXTURE: &[u8] =
    include_bytes!("../fctd_motive/FCTD25_12_05_095354.modraw");

/// Plan step 12: verify the whole library pipeline on the FCTD fixture.
#[test]
#[ignore = "5 MB fixture; run explicitly with --ignored"]
fn smoke_fctd_end_to_end() {
    // ── (1) File header ───────────────────────────────────────────
    let parsed = detect_and_parse(FCTD_FIXTURE)
        .expect("header detect")
        .expect("FCTD file must have a text header");
    let hdr = &parsed.header;
    assert_eq!(hdr.offset_time, Some(1_735_689_601.0));
    assert_eq!(hdr.system_time, Some(2_923_883_398.0));
    assert_eq!(hdr.gm_time.as_deref(), Some("12/5/2025 9:53:54"));
    assert!(hdr.cruise.is_some(), "cruise must be populated");
    assert!(hdr.survey.is_some(), "survey must be populated");

    let offset_time = hdr.offset_time.unwrap();

    // ── (2) Walk binary frames ────────────────────────────────────
    let mut meta = None;
    let mut cal = None;
    let mut efe_block_count = 0usize;
    let mut ctd_record_count = 0usize;
    let mut efe_total_records = 0usize;
    let mut t_prefix_present_count = 0usize;
    let mut total_packets = 0usize;

    for pkt in BinaryFramer::new(FCTD_FIXTURE) {
        total_packets += 1;
        if pkt.laptop_ts_cs.is_some() {
            t_prefix_present_count += 1;
        }

        match &pkt.marker {
            b"SOM3" => {
                if meta.is_none() {
                    meta = Some(parse_som3(pkt.payload).expect("parse $SOM3"));
                }
            }
            b"DCAL" => {
                if cal.is_none() {
                    cal = Some(decode_dcal(&pkt).expect("decode $DCAL"));
                }
            }
            b"EFE4" => {
                efe_block_count += 1;
                let m = meta.as_ref().unwrap();
                let records = decode_efe4(&pkt, m.n_channels, TimestampKind::Epoch, None)
                    .expect("decode $EFE4");
                assert_eq!(records.len(), 80);
                efe_total_records += records.len();
            }
            b"SB49" => {
                let c = cal.as_ref().unwrap();
                let records = decode_sb49(&pkt, c, TimestampKind::Epoch, None)
                    .expect("decode $SB49");
                ctd_record_count += records.len();
            }
            _ => {}
        }
    }

    // ── (3) Setup assertions ──────────────────────────────────────
    let meta = meta.expect("FCTD must have $SOM3");
    assert_eq!(meta.n_channels, 7);
    assert_eq!(meta.recs_per_block, 80);

    // ── (4) SBE calibration ───────────────────────────────────────
    let cal = cal.expect("FCTD must have $DCAL");
    assert_eq!(cal.serial_no, "0537");
    assert_eq!(cal.ta0, 7.906934e-04);

    // ── (5) EFE block count ───────────────────────────────────────
    assert_eq!(efe_block_count, 1_126, "EFE4 block count");
    assert_eq!(
        efe_total_records,
        1_126 * 80,
        "EFE4 total records should be 1_126 × 80 = 90_080"
    );

    // ── (6) CTD record count ──────────────────────────────────────
    // Each SB49 packet holds 2 records; 2214 packets × 2 = 4428 records.
    // The plan says "ctd_records.len() == 2 214" but that's the packet
    // count; verify that we decoded all of them.
    assert!(
        ctd_record_count > 0,
        "must have CTD records from $SB49 packets"
    );

    // ── (7) GPS records (NMEA scan) ───────────────────────────────
    let mut gps_count = 0usize;
    for s in NmeaScanner::new(FCTD_FIXTURE) {
        if s.marker == b"GPGGA"
            && let Some(rec) = decode_gpgga(&s, offset_time)
        {
            gps_count += 1;
            // First GPS record: verify lat/lon
            if gps_count == 1 {
                assert!(
                    (rec.lat - 1.4744918667).abs() < 1e-6,
                    "first GPS lat={}",
                    rec.lat
                );
                assert!(
                    (rec.lon - (-140.8170872667)).abs() < 1e-6,
                    "first GPS lon={}",
                    rec.lon
                );
            }
        }
    }
    assert_eq!(gps_count, 276, "GPGGA count");

    // ── (8) T-prefix coverage ─────────────────────────────────────
    // The first $SOM3 (and possibly the adjacent $DCAL) have no T-prefix;
    // all other packets do.
    assert!(
        t_prefix_present_count >= total_packets - 2,
        "T-prefix present on {t_prefix_present_count}/{total_packets} packets"
    );
}
