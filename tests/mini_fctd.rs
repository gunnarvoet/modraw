//! Integration test against the mini FCTD fixture (~13 KB).
//!
//! This test runs as part of `cargo test` (no `#[ignore]`).

use rust_modraw::{
    BinaryFramer, NmeaScanner, TimestampKind, decode_efe4, decode_gpgga, decode_gpgll,
    decode_gprmc, decode_gpvtg, decode_gpzda, decode_sb49, decode_vnmar,
    file_header::detect_and_parse, packets::decode_dcal, packets::decode_ecop, parse_som3,
};

const FIXTURE: &[u8] = include_bytes!("fixtures/fctd_mini.modraw");

#[test]
fn header_fields() {
    let parsed = detect_and_parse(FIXTURE)
        .expect("header detect")
        .expect("FCTD must have header");
    let h = &parsed.header;
    assert_eq!(h.offset_time, Some(1_735_689_601.0));
    assert_eq!(h.system_time, Some(2_923_883_398.0));
    assert_eq!(h.gm_time.as_deref(), Some("12/5/2025 9:53:54"));
    assert_eq!(h.cruise.as_deref(), Some("MOTIVE"));
    assert_eq!(
        h.survey.as_deref(),
        Some("25_1205_d07_FCTD1_FrontStation")
    );
}

#[test]
fn som3_setup() {
    let parsed = detect_and_parse(FIXTURE).unwrap().unwrap();
    let meta = BinaryFramer::new(FIXTURE)
        .find(|p| &p.marker == b"SOM3" && p.frame_range(FIXTURE).start >= parsed.binary_start)
        .map(|p| parse_som3(p.payload).unwrap())
        .unwrap();
    assert_eq!(meta.n_channels, 7);
    assert_eq!(meta.recs_per_block, 80);
}

#[test]
fn dcal_calibration() {
    let cal = BinaryFramer::new(FIXTURE)
        .find(|p| &p.marker == b"DCAL")
        .map(|p| decode_dcal(&p).unwrap())
        .unwrap();
    assert_eq!(cal.serial_no, "0537");
    assert_eq!(cal.ta0, 7.906934e-04);
}

#[test]
fn efe4_blocks() {
    let mut count = 0usize;
    let mut total = 0usize;
    for pkt in BinaryFramer::new(FIXTURE) {
        if &pkt.marker == b"EFE4" {
            count += 1;
            let records = decode_efe4(&pkt, 7, TimestampKind::Epoch, None).unwrap();
            assert_eq!(records.len(), 80);
            total += records.len();
        }
    }
    assert_eq!(count, 3, "EFE4 block count");
    assert_eq!(total, 3 * 80, "total EFE4 records");
}

#[test]
fn sb49_ctd_records() {
    let cal = BinaryFramer::new(FIXTURE)
        .find(|p| &p.marker == b"DCAL")
        .map(|p| decode_dcal(&p).unwrap())
        .unwrap();

    let mut ctd_count = 0usize;
    for pkt in BinaryFramer::new(FIXTURE) {
        if &pkt.marker == b"SB49" {
            let records = decode_sb49(&pkt, &cal, TimestampKind::Epoch, None).unwrap();
            if ctd_count == 0 {
                let r = &records[0];
                assert!((r.temp - 10.7028).abs() < 1e-3, "temp={}", r.temp);
                assert!((r.cond - 3.8662).abs() < 1e-3, "cond={}", r.cond);
                assert!((r.pres - 363.661).abs() < 0.1, "pres={}", r.pres);
            }
            ctd_count += records.len();
        }
    }
    assert!(ctd_count > 0, "must have CTD records");
}

#[test]
fn gpgga() {
    let offset_time = 1_735_689_601.0;
    let mut count = 0usize;
    for s in NmeaScanner::new(FIXTURE) {
        if s.marker == b"GPGGA"
            && let Some(rec) = decode_gpgga(&s, offset_time)
        {
            count += 1;
            assert!(
                (rec.lat - 1.4744918667).abs() < 1e-6,
                "lat={}",
                rec.lat
            );
            assert!(
                (rec.lon - (-140.8170872667)).abs() < 1e-6,
                "lon={}",
                rec.lon
            );
        }
    }
    assert_eq!(count, 1, "GPGGA count");
}

#[test]
fn vnmar() {
    let rec = NmeaScanner::new(FIXTURE)
        .find(|s| s.marker == b"VNMAR")
        .map(|s| decode_vnmar(&s).unwrap())
        .expect("no VNMAR");
    assert!((rec.yaw - 0.3047).abs() < 1e-4);
}

#[test]
fn gprmc() {
    let rec = NmeaScanner::new(FIXTURE)
        .find(|s| s.marker == b"GPRMC")
        .map(|s| decode_gprmc(&s).unwrap())
        .expect("no GPRMC");
    assert_eq!(rec.status, 'A');
    assert_eq!(rec.date, "051225");
}

#[test]
fn gpzda() {
    let rec = NmeaScanner::new(FIXTURE)
        .find(|s| s.marker == b"GPZDA")
        .map(|s| decode_gpzda(&s).unwrap())
        .expect("no GPZDA");
    assert_eq!(rec.day, 5);
    assert_eq!(rec.month, 12);
    assert_eq!(rec.year, 2025);
}

#[test]
fn gpvtg() {
    let rec = NmeaScanner::new(FIXTURE)
        .find(|s| s.marker == b"GPVTG")
        .map(|s| decode_gpvtg(&s).unwrap())
        .expect("no GPVTG");
    assert!((rec.course_true - 308.6).abs() < 0.1);
}

#[test]
fn gpgll() {
    let rec = NmeaScanner::new(FIXTURE)
        .find(|s| s.marker == b"GPGLL")
        .map(|s| decode_gpgll(&s).unwrap())
        .expect("no GPGLL");
    assert_eq!(rec.status, 'A');
    assert!((rec.lat - 1.4745).abs() < 0.001);
}

#[test]
fn ecop() {
    let found = BinaryFramer::new(FIXTURE)
        .find(|p| p.marker.starts_with(b"ECOP"))
        .map(|p| decode_ecop(&p, TimestampKind::Epoch, None).unwrap())
        .expect("no ECOP");
    assert_eq!(found.raw_payload.len(), 28);
}

#[test]
fn t_prefix_coverage() {
    let parsed = detect_and_parse(FIXTURE).unwrap().unwrap();
    let binary_start = parsed.binary_start;

    let mut total = 0usize;
    let mut with_prefix = 0usize;
    for pkt in BinaryFramer::new(FIXTURE) {
        if pkt.frame_range(FIXTURE).start < binary_start {
            continue;
        }
        total += 1;
        if pkt.laptop_ts_cs.is_some() {
            with_prefix += 1;
        }
    }
    // First $SOM3 has no T-prefix; all others do.
    assert!(
        with_prefix >= total - 1,
        "T-prefix on {with_prefix}/{total} packets"
    );
}
