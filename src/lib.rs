//! Reader for `.modraw` binary files from the EPSI / FCTD oceanographic
//! instrument family.
//!
//! This is a Rust port of
//! `MOD_fish_lib/EPSILOMETER/epsilib/mod_som_read_epsi_files_v4.m`, scoped to
//! the packet set actually present in the two sample fixtures that ship with
//! the repo. See `CLAUDE.md` at the repo root for the wire format and a guide
//! to adding new packet decoders.
//!
//! Public surface:
//! - [`ModrawError`] — the error type returned by every parser.
//! - Module-level submodules are currently under construction and will be
//!   re-exported here as they land.

pub mod error;
pub mod file_header;
pub mod framer;
pub mod netcdf_writer;
pub mod packets;
pub mod setup;
pub mod timestamps;

pub use error::{ModrawError, Result};
pub use file_header::{FileHeader, ParsedHeader};
pub use framer::{
    BinaryFramer, FRAME_HEADER_LEN, FRAME_OVERHEAD, FRAME_TRAILER_LEN, NmeaScanner,
    NmeaSentence, Packet, marker_census,
};
pub use packets::{
    AltRecord, CtdRecord, EcopRecord, EfeRecord, GllRecord, GpsRecord, IsapRecord, RmcRecord,
    SbeCalibration, VnavRecord, VtgRecord, ZdaRecord, count_to_volt, decode_alt, decode_dcal,
    decode_ecop, decode_efe4, decode_efe4_into, decode_gpgga, decode_gpgll, decode_gprmc,
    decode_gpvtg, decode_gpzda, decode_isap, decode_sb41, decode_sb49, decode_vnmar,
    parse_cal_text, volt_to_g,
};
pub use setup::{AdcConf, MetaData, SensorMeta, parse_som3};
pub use netcdf_writer::{Dataset, EfeData, write_netcdf};
pub use timestamps::{TimestampKind, classify, classify_slice, seconds_since_epoch};
