//! Per-marker packet decoders.
//!
//! Each binary marker (`$DCAL`, `$EFE4`, `$SB49`, …) gets its own
//! submodule here with a single entry point that takes a framed
//! [`crate::framer::Packet`] and yields the typed record(s) that packet
//! carries. Decoders are intentionally narrow: they validate just enough
//! to produce sound output and defer cross-packet concerns (timestamp
//! classification, unit conversion, netCDF layout) to the caller.

pub mod altimeter;
pub mod ctd;
pub mod dcal;
pub mod ecop;
pub mod efe;
pub mod gps;
pub mod vnav;

pub use altimeter::{AltRecord, IsapRecord, decode_alt, decode_isap};
pub use ctd::{CtdRecord, decode_sb41, decode_sb49};
pub use dcal::{SbeCalibration, decode_dcal, parse_cal_text};
pub use ecop::{EcopRecord, decode_ecop};
pub use efe::{EfeRecord, count_to_volt, decode_efe4, decode_efe4_into, volt_to_g};
pub use gps::{
    GllRecord, GpsRecord, RmcRecord, VtgRecord, ZdaRecord, decode_gpgga, decode_gpgll, decode_gprmc,
    decode_gpvtg, decode_gpzda,
};
pub use vnav::{VnavRecord, decode_vnmar};
