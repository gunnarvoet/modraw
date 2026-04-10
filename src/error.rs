//! Error type for the `rust_modraw` library.
//!
//! Every parser and decoder returns `Result<_, ModrawError>`. Variants are
//! intentionally coarse — the binary format is well-defined enough that most
//! failures fall into a small set of categories, and finer granularity can be
//! added if and when a caller needs to discriminate.

use thiserror::Error;

#[derive(Debug, Error)]
pub enum ModrawError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("NetCDF error: {0}")]
    NetCdf(#[from] netcdf::Error),

    /// The file's ASCII text header could not be parsed.
    #[error("invalid file header: {0}")]
    InvalidFileHeader(String),

    /// A binary frame header was malformed (non-hex timestamp / length,
    /// payload shorter than declared, missing trailer, …).
    #[error("invalid frame: {0}")]
    InvalidFrame(String),

    /// Packet payload length or contents don't match the marker's schema.
    #[error("invalid payload for {marker}: {reason}")]
    InvalidPayload { marker: String, reason: String },

    /// Reached EOF while a decoder still expected more bytes.
    #[error("unexpected end of file while {0}")]
    UnexpectedEof(String),

    /// User-supplied input is invalid (e.g. no files provided).
    #[error("{0}")]
    InvalidInput(String),
}

pub type Result<T> = std::result::Result<T, ModrawError>;
