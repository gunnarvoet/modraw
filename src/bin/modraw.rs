//! `modraw` CLI entry point.
//!
//! Subcommands:
//! - `dump`    — print a marker census
//! - `header`  — print the ASCII text header or parsed `$SOM3` metadata
//! - `convert` — decode a `.modraw` file and write a NetCDF `.nc` file

use clap::{Parser, Subcommand};
use rust_modraw::{
    BinaryFramer, Dataset, ModrawError, NmeaScanner, TimestampKind, decode_ecop, decode_efe4,
    decode_gpgga, decode_sb49, decode_vnmar, file_header, marker_census, parse_som3,
    packets::decode_dcal, write_netcdf,
};
use std::path::PathBuf;

#[derive(Parser)]
#[command(
    name = "modraw",
    about = "Reader for EPSI / FCTD .modraw binary files",
    disable_version_flag = true
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Print a histogram of every marker encountered in a `.modraw` file.
    Dump {
        /// Path to a `.modraw` file.
        input: PathBuf,
    },
    /// Print the ASCII text header if present, or the parsed $SOM3 metadata.
    Header {
        /// Path to a `.modraw` file.
        input: PathBuf,
    },
    /// Decode a `.modraw` file and write a NetCDF `.nc` file.
    Convert {
        /// Path to a `.modraw` file.
        input: PathBuf,
        /// Output directory (default: same directory as input).
        #[arg(long)]
        outdir: Option<PathBuf>,
    },
}

fn main() -> Result<(), ModrawError> {
    let cli = Cli::parse();
    match cli.command {
        Command::Dump { input } => cmd_dump(&input),
        Command::Header { input } => cmd_header(&input),
        Command::Convert { input, outdir } => cmd_convert(&input, outdir.as_deref()),
    }
}

fn cmd_dump(input: &PathBuf) -> Result<(), ModrawError> {
    let buf = std::fs::read(input)?;
    let hist = marker_census(&buf);
    println!("{}:", input.display());
    for (marker, count) in hist {
        println!("  {:<10} {}", String::from_utf8_lossy(&marker), count);
    }
    Ok(())
}

fn cmd_header(input: &PathBuf) -> Result<(), ModrawError> {
    let buf = std::fs::read(input)?;

    // Try ASCII text header first.
    if let Some(parsed) = file_header::detect_and_parse(&buf)? {
        println!("{}", parsed.header.raw.trim_end());
        return Ok(());
    }

    // No text header — parse $SOM3 and display metadata.
    for pkt in BinaryFramer::new(&buf) {
        if &pkt.marker == b"SOM3" {
            let meta = parse_som3(pkt.payload)?;
            println!("No ASCII text header. $SOM3 metadata:");
            println!("  n_channels:     {}", meta.n_channels);
            println!("  channels:       {:?}", meta.channels);
            println!("  recs_per_block: {}", meta.recs_per_block);
            return Ok(());
        }
    }

    println!("No header or $SOM3 found.");
    Ok(())
}

fn cmd_convert(input: &PathBuf, outdir: Option<&std::path::Path>) -> Result<(), ModrawError> {
    let buf = std::fs::read(input)?;

    // Parse header.
    let file_header = file_header::detect_and_parse(&buf)?
        .map(|p| p.header);
    let offset_time = file_header
        .as_ref()
        .and_then(|h| h.offset_time);

    // Walk binary frames.
    let mut ds = Dataset {
        file_header,
        ..Default::default()
    };
    let mut meta = None;
    let mut cal = None;

    for pkt in BinaryFramer::new(&buf) {
        match &pkt.marker {
            b"SOM3" => {
                if meta.is_none() {
                    let m = parse_som3(pkt.payload)?;
                    ds.metadata = Some(m.clone());
                    meta = Some(m);
                }
            }
            b"DCAL" => {
                if cal.is_none() {
                    let c = decode_dcal(&pkt)?;
                    ds.calibration = Some(c.clone());
                    cal = Some(c);
                }
            }
            b"EFE4" => {
                if let Some(m) = &meta
                    && let Ok(recs) = decode_efe4(&pkt, m.n_channels, TimestampKind::Epoch, None)
                {
                    ds.efe.extend(recs);
                }
            }
            b"SB49" => {
                if let Some(c) = &cal
                    && let Ok(recs) = decode_sb49(&pkt, c, TimestampKind::Epoch, None)
                {
                    ds.ctd.extend(recs);
                }
            }
            m if m.starts_with(b"ECOP") => {
                if let Ok(rec) = decode_ecop(&pkt, TimestampKind::Epoch, None) {
                    ds.ecop.push(rec);
                }
            }
            _ => {}
        }
    }

    // Walk NMEA sentences for GPS and VNAV.
    if let Some(ot) = offset_time {
        for s in NmeaScanner::new(&buf) {
            match s.marker {
                b"GPGGA" | b"INGGA" => {
                    if let Some(rec) = decode_gpgga(&s, ot) {
                        ds.gps.push(rec);
                    }
                }
                b"VNMAR" => {
                    if let Some(rec) = decode_vnmar(&s) {
                        ds.vnav.push(rec);
                    }
                }
                _ => {}
            }
        }
    }

    // Determine output path.
    let output_path = if let Some(dir) = outdir {
        std::fs::create_dir_all(dir)?;
        dir.join(input.file_stem().unwrap_or_default())
            .with_extension("nc")
    } else {
        input.with_extension("nc")
    };

    write_netcdf(&output_path, &ds)?;

    let n_efe = ds.efe.len();
    let n_ctd = ds.ctd.len();
    let n_gps = ds.gps.len();
    println!(
        "Wrote {} (EFE: {n_efe}, CTD: {n_ctd}, GPS: {n_gps})",
        output_path.display()
    );
    Ok(())
}
