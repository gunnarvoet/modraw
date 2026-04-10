//! `modraw` CLI entry point.
//!
//! Subcommands:
//! - `dump`    — print a marker census
//! - `header`  — print the ASCII text header or parsed `$SOM3` metadata
//! - `convert` — decode a `.modraw` file and write a NetCDF `.nc` file

use clap::{Parser, Subcommand};
use rust_modraw::{
    BinaryFramer, Dataset, ModrawError, NmeaScanner, TimestampKind, decode_ecop, decode_efe4_into,
    decode_gpgga, decode_sb49, decode_vnmar, file_header, marker_census, parse_som3,
    packets::decode_dcal, write_netcdf,
};
use std::path::PathBuf;
use std::time::Instant;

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
    /// Decode one or more `.modraw` files and write a NetCDF `.nc` file.
    Convert {
        /// One or more `.modraw` files (processed in natural sort order).
        inputs: Vec<PathBuf>,
        /// Read all `.modraw` files from this directory.
        #[arg(long, conflicts_with = "inputs")]
        dir: Option<PathBuf>,
        /// Output directory (default: same directory as first input).
        #[arg(long)]
        outdir: Option<PathBuf>,
        /// Explicit output file path.
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
}

fn main() {
    let cli = Cli::parse();
    let result = match cli.command {
        Command::Dump { input } => cmd_dump(&input),
        Command::Header { input } => cmd_header(&input),
        Command::Convert {
            inputs,
            dir,
            outdir,
            output,
        } => cmd_convert(inputs, dir, outdir.as_deref(), output.as_deref()),
    };
    if let Err(e) = result {
        eprintln!("Error: {e}");
        std::process::exit(1);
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

// ---------------------------------------------------------------------------
// Natural sort — ensures modsom_2 < modsom_10 regardless of shell glob order.
// ---------------------------------------------------------------------------

#[derive(Eq, PartialEq, Ord, PartialOrd)]
enum NatSegment {
    Text(String),
    Num(u64),
}

fn natural_sort_key(name: &str) -> Vec<NatSegment> {
    let mut segs = Vec::new();
    let mut chars = name.chars().peekable();
    while let Some(&c) = chars.peek() {
        if c.is_ascii_digit() {
            let mut num = String::new();
            while let Some(&d) = chars.peek() {
                if d.is_ascii_digit() {
                    num.push(d);
                    chars.next();
                } else {
                    break;
                }
            }
            segs.push(NatSegment::Num(num.parse().unwrap_or(0)));
        } else {
            let mut text = String::new();
            while let Some(&t) = chars.peek() {
                if !t.is_ascii_digit() {
                    text.push(t);
                    chars.next();
                } else {
                    break;
                }
            }
            segs.push(NatSegment::Text(text));
        }
    }
    segs
}

fn natural_sort(paths: &mut [PathBuf]) {
    paths.sort_by(|a, b| {
        let ak = natural_sort_key(&a.file_name().unwrap_or_default().to_string_lossy());
        let bk = natural_sort_key(&b.file_name().unwrap_or_default().to_string_lossy());
        ak.cmp(&bk)
    });
}

// ---------------------------------------------------------------------------
// Input resolution — positional files or --dir, then natural sort.
// ---------------------------------------------------------------------------

fn resolve_inputs(
    inputs: Vec<PathBuf>,
    dir: Option<PathBuf>,
) -> Result<Vec<PathBuf>, ModrawError> {
    let mut files = if let Some(d) = dir {
        std::fs::read_dir(&d)?
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("modraw"))
            .collect::<Vec<_>>()
    } else {
        inputs
    };

    if files.is_empty() {
        return Err(ModrawError::InvalidInput(
            "no .modraw input files provided".into(),
        ));
    }

    natural_sort(&mut files);
    Ok(files)
}

// ---------------------------------------------------------------------------
// Convert — multi-file stitching.
// ---------------------------------------------------------------------------

fn cmd_convert(
    inputs: Vec<PathBuf>,
    dir: Option<PathBuf>,
    outdir: Option<&std::path::Path>,
    output: Option<&std::path::Path>,
) -> Result<(), ModrawError> {
    let files = resolve_inputs(inputs, dir)?;

    let mut ds = Dataset::default();
    let mut meta = None;
    let mut cal = None;
    let mut offset_time = None;

    let t_parse = Instant::now();

    for (file_idx, path) in files.iter().enumerate() {
        let buf = std::fs::read(path)?;

        // Parse file header (take the first one found across files).
        if ds.file_header.is_none()
            && let Some(parsed) = file_header::detect_and_parse(&buf)?
        {
            offset_time = parsed.header.offset_time;
            ds.file_header = Some(parsed.header);
        }

        // Walk binary frames.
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
                    if let Some(m) = &meta {
                        let _ = decode_efe4_into(
                            &pkt,
                            m.n_channels,
                            TimestampKind::Epoch,
                            None,
                            &mut ds.efe,
                        );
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

        // Pre-allocate after first file gives us metadata + file size info.
        if file_idx == 0
            && let Some(m) = &meta
        {
            let n_ch = m.n_channels as usize;
            let bytes_per_efe_frame = 37 + (80 * (8 + 3 * n_ch));
            let total_bytes: usize = files
                .iter()
                .map(|f| std::fs::metadata(f).map(|m| m.len() as usize).unwrap_or(0))
                .sum();
            let estimated_records = total_bytes / bytes_per_efe_frame * 80;
            ds.efe.times.reserve(estimated_records.saturating_sub(ds.efe.len()));
            ds.efe.counts.reserve(
                (estimated_records * n_ch).saturating_sub(ds.efe.counts.len()),
            );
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

        eprintln!(
            "  processed {} (EFE so far: {})",
            path.display(),
            ds.efe.len()
        );
    }

    let parse_elapsed = t_parse.elapsed();

    if meta.is_none() {
        eprintln!("warning: no $SOM3 setup packet found in any input file; EFE data will be empty");
    }

    // Determine output path.
    let output_path = if let Some(explicit) = output {
        explicit.to_path_buf()
    } else {
        let first = &files[0];
        let stem = first.file_stem().unwrap_or_default().to_string_lossy();
        let nc_name = if files.len() > 1 {
            format!("{stem}_stitched.nc")
        } else {
            format!("{stem}.nc")
        };
        if let Some(dir) = outdir {
            std::fs::create_dir_all(dir)?;
            dir.join(&nc_name)
        } else {
            first.with_file_name(&nc_name)
        }
    };

    // Remove stale output file so netcdf::create() starts from a clean slate.
    if output_path.exists() {
        std::fs::remove_file(&output_path)?;
    }

    let t_write = Instant::now();
    write_netcdf(&output_path, &ds)?;
    let write_elapsed = t_write.elapsed();

    let n_efe = ds.efe.len();
    let n_ctd = ds.ctd.len();
    let n_gps = ds.gps.len();
    eprintln!(
        "  parsed {} file(s) in {:.1}s, wrote NetCDF in {:.1}s",
        files.len(),
        parse_elapsed.as_secs_f64(),
        write_elapsed.as_secs_f64()
    );
    println!(
        "Wrote {} from {} file(s) (EFE: {n_efe}, CTD: {n_ctd}, GPS: {n_gps})",
        output_path.display(),
        files.len()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn natural_sort_numeric_suffixes() {
        let mut paths: Vec<PathBuf> = vec![
            "modsom_10.modraw",
            "modsom_2.modraw",
            "modsom_1.modraw",
            "modsom_0.modraw",
            "modsom_27.modraw",
        ]
        .into_iter()
        .map(PathBuf::from)
        .collect();
        natural_sort(&mut paths);
        let names: Vec<_> = paths
            .iter()
            .map(|p| p.file_name().unwrap().to_str().unwrap())
            .collect();
        assert_eq!(
            names,
            vec![
                "modsom_0.modraw",
                "modsom_1.modraw",
                "modsom_2.modraw",
                "modsom_10.modraw",
                "modsom_27.modraw",
            ]
        );
    }
}
