# rust_modraw

Rust reader and converter for `.modraw` binary files from the EPSI / FCTD
oceanographic instrument family.

This is a Rust port of the Matlab reader
`MOD_fish_lib/EPSILOMETER/epsilib/mod_som_read_epsi_files_v4.m`. It parses
the binary wire format, decodes every packet type present in the two reference
fixtures, and writes the results to NetCDF.

## Building

Requires a working Rust toolchain (edition 2024) and the system NetCDF-C
library.

```sh
# macOS
brew install netcdf

# Debian / Ubuntu
sudo apt install libnetcdf-dev

# Build
cargo build --release
```

## CLI usage

The `modraw` binary has three subcommands:

### `dump` -- packet census

Print a histogram of every binary marker found in a file.

```sh
$ modraw dump raw/modsom_0.modraw
raw/modsom_0.modraw:
  $EFE4      14640
  $SOM3      1

$ modraw dump fctd_motive/FCTD25_12_05_095354.modraw
fctd_motive/FCTD25_12_05_095354.modraw:
  $VNMAR     11070
  $ECOP      8277
  $SB49      2214
  $EFE4      1126
  ...
```

### `header` -- file header / metadata

Print the ASCII text header (FCTD files) or the parsed `$SOM3` setup metadata
(modsom files).

```sh
$ modraw header fctd_motive/FCTD25_12_05_095354.modraw
```

### `convert` -- decode to NetCDF

Decode all packets and write a `.nc` file. Accepts one or more input files, or
`--dir` to process all `.modraw` files in a directory. When multiple files are
given, they are processed in natural sort order and the `$SOM3` setup and `$DCAL`
calibration from the first file carry forward to all subsequent files. This
handles the common case where a recording session is split across numbered files
and only the first file contains the setup packet.

```sh
# Single file
$ modraw convert fctd_motive/FCTD25_12_05_095354.modraw --outdir output/
Wrote output/FCTD25_12_05_095354.nc from 1 file(s) (EFE: 90080, CTD: 4428, GPS: 276)

# Multiple files (stitched into one NetCDF)
$ modraw convert raw/modsom_*.modraw --outdir output/
Wrote output/modsom_0_stitched.nc from 28 file(s) (EFE: 32283040, CTD: 0, GPS: 0)

# All .modraw files in a directory
$ modraw convert --dir raw/ --outdir output/
```

## NetCDF output

The converter writes the following sections (each skipped when empty):

| Variable         | Dimension                 | Units / notes                        |
|------------------|---------------------------|--------------------------------------|
| `efe_time`       | `efe_time`                | seconds since 1970-01-01 00:00:00    |
| `{ch}_count`     | `efe_time`                | raw ADC counts (u32), one per channel|
| `{ch}_volt`      | `efe_time`                | V (t/s/f/c channels only)            |
| `{ch}_g`         | `efe_time`                | g (accelerometer channels only)      |
| `time`           | `time`                    | seconds since 1970-01-01 00:00:00    |
| `temperature`    | `time`                    | degree_Celsius (ITS-90)              |
| `conductivity`   | `time`                    | S/m                                  |
| `pressure`       | `time`                    | dbar                                 |
| `time_gps`       | `time_gps`                | seconds since 1970-01-01 00:00:00    |
| `time_gps_utc`   | `time_gps`                | UTC from GPGGA NMEA sentence         |
| `latitude`       | `time_gps`                | degrees_north                        |
| `longitude`      | `time_gps`                | degrees_east                         |
| `vnav_yaw`       | `time_vnav`               | degrees                              |
| `vnav_pitch`     | `time_vnav`               | degrees                              |
| `vnav_roll`      | `time_vnav`               | degrees                              |
| `time_ecop`      | `time_ecop`               | seconds since 1970-01-01 00:00:00    |
| `time_alt`       | `time_alt`                | seconds since 1970-01-01 00:00:00    |
| `alt_distance`   | `time_alt`                | m                                    |
| `time_isap`      | `time_isap`               | seconds since 1970-01-01 00:00:00    |
| `isap_distance`  | `time_isap`               | m                                    |

EFE channel names (e.g. `t1`, `s1`, `a1`) come from the `$SOM3` setup metadata.
Each channel gets a `_count` variable (raw ADC) plus a physical-unit variable:
`_volt` for temperature/shear/fluorometer/conductivity channels (counts-to-volts
via unipolar or bipolar ADC formula), or `_g` for accelerometers (volts-to-g
conversion). The ADC mode (unipolar/bipolar) is determined from the `CONFIG_0`
register in each sensor's 60-byte entry within `$SOM3`.

Global attributes include file header fields (`cruise`, `vessel`, `survey`,
`offset_time`, etc.) and `sensor_sn` from the `$DCAL` calibration packet.

## Library usage

The crate is split into a library (`rust_modraw`) and a binary (`modraw`). The
library exposes the framer, all packet decoders, and the NetCDF writer so they
can be used independently:

```rust
use rust_modraw::{BinaryFramer, NmeaScanner, Dataset, write_netcdf};
use rust_modraw::{parse_som3, decode_efe4, decode_sb49, decode_dcal};
use rust_modraw::{decode_gpgga, decode_vnmar, decode_ecop};
use rust_modraw::{TimestampKind, file_header};
```

## Supported packet types

| Marker    | Decoder         | Record type      | Description                        |
|-----------|-----------------|------------------|------------------------------------|
| `$SOM3`   | `parse_som3`    | `MetaData`       | Setup metadata (channels, rates)   |
| `$DCAL`   | `decode_dcal`   | `SbeCalibration` | SBE49 calibration coefficients     |
| `$EFE4`   | `decode_efe4`   | `EfeRecord`      | ADC counts + volt/g conversion     |
| `$SB49`   | `decode_sb49`   | `CtdRecord`      | SBE49 CTD (hex counts + cal)       |
| `$SB41`   | `decode_sb41`   | `CtdRecord`      | SBE41 CTD (ASCII P,T,S)           |
| `$GPGGA`  | `decode_gpgga`  | `GpsRecord`      | GPS fix (lat/lon/time)             |
| `$INGGA`  | `decode_gpgga`  | `GpsRecord`      | GPS fix (alternate talker)         |
| `$GPRMC`  | `decode_gprmc`  | `RmcRecord`      | Recommended minimum sentence       |
| `$GPZDA`  | `decode_gpzda`  | `ZdaRecord`      | Date and time                      |
| `$GPVTG`  | `decode_gpvtg`  | `VtgRecord`      | Track/speed over ground            |
| `$GPGLL`  | `decode_gpgll`  | `GllRecord`      | Geographic position                |
| `$VNMAR`  | `decode_vnmar`  | `VnavRecord`     | Attitude (yaw/pitch/roll)          |
| `$ECOP`   | `decode_ecop`   | `EcopRecord`     | ECO-Puck raw payload               |
| `$ALT`    | `decode_alt`    | `AltRecord`      | Altimeter (10-usec encoding)       |
| `$ISAP`   | `decode_isap`   | `IsapRecord`     | ISA500 altimeter (direct meters)   |

## Testing

```sh
# Unit tests (fast, no large fixtures needed)
cargo test --lib

# Integration tests (require fixture files in raw/ and fctd_motive/)
cargo test -- --ignored

# Clippy
cargo clippy --all-targets -- -D warnings
```

## Package structure

The crate is split into a library (`rust_modraw`) and a CLI binary (`modraw`).
Data flows through four stages:

```
.modraw file on disk
  |
  |-- file_header.rs      parse optional ASCII text header (FCTD files)
  |
  |-- framer.rs            BinaryFramer scans raw bytes, yields Packet structs
  |                        NmeaScanner does the same for NMEA sentences
  |
  |-- setup.rs             parse_som3() decodes the $SOM3 setup packet into
  |                        MetaData (channel count, sensor names, ADC config)
  |
  |-- packets/*.rs         per-marker decoders turn a Packet into typed records
  |     efe.rs               $EFE4 -> EfeRecord (ADC counts, count/volt/g)
  |     ctd.rs               $SB49/$SB41 -> CtdRecord (T, C, P)
  |     dcal.rs              $DCAL -> SbeCalibration (CTD cal coefficients)
  |     gps.rs               GPGGA/GPRMC/GPZDA/GPVTG/GPGLL -> GpsRecord, etc.
  |     vnav.rs              $VNMAR -> VnavRecord (yaw/pitch/roll/accel/gyro)
  |     ecop.rs              $ECOP -> EcopRecord (raw payload)
  |     altimeter.rs         $ALT/$ISAP -> AltRecord/IsapRecord
  |
  |-- timestamps.rs        classify timestamps as epoch-ms vs uptime-ms
  |
  '-- netcdf_writer.rs     Dataset collects all decoded records, writes .nc
```

Key design choices:

- **Zero-copy framing.** `BinaryFramer` borrows payload slices directly from the
  input buffer; data is only copied during decoding.
- **Columnar EFE storage.** `EfeData` stores timestamps and ADC counts in flat
  `Vec`s (row-major) rather than per-record `Vec`s, avoiding millions of small
  allocations and enabling bulk NetCDF writes.
- **Narrow decoders.** Each packet decoder validates just enough to produce sound
  output. Cross-cutting concerns (timestamp classification, unit conversion,
  NetCDF layout) stay with the caller.
- **Optional sections.** The `Dataset` only emits NetCDF groups for packet types
  that actually appeared in the input, since different instrument configurations
  produce different packet mixes.

### Source layout

```
src/
  lib.rs               Public API re-exports
  error.rs             ModrawError (thiserror)
  file_header.rs       ASCII text header parser (FCTD)
  framer.rs            BinaryFramer + NmeaScanner iterators
  setup.rs             $SOM3 -> MetaData (channels, ADC config, full_range)
  timestamps.rs        Epoch-vs-uptime classification, GPS day alignment
  netcdf_writer.rs     Dataset -> .nc
  packets/
    dcal.rs            $DCAL -> SbeCalibration
    efe.rs             $EFE4 -> EfeRecord + count_to_volt/volt_to_g
    ctd.rs             $SB49 / $SB41 -> CtdRecord
    gps.rs             GPGGA/INGGA/GPRMC/GPZDA/GPVTG/GPGLL decoders
    vnav.rs            $VNMAR -> VnavRecord
    ecop.rs            $ECOP -> EcopRecord
    altimeter.rs       $ALT + $ISAP decoders
  bin/
    modraw.rs          CLI entry point (dump, header, convert)
```
