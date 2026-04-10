//! Parser for the `$SOM3` setup packet.
//!
//! `$SOM3` carries the firmware's self-description: a concatenation of
//! submodules, each with a 4-byte LE length prefix followed by an ASCII
//! tag (`EFE4`, `SBE49`, `ALTI`, …) and that submodule's typed payload.
//! The total `$SOM3` payload length is variable — `modsom_0.modraw`
//! carries 896 bytes, `FCTD25_12_05_095354.modraw` carries 872 — because
//! different firmware builds enable different submodules. Never hard-code
//! the total length; always trust the binary frame header.
//!
//! For now we only extract what the EFE decoder needs: the channel count,
//! the 4-char channel names, and the records-per-block constant. The
//! Matlab reference (`mod_som_read_setup_from_raw.m` lines 112–142 for
//! the tag-based submodule scan and 339–383 for the EFE4 layout) handles
//! more submodules; additional decoders can be added here as they land.

use crate::error::{ModrawError, Result};

/// ADC configuration: unipolar or bipolar mode.
///
/// Determined by the `CONFIG_0` register (u16 LE at byte offset 40) in
/// each 60-byte sensor entry within the EFE submodule of `$SOM3`.
///
/// Reference: `epsiSetup_fill_meta_data.m` lines 104–122.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AdcConf {
    Unipolar,
    Bipolar,
}

/// Per-channel sensor metadata parsed from the `$SOM3` EFE submodule.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorMeta {
    /// Short name, e.g. `"t1"`, `"s1"`, `"a1"`.
    pub name: String,
    /// ADC mode (unipolar / bipolar).
    pub adc_conf: AdcConf,
    /// Full-scale ADC range in volts: 2.5 V for t/s/f/c channels,
    /// 1.8 V for accelerometers (a1/a2/a3).
    pub full_range: f64,
}

/// The minimal view of `$SOM3` that downstream decoders need today.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct MetaData {
    /// Number of EFE analog channels. Drives the EFE payload stride
    /// (`8 + 3 * n_channels` bytes per record).
    pub n_channels: u32,
    /// 4-character sensor names in channel order. Examples:
    /// `["t1","t2","s1","s2","a1","a2","a3"]` (modsom_0),
    /// `["t1","t2","f1","c1","a1","a2","a3"]` (FCTD).
    pub channels: Vec<String>,
    /// Per-channel sensor metadata (same order as `channels`).
    pub sensors: Vec<SensorMeta>,
    /// EFE records per `$EFE4` block (Matlab v4 hard-codes 80 at line
    /// 304; the setup bytes report the same value under the name
    /// `sample_per_record`).
    pub recs_per_block: u32,
}

/// Parse the payload of a `$SOM3` binary packet into a [`MetaData`].
///
/// The payload is the bytes between the binary frame header and trailer
/// (i.e., what [`crate::framer::BinaryFramer`] yields as `Packet::payload`).
pub fn parse_som3(payload: &[u8]) -> Result<MetaData> {
    // Try EFE4 first (current firmware), then EFE3, then EFE (legacy).
    // `find_submodule` validates the length prefix and returns a slice
    // over the entire submodule (size prefix + tag + body).
    let efe = find_submodule(payload, b"EFE4")
        .or_else(|| find_submodule(payload, b"EFE3"))
        .or_else(|| find_submodule(payload, b"EFE"))
        .ok_or_else(|| invalid("no EFE submodule found in $SOM3 payload".to_string()))?;

    parse_efe_module(efe)
}

/// Parse an EFE (analog front-end) submodule into the bits of metadata
/// the rest of the library needs.
///
/// Layout (0-indexed; matches `mod_som_read_setup_from_raw.m:339–383`):
///
/// | Bytes  | Field                 | Type    |
/// |--------|-----------------------|---------|
/// | 0..4   | size                  | u32 LE  |
/// | 4..12  | header (e.g. `"EFE4"`)| 8-char  |
/// | 12..20 | rev                   | 8-char  |
/// | 20..28 | sn                    | 8-char  |
/// | 28..32 | `nb_channel`          | u32 LE  |
/// | 32..36 | `sample_per_record`   | u32 LE  |
/// | 36..40 | `nb_record_per_buffer`| u32 LE  |
/// | 40..44 | `spi_baudrate`        | u32 LE  |
/// | 44..   | sensors (60 B each)   | array   |
///
/// Note on field naming: what the setup bytes call `sample_per_record` is
/// what the Matlab **data** reader calls `recs_per_block` (and hard-codes
/// to 80). We preserve the Matlab data-reader name in [`MetaData`] so
/// downstream decoders don't have to re-interpret the firmware's
/// backwards-sounding label.
fn parse_efe_module(module: &[u8]) -> Result<MetaData> {
    const NB_CHANNEL_OFF: usize = 28;
    const SAMPLE_PER_RECORD_OFF: usize = 32;
    const SENSOR_OFF: usize = 44;
    const SENSOR_LEN: usize = 60;

    let nb_channel = read_u32_le(module, NB_CHANNEL_OFF)
        .ok_or_else(|| invalid("EFE module truncated before nb_channel".to_string()))?;
    let sample_per_record = read_u32_le(module, SAMPLE_PER_RECORD_OFF)
        .ok_or_else(|| invalid("EFE module truncated before sample_per_record".to_string()))?;

    // Sanity clamp: a reasonable EFE build has at most ~16 channels.
    // Anything much larger almost certainly means we've mis-located the
    // submodule; fail loudly rather than attempting to walk garbage.
    if nb_channel == 0 || nb_channel > 32 {
        return Err(invalid(format!("implausible nb_channel = {nb_channel}")));
    }

    let sensors_end = SENSOR_OFF
        .checked_add(nb_channel as usize * SENSOR_LEN)
        .ok_or_else(|| invalid("EFE sensor table overflow".to_string()))?;
    if module.len() < sensors_end {
        return Err(invalid(format!(
            "EFE module truncated: need {sensors_end} bytes for {nb_channel} sensor entries, have {}",
            module.len()
        )));
    }

    let mut channels = Vec::with_capacity(nb_channel as usize);
    let mut sensors = Vec::with_capacity(nb_channel as usize);
    for c in 0..nb_channel as usize {
        let entry = &module[SENSOR_OFF + c * SENSOR_LEN..SENSOR_OFF + (c + 1) * SENSOR_LEN];
        // Name is up to 4 bytes at the start of the entry, null-padded.
        let name_bytes = &entry[..4];
        let name_end = name_bytes
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(name_bytes.len());
        let name = std::str::from_utf8(&name_bytes[..name_end])
            .map_err(|_| {
                invalid(format!(
                    "EFE sensor {c} has non-UTF-8 name bytes {:02x?}",
                    name_bytes
                ))
            })?
            .to_string();

        // CONFIG_0 register at byte offset 40 within the 60-byte sensor entry.
        let config_0 = read_u16_le(entry, 40).unwrap_or(0);
        let adc_conf = match config_0 {
            0x01E0 => AdcConf::Unipolar,
            0x09E0 => AdcConf::Bipolar,
            _ => {
                // Fallback by channel name (epsiSetup_fill_meta_data.m:112-118).
                if name.starts_with('s') {
                    AdcConf::Bipolar
                } else {
                    AdcConf::Unipolar
                }
            }
        };

        let full_range = if name.starts_with('a') { 1.8 } else { 2.5 };

        sensors.push(SensorMeta {
            name: name.clone(),
            adc_conf,
            full_range,
        });
        channels.push(name);
    }

    Ok(MetaData {
        n_channels: nb_channel,
        channels,
        sensors,
        recs_per_block: sample_per_record,
    })
}

/// Scan `payload` for the ASCII `tag`, validate the 4-byte little-endian
/// length prefix that sits immediately before it, and return the entire
/// submodule slice (length prefix + tag + body).
///
/// This mirrors Matlab's `strfind(str, wh_module)` + `str(idx-4 :
/// idx-4+size-1)` pattern. The first successful match wins — if multiple
/// submodules share a tag prefix (e.g. `EFE` inside `EFE4`) the caller
/// should probe the more specific tag first.
pub fn find_submodule<'a>(payload: &'a [u8], tag: &[u8]) -> Option<&'a [u8]> {
    let tag_idx = payload.windows(tag.len()).position(|w| w == tag)?;
    if tag_idx < 4 {
        return None;
    }
    let size_start = tag_idx - 4;
    let size = read_u32_le(payload, size_start)? as usize;
    // A module with size 0 or a size that runs past the payload is
    // corrupt. Report nothing rather than returning a truncated slice
    // that later parsers would trip over.
    if size == 0 {
        return None;
    }
    let end = size_start.checked_add(size)?;
    payload.get(size_start..end)
}

fn read_u16_le(buf: &[u8], offset: usize) -> Option<u16> {
    let bytes: [u8; 2] = buf.get(offset..offset + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(bytes))
}

fn read_u32_le(buf: &[u8], offset: usize) -> Option<u32> {
    let bytes: [u8; 4] = buf.get(offset..offset + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(bytes))
}

fn invalid(reason: String) -> ModrawError {
    ModrawError::InvalidPayload {
        marker: "$SOM3".to_string(),
        reason,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::framer::BinaryFramer;

    const MODSOM_FIXTURE: &[u8] = include_bytes!("../tests/fixtures/modsom_mini.modraw");
    const FCTD_FIXTURE: &[u8] =
        include_bytes!("../tests/fixtures/fctd_mini.modraw");

    /// Pull the first `$SOM3` packet out of a fixture using the real
    /// framer, then parse its payload.
    fn first_som3_payload(buf: &[u8]) -> Vec<u8> {
        for pkt in BinaryFramer::new(buf) {
            if &pkt.marker == b"SOM3" {
                return pkt.payload.to_vec();
            }
        }
        panic!("no $SOM3 in fixture");
    }

    #[test]
    fn parses_modsom0_som3_exactly() {
        let payload = first_som3_payload(MODSOM_FIXTURE);
        assert_eq!(payload.len(), 896, "modsom_0 $SOM3 payload length");

        let meta = parse_som3(&payload).unwrap();
        assert_eq!(meta.n_channels, 7);
        assert_eq!(
            meta.channels,
            vec!["t1", "t2", "s1", "s2", "a1", "a2", "a3"]
        );
        assert_eq!(meta.recs_per_block, 80);
        assert_eq!(meta.sensors.len(), 7);

        // Verify sensor metadata: names, ADC conf, and full_range.
        let names: Vec<&str> = meta.sensors.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, vec!["t1", "t2", "s1", "s2", "a1", "a2", "a3"]);

        // t1, t2 → Unipolar, FR=2.5
        assert_eq!(meta.sensors[0].adc_conf, AdcConf::Unipolar);
        assert_eq!(meta.sensors[0].full_range, 2.5);
        assert_eq!(meta.sensors[1].adc_conf, AdcConf::Unipolar);

        // s1, s2 → Bipolar, FR=2.5
        assert_eq!(meta.sensors[2].adc_conf, AdcConf::Bipolar);
        assert_eq!(meta.sensors[2].full_range, 2.5);
        assert_eq!(meta.sensors[3].adc_conf, AdcConf::Bipolar);

        // a1, a2, a3 → Unipolar, FR=1.8
        for i in 4..7 {
            assert_eq!(meta.sensors[i].adc_conf, AdcConf::Unipolar);
            assert_eq!(meta.sensors[i].full_range, 1.8);
        }
    }

    #[test]
    fn parses_fctd_som3_exactly() {
        let payload = first_som3_payload(FCTD_FIXTURE);
        assert_eq!(payload.len(), 872, "FCTD $SOM3 payload length");

        let meta = parse_som3(&payload).unwrap();
        assert_eq!(meta.n_channels, 7);
        // FCTD swaps the two shear channels for a fluorometer + mini-CT.
        assert_eq!(
            meta.channels,
            vec!["t1", "t2", "f1", "c1", "a1", "a2", "a3"]
        );
        assert_eq!(meta.recs_per_block, 80);
        assert_eq!(meta.sensors.len(), 7);

        // t1, t2 → Unipolar, FR=2.5
        assert_eq!(meta.sensors[0].adc_conf, AdcConf::Unipolar);
        assert_eq!(meta.sensors[1].adc_conf, AdcConf::Unipolar);

        // f1 → FR=2.5 (not an accelerometer)
        assert_eq!(meta.sensors[2].full_range, 2.5);
        // c1 → FR=2.5
        assert_eq!(meta.sensors[3].full_range, 2.5);

        // a1, a2, a3 → Unipolar, FR=1.8
        for i in 4..7 {
            assert_eq!(meta.sensors[i].adc_conf, AdcConf::Unipolar);
            assert_eq!(meta.sensors[i].full_range, 1.8);
        }
    }

    #[test]
    fn find_submodule_rejects_tag_without_room_for_size_prefix() {
        // Tag sits at offset 0 — no room for a 4-byte length prefix.
        let buf = b"EFE4xxxxxx";
        assert!(find_submodule(buf, b"EFE4").is_none());
    }

    #[test]
    fn find_submodule_rejects_zero_size() {
        // Four-byte zero prefix, then the tag.
        let mut buf = vec![0u8; 4];
        buf.extend_from_slice(b"EFE4");
        assert!(find_submodule(&buf, b"EFE4").is_none());
    }

    #[test]
    fn find_submodule_rejects_truncated_body() {
        // Size prefix claims 1000 bytes, but buffer is much smaller.
        let mut buf = 1000u32.to_le_bytes().to_vec();
        buf.extend_from_slice(b"EFE4");
        buf.extend_from_slice(&[0u8; 20]);
        assert!(find_submodule(&buf, b"EFE4").is_none());
    }

    #[test]
    fn parse_som3_rejects_payload_without_efe() {
        let payload = b"SBE49\x00\x00\x00something else entirely";
        let err = parse_som3(payload).unwrap_err();
        assert!(matches!(err, ModrawError::InvalidPayload { .. }));
    }

    #[test]
    fn parse_som3_rejects_implausible_channel_count() {
        // Craft a minimal EFE module whose nb_channel field is absurd.
        // Layout matches `mod_som_read_setup_from_raw.m:339–383`:
        //   [0..4]   size (LE u32)
        //   [4..12]  header ("EFE4" padded with NULs)
        //   [12..20] rev
        //   [20..28] sn
        //   [28..32] nb_channel
        //   [32..36] sample_per_record
        //   [36..40] nb_record_per_buffer
        //   [40..44] spi_baudrate
        // Total = 44 bytes. `find_submodule` reads the 4-byte size prefix
        // (which must equal the full module length), so the value we put
        // there has to match the bytes we actually write.
        let mut module = Vec::new();
        module.extend_from_slice(&44u32.to_le_bytes()); // size = 44
        module.extend_from_slice(b"EFE4\0\0\0\0"); // header
        module.extend_from_slice(&[0u8; 8]); // rev
        module.extend_from_slice(&[0u8; 8]); // sn
        module.extend_from_slice(&9999u32.to_le_bytes()); // nb_channel (bogus)
        module.extend_from_slice(&80u32.to_le_bytes()); // sample_per_record
        module.extend_from_slice(&0u32.to_le_bytes()); // nb_record_per_buffer
        module.extend_from_slice(&0u32.to_le_bytes()); // spi_baudrate
        assert_eq!(module.len(), 44);

        // `parse_som3` calls `find_submodule`, which expects the tag to
        // be preceded by the 4-byte size prefix. Pad the outer payload so
        // the tag isn't at offset 0.
        let mut payload = vec![0u8; 4];
        payload.extend_from_slice(&module);

        let err = parse_som3(&payload).unwrap_err();
        match err {
            ModrawError::InvalidPayload { marker, reason } => {
                assert_eq!(marker, "$SOM3");
                assert!(reason.contains("nb_channel"), "reason = {reason}");
            }
            other => panic!("expected InvalidPayload, got {other:?}"),
        }
    }
}
