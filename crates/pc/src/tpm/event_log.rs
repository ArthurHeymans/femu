//! TCG2 crypto-agile event log replay verifier and ACPI `TPM2` log-area parser.

use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

use super::engine::{PCR_COUNT, TPM_ALG_SHA1, TPM_ALG_SHA256, sha1, sha256};
use crate::acpi::table::Sdt;

/// The ACPI `TPM2` table after its header.
#[derive(FromBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Tpm2Table {
    platform_class: U16,
    _reserved: U16,
    control_area: U64,
    start_method: U32,
    start_method_parameters: [u8; 12],
    log_area_len: U32,
    log_area: U64,
}

/// `TCG_PCClientPCREvent`, the SHA-1 format of the first event.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct LegacyEvent {
    pcr: U32,
    kind: U32,
    sha1: [u8; 20],
    data_len: U32,
}

/// `TCG_EfiSpecIDEvent`, followed by its algorithms and vendor data.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct SpecIdEvent {
    signature: [u8; 16],
    platform_class: U32,
    version_minor: u8,
    version_major: u8,
    errata: u8,
    uintn_size: u8,
    algorithms: U32,
}

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct AlgorithmSize {
    id: U16,
    digest_len: U16,
}

/// The start of a `TCG_PCR_EVENT2`, followed by its digests.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Event2 {
    pcr: U32,
    kind: U32,
    digests: U32,
}

/// The vendor data that coreboot adds to the SpecID event.
#[derive(IntoBytes, Immutable, Unaligned)]
#[repr(C)]
struct CorebootVendorInfo {
    len: u8,
    _reserved: [u8; 3],
    magic: [u8; 4],
    max_entries: U16,
    entries: U16,
    entry_size: U32,
}

const SPEC_ID_SIGNATURE: [u8; 16] = *b"Spec ID Event03\0";
/// Events of this type are not extended into a PCR.
const EV_NO_ACTION: u32 = 3;

/// Reads `(lasa, laml)` from an ACPI `TPM2` table in RAM and verifies its checksum.
pub fn parse_tpm2_log_area(ram: &[u8], tpm2_addr: u64) -> Option<(u64, u32)> {
    let table = Sdt::read(ram, tpm2_addr).filter(|table| &table.header.signature == b"TPM2")?;
    let (tpm2, _) = Tpm2Table::ref_from_prefix(table.body).ok()?;
    let (lasa, laml) = (tpm2.log_area.get(), tpm2.log_area_len.get());
    (lasa != 0 && laml != 0).then_some((lasa, laml))
}

/// Result of replaying a TCG2 crypto-agile event log.
#[derive(Debug, Clone)]
pub struct ReplayedEventLog {
    pub algorithms: Vec<u16>,
    pub event_count: usize,
    pub pcr_sha256: [[u8; 32]; PCR_COUNT],
    pub pcr_sha1: [[u8; 20]; PCR_COUNT],
    pub bytes_used: usize,
}

/// Parses a TCG2 crypto-agile event log (SpecID header + `TCG_PCR_EVENT2` entries)
/// and replays all digests into SHA-256 and SHA-1 PCR banks.
pub fn replay_tcg2_event_log(log: &[u8]) -> Result<ReplayedEventLog, String> {
    let (header, rest) =
        LegacyEvent::ref_from_prefix(log).map_err(|_| "event log shorter than SpecID header")?;
    let (spec_data, mut rest) = rest
        .split_at_checked(header.data_len.get() as usize)
        .ok_or("SpecID event truncated")?;
    let (spec, spec_data) = SpecIdEvent::ref_from_prefix(spec_data)
        .ok()
        .filter(|(spec, _)| spec.signature == SPEC_ID_SIGNATURE)
        .ok_or("invalid SpecID signature")?;
    let (algorithms, _) =
        <[AlgorithmSize]>::ref_from_prefix_with_elems(spec_data, spec.algorithms.get() as usize)
            .map_err(|_| "SpecID algorithm list truncated")?;
    let algorithms = algorithms
        .iter()
        .map(|algorithm| algorithm.id.get())
        .collect();

    let mut pcr_sha256 = [[0u8; 32]; PCR_COUNT];
    let mut pcr_sha1 = [[0u8; 20]; PCR_COUNT];
    let mut event_count = 0usize;

    while let Ok((event, digests)) = Event2::ref_from_prefix(rest) {
        // Zeroed tail marks end of used event log area.
        if event.as_bytes().iter().all(|&b| b == 0) {
            break;
        }
        rest = digests;
        let pcr_index = event.pcr.get() as usize;
        if pcr_index >= PCR_COUNT {
            let offset = log.len() - rest.len();
            return Err(format!("invalid PCR index {pcr_index} at offset {offset}"));
        }
        let extends = event.kind.get() != EV_NO_ACTION;

        for _ in 0..event.digests.get() {
            let algorithm: U16 = take(&mut rest).ok_or("truncated digest algorithm")?;
            match algorithm.get() {
                TPM_ALG_SHA256 => {
                    let digest: [u8; 32] = take(&mut rest).ok_or("truncated SHA-256 digest")?;
                    if extends {
                        let pcr = &mut pcr_sha256[pcr_index];
                        *pcr = sha256([*pcr, digest].as_flattened());
                    }
                }
                TPM_ALG_SHA1 => {
                    let digest: [u8; 20] = take(&mut rest).ok_or("truncated SHA-1 digest")?;
                    if extends {
                        let pcr = &mut pcr_sha1[pcr_index];
                        *pcr = sha1([*pcr, digest].as_flattened());
                    }
                }
                other => return Err(format!("unsupported digest algorithm {other:#06x}")),
            }
        }

        let data_len: U32 = take(&mut rest).ok_or("truncated event data size")?;
        rest = rest
            .get(data_len.get() as usize..)
            .ok_or("truncated event data")?;
        event_count += 1;
    }

    Ok(ReplayedEventLog {
        algorithms,
        event_count,
        pcr_sha256,
        pcr_sha1,
        bytes_used: log.len() - rest.len(),
    })
}

/// Reads a `T` from the start of `bytes` and moves past it.
fn take<T: FromBytes>(bytes: &mut &[u8]) -> Option<T> {
    let (value, rest) = T::read_from_prefix(bytes).ok()?;
    *bytes = rest;
    Some(value)
}

/// Builds a valid pre-populated coreboot CBMEM `TPM2` crypto-agile event log
/// (including coreboot's 15-byte `CBT2` vendor area in the SpecID event and
/// fixed-size entries) with `events` `(pcr_index, event_type, sha256_digest, event_data)`.
pub fn build_prepopulated_tpm2_log(events: &[(u32, u32, [u8; 32], &[u8])]) -> Vec<u8> {
    let max_data = events.iter().map(|e| e.3.len()).max().unwrap_or(16).max(16);
    let entry_size = size_of::<Event2>()
        + size_of::<U16>() // digest algorithm
        + size_of::<[u8; 32]>()
        + size_of::<U32>() // data length
        + max_data;
    let entries = events.len() as u16;

    let spec = SpecIdEvent {
        signature: SPEC_ID_SIGNATURE,
        platform_class: U32::ZERO,
        version_minor: 0,
        version_major: 2,
        errata: 0,
        uintn_size: 2,
        algorithms: 1.into(),
    };
    let algorithm = AlgorithmSize {
        id: TPM_ALG_SHA256.into(),
        digest_len: 32.into(),
    };
    let vendor = CorebootVendorInfo {
        len: size_of::<CorebootVendorInfo>() as u8 - 1,
        _reserved: [0; 3],
        magic: *b"CBT2",
        max_entries: entries.max(16).into(),
        entries: entries.into(),
        entry_size: (entry_size as u32).into(),
    };
    let spec = [spec.as_bytes(), algorithm.as_bytes(), vendor.as_bytes()].concat();
    let header = LegacyEvent {
        pcr: U32::ZERO,
        kind: EV_NO_ACTION.into(),
        sha1: [0; 20],
        data_len: (spec.len() as u32).into(),
    };

    let mut out = [header.as_bytes(), &spec].concat();
    for &(pcr, kind, ref digest, data) in events {
        let event = Event2 {
            pcr: pcr.into(),
            kind: kind.into(),
            digests: 1.into(),
        };
        out.extend_from_slice(event.as_bytes());
        out.extend_from_slice(U16::new(TPM_ALG_SHA256).as_bytes());
        out.extend_from_slice(digest);
        out.extend_from_slice(U32::new(max_data as u32).as_bytes());
        out.extend_from_slice(data);
        out.resize(out.len() + (max_data - data.len()), 0);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prepopulated_log_replays_pcrs() {
        let d0 = sha256(b"coreboot verstage");
        let log = build_prepopulated_tpm2_log(&[(0, 0x0000_0008, d0, b"verstage")]);
        let replayed = replay_tcg2_event_log(&log).unwrap();
        assert_eq!(replayed.algorithms, vec![TPM_ALG_SHA256]);
        assert_eq!(replayed.event_count, 1);
        let mut combined = [0u8; 64];
        combined[32..].copy_from_slice(&d0);
        assert_eq!(replayed.pcr_sha256[0], sha256(&combined));
    }
}
