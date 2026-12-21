//! TCG2 crypto-agile event log replay verifier and ACPI `TPM2` log-area parser.

use super::engine::{PCR_COUNT, TPM_ALG_SHA1, TPM_ALG_SHA256, sha1, sha256};

/// Reads `(lasa, laml)` from an ACPI `TPM2` table in RAM and verifies its checksum.
pub fn parse_tpm2_log_area(ram: &[u8], tpm2_addr: u64) -> Option<(u64, u32)> {
    let base = usize::try_from(tpm2_addr).ok()?;
    let hdr_end = base.checked_add(76)?;
    let slice = ram.get(base..hdr_end)?;
    if &slice[0..4] != b"TPM2" {
        return None;
    }
    let len = u32::from_le_bytes(slice[4..8].try_into().ok()?) as usize;
    if len < 76 {
        return None;
    }
    let table_end = base.checked_add(len)?;
    let full = ram.get(base..table_end)?;
    if full.iter().fold(0u8, |a, &b| a.wrapping_add(b)) != 0 {
        return None;
    }
    let laml = u32::from_le_bytes(slice[64..68].try_into().ok()?);
    let lasa = u64::from_le_bytes(slice[68..76].try_into().ok()?);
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
    // 1. Legacy header wrapping SpecIdEvent: pcr(4) + type(4) + sha1(20) + data_size(4) = 32 bytes.
    if log.len() < 32 {
        return Err("event log shorter than SpecID header".into());
    }
    let spec_data_size = u32::from_le_bytes(log[28..32].try_into().unwrap()) as usize;
    if 32 + spec_data_size > log.len() {
        return Err("SpecID event truncated".into());
    }
    let spec_data = &log[32..32 + spec_data_size];
    if spec_data.len() < 28 || &spec_data[0..16] != b"Spec ID Event03\0" {
        return Err("invalid SpecID signature".into());
    }
    let alg_count = u32::from_le_bytes(spec_data[24..28].try_into().unwrap()) as usize;
    let alg_bytes = alg_count
        .checked_mul(4)
        .and_then(|n| 28usize.checked_add(n))
        .filter(|&end| end <= spec_data.len())
        .ok_or("SpecID algorithm list truncated")?;
    let mut algorithms = Vec::with_capacity(alg_count);
    for chunk in spec_data[28..alg_bytes].as_chunks::<4>().0 {
        algorithms.push(u16::from_le_bytes([chunk[0], chunk[1]]));
    }

    let mut pcr_sha256 = [[0u8; 32]; PCR_COUNT];
    let mut pcr_sha1 = [[0u8; 20]; PCR_COUNT];
    let mut event_count = 0usize;
    let mut pos = 32 + spec_data_size;

    while pos + 12 <= log.len() {
        // Zeroed tail marks end of used event log area.
        if log[pos..pos + 12].iter().all(|&b| b == 0) {
            break;
        }
        let pcr_index = u32::from_le_bytes(log[pos..pos + 4].try_into().unwrap()) as usize;
        let event_type = u32::from_le_bytes(log[pos + 4..pos + 8].try_into().unwrap());
        let digest_count = u32::from_le_bytes(log[pos + 8..pos + 12].try_into().unwrap()) as usize;
        pos += 12;

        if pcr_index >= PCR_COUNT {
            return Err(format!("invalid PCR index {pcr_index} at offset {pos}"));
        }

        for _ in 0..digest_count {
            if pos + 2 > log.len() {
                return Err("truncated digest algorithm".into());
            }
            let alg = u16::from_le_bytes([log[pos], log[pos + 1]]);
            pos += 2;
            match alg {
                TPM_ALG_SHA256 => {
                    if pos + 32 > log.len() {
                        return Err("truncated SHA-256 digest".into());
                    }
                    // EV_NO_ACTION (0x03) events are not extended into PCRs.
                    if event_type != 0x0000_0003 {
                        let mut combined = [0u8; 64];
                        combined[..32].copy_from_slice(&pcr_sha256[pcr_index]);
                        combined[32..].copy_from_slice(&log[pos..pos + 32]);
                        pcr_sha256[pcr_index] = sha256(&combined);
                    }
                    pos += 32;
                }
                TPM_ALG_SHA1 => {
                    if pos + 20 > log.len() {
                        return Err("truncated SHA-1 digest".into());
                    }
                    if event_type != 0x0000_0003 {
                        let mut combined = [0u8; 40];
                        combined[..20].copy_from_slice(&pcr_sha1[pcr_index]);
                        combined[20..].copy_from_slice(&log[pos..pos + 20]);
                        pcr_sha1[pcr_index] = sha1(&combined);
                    }
                    pos += 20;
                }
                other => return Err(format!("unsupported digest algorithm {other:#06x}")),
            }
        }

        if pos + 4 > log.len() {
            return Err("truncated event data size".into());
        }
        let data_size = u32::from_le_bytes(log[pos..pos + 4].try_into().unwrap()) as usize;
        pos += 4;
        if pos + data_size > log.len() {
            return Err("truncated event data".into());
        }
        pos += data_size;
        event_count += 1;
    }

    Ok(ReplayedEventLog {
        algorithms,
        event_count,
        pcr_sha256,
        pcr_sha1,
        bytes_used: pos,
    })
}

/// Builds a valid pre-populated coreboot CBMEM `TPM2` crypto-agile event log
/// (including coreboot's 15-byte `CBT2` vendor area in the SpecID event and
/// fixed-size entries) with `events` `(pcr_index, event_type, sha256_digest, event_data)`.
pub fn build_prepopulated_tpm2_log(events: &[(u32, u32, [u8; 32], &[u8])]) -> Vec<u8> {
    // Fixed entry size: pcr(4) + type(4) + digest_count(4) + alg(2) + sha256(32) + data_size(4) + data.
    let max_data = events.iter().map(|e| e.3.len()).max().unwrap_or(16).max(16);
    let entry_size = (50 + max_data) as u32;
    let num_entries = events.len() as u16;
    let max_entries = num_entries.max(16);

    let mut spec = Vec::new();
    spec.extend_from_slice(b"Spec ID Event03\0");
    spec.extend_from_slice(&0u32.to_le_bytes()); // platformClass = 0
    spec.extend_from_slice(&[0u8, 2, 0, 2]); // specVersionMinor=0, Major=2, Errata=0, uintnSize=2
    spec.extend_from_slice(&1u32.to_le_bytes()); // numberOfAlgorithms = 1 (SHA-256)
    spec.extend_from_slice(&TPM_ALG_SHA256.to_le_bytes());
    spec.extend_from_slice(&32u16.to_le_bytes());
    // Coreboot CBT2 15-byte vendor info: pad(3) + "CBT2"(4) + max_entries(2) + num_entries(2) + entry_size(4).
    spec.push(15);
    spec.extend_from_slice(&[0u8; 3]);
    spec.extend_from_slice(&0x3254_4243u32.to_le_bytes()); // "CBT2"
    spec.extend_from_slice(&max_entries.to_le_bytes());
    spec.extend_from_slice(&num_entries.to_le_bytes());
    spec.extend_from_slice(&entry_size.to_le_bytes());

    let mut out = Vec::new();
    out.extend_from_slice(&0u32.to_le_bytes()); // pcrIndex = 0
    out.extend_from_slice(&3u32.to_le_bytes()); // EV_NO_ACTION
    out.extend_from_slice(&[0u8; 20]); // SHA-1 zeros
    out.extend_from_slice(&(spec.len() as u32).to_le_bytes());
    out.extend_from_slice(&spec);

    for &(pcr, event_type, ref digest, data) in events {
        out.extend_from_slice(&pcr.to_le_bytes());
        out.extend_from_slice(&event_type.to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes()); // digestCount = 1
        out.extend_from_slice(&TPM_ALG_SHA256.to_le_bytes());
        out.extend_from_slice(digest);
        out.extend_from_slice(&(max_data as u32).to_le_bytes());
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
