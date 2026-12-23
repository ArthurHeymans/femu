//! ACPI table & AML support: `_PRT` reader for firmware interrupt verification,
//! plus AML combinators (`aml`).

pub mod aml;
pub(crate) mod table;

use femu_pci::Route;

/// One entry from an ACPI `_PRT` (PCI Routing Table) package.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PrtEntry {
    /// Device scope path, e.g. `PCI0` or `PCI0.RP01`.
    pub scope: String,
    /// `_ADR` of the owning device, if declared before or in the same scope.
    pub bridge_adr: Option<u32>,
    /// PCI device number (bits 31:16 of the `_PRT` address word).
    pub device: u8,
    /// Interrupt pin: 0 = INTA#, 1 = INTB#, 2 = INTC#, 3 = INTD#.
    pub pin: u8,
    /// Direct GSI in APIC mode (when Source is integer 0).
    pub gsi: Option<u32>,
    /// Link device name and source index in PIC mode.
    pub source: Option<(String, u32)>,
}

/// A disagreement between the chipset's programmed routing and ACPI `_PRT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RouteMismatch {
    MissingInAcpi { route: Route },
    GsiMismatch { route: Route, acpi_gsi: u32 },
}

/// Finds the RSDP in legacy BIOS memory (`0xE0000..0x100000`) and returns all
/// `_PRT` entries from the DSDT and any SSDTs.
pub fn read_prt_from_ram(ram: &[u8]) -> Option<Vec<PrtEntry>> {
    let mut entries = Vec::new();
    for table in table::system_tables(ram)? {
        let aml = match &table.header.signature {
            b"FACP" => table.dsdt(ram),
            b"SSDT" => Some(table),
            _ => None,
        };
        if let Some(aml) = aml {
            parse_aml_prt(aml.body, "", &mut entries);
        }
    }
    Some(entries)
}

/// Compares bus-0 hardware routes against root-bus `_PRT` entries (`PCI0`).
pub fn verify_root_routes(hw: &[Route], prt: &[PrtEntry]) -> Vec<RouteMismatch> {
    let mut mismatches = Vec::new();
    for &route in hw.iter().filter(|r| r.function.bus == 0) {
        let found = prt.iter().find(|entry| {
            entry.scope.ends_with("PCI0")
                && entry.device == route.function.device
                && entry.pin == route.pin
                && entry.gsi.is_some()
        });
        match found.and_then(|e| e.gsi) {
            None => mismatches.push(RouteMismatch::MissingInAcpi { route }),
            Some(acpi_gsi) if acpi_gsi != u32::from(route.gsi) => {
                mismatches.push(RouteMismatch::GsiMismatch { route, acpi_gsi });
            }
            Some(_) => {}
        }
    }
    mismatches
}

/// Scans an AML bytecode slice for `Scope`, `Device`, `Name("_ADR", ...)` and
/// `Name("_PRT", Package(...))` declarations.
pub fn parse_aml_prt(aml: &[u8], scope: &str, out: &mut Vec<PrtEntry>) {
    let mut pos = 0;
    let mut bridge_adr: Option<u32> = None;

    while pos < aml.len() {
        match aml[pos] {
            // ScopeOp (0x10)
            0x10 => {
                if let Some((body, next)) = parse_pkg(aml, pos + 1) {
                    if let Some((name, rest)) = parse_name_string(body) {
                        let child = join_scope(scope, &name);
                        parse_aml_prt(rest, &child, out);
                    }
                    pos = next;
                    continue;
                }
            }
            // ExtOpPrefix (0x5B) + DeviceOp (0x82)
            0x5b if aml.get(pos + 1) == Some(&0x82) => {
                if let Some((body, next)) = parse_pkg(aml, pos + 2) {
                    if let Some((name, rest)) = parse_name_string(body) {
                        let child = join_scope(scope, &name);
                        parse_aml_prt(rest, &child, out);
                    }
                    pos = next;
                    continue;
                }
            }
            // NameOp (0x08)
            0x08 => {
                if let Some((name, rest)) = parse_name_string(&aml[pos + 1..]) {
                    let consumed = aml.len() - pos - rest.len();
                    if name == "_ADR" {
                        if let Some((val, int_len)) = parse_integer(rest) {
                            bridge_adr = Some(val as u32);
                            pos += consumed + int_len;
                            continue;
                        }
                    } else if name == "_PRT"
                        && rest.first() == Some(&0x12)
                        && let Some((pkg_body, pkg_next)) = parse_pkg(rest, 1)
                    {
                        parse_prt_package(pkg_body, scope, bridge_adr, out);
                        pos += consumed + pkg_next;
                        continue;
                    }
                }
            }
            _ => {}
        }
        pos += 1;
    }
}

fn parse_prt_package(
    pkg_body: &[u8],
    scope: &str,
    bridge_adr: Option<u32>,
    out: &mut Vec<PrtEntry>,
) {
    // First byte of Package body is NumElements.
    if pkg_body.is_empty() {
        return;
    }
    let mut pos = 1;
    while pos < pkg_body.len() {
        if pkg_body[pos] != 0x12 {
            break;
        }
        let Some((elem_body, next)) = parse_pkg(pkg_body, pos + 1) else {
            break;
        };
        if elem_body.len() > 1 {
            let mut cur = &elem_body[1..]; // skip inner NumElements
            if let Some((adr, n1)) = parse_integer(cur) {
                cur = &cur[n1..];
                if let Some((pin, n2)) = parse_integer(cur) {
                    cur = &cur[n2..];
                    let (gsi, source) = if let Some((src_int, n3)) = parse_integer(cur) {
                        cur = &cur[n3..];
                        let idx = parse_integer(cur).map(|(v, _)| v as u32);
                        if src_int == 0 {
                            (idx, None)
                        } else {
                            (None, None)
                        }
                    } else if let Some((link, rest)) = parse_name_string(cur) {
                        let idx = parse_integer(rest).map(|(v, _)| v as u32).unwrap_or(0);
                        (None, Some((link, idx)))
                    } else {
                        (None, None)
                    };
                    out.push(PrtEntry {
                        scope: scope.to_owned(),
                        bridge_adr,
                        device: (adr >> 16) as u8,
                        pin: pin as u8,
                        gsi,
                        source,
                    });
                }
            }
        }
        pos = next;
    }
}

/// Parses an AML `PkgLength` starting at `at`, returning `(body, next_offset)`.
fn parse_pkg(bytes: &[u8], at: usize) -> Option<(&[u8], usize)> {
    let lead = *bytes.get(at)?;
    let follow = usize::from(lead >> 6);
    let (pkg_len, header_len) = if follow == 0 {
        (usize::from(lead & 0x3f), 1)
    } else {
        if at + 1 + follow > bytes.len() {
            return None;
        }
        let mut len = usize::from(lead & 0x0f);
        for i in 0..follow {
            len |= usize::from(bytes[at + 1 + i]) << (4 + 8 * i);
        }
        (len, 1 + follow)
    };
    let end = at.checked_add(pkg_len)?;
    if end > bytes.len() || pkg_len < header_len {
        return None;
    }
    Some((&bytes[at + header_len..end], end))
}

fn parse_integer(bytes: &[u8]) -> Option<(u64, usize)> {
    match *bytes.first()? {
        0x00 => Some((0, 1)),
        0x01 => Some((1, 1)),
        0x0a if bytes.len() >= 2 => Some((u64::from(bytes[1]), 2)),
        0x0b if bytes.len() >= 3 => Some((u64::from(u16::from_le_bytes([bytes[1], bytes[2]])), 3)),
        0x0c => Some((u32::from_le_bytes(*bytes[1..].first_chunk()?).into(), 5)),
        0x0e => Some((u64::from_le_bytes(*bytes[1..].first_chunk()?), 9)),
        _ => None,
    }
}

fn is_lead_name_char(b: u8) -> bool {
    b.is_ascii_uppercase() || b == b'_'
}

fn is_name_char(b: u8) -> bool {
    is_lead_name_char(b) || b.is_ascii_digit()
}

fn parse_name_seg(bytes: &[u8]) -> Option<(&str, &[u8])> {
    if bytes.len() < 4
        || !is_lead_name_char(bytes[0])
        || !bytes[1..4].iter().all(|&b| is_name_char(b))
    {
        return None;
    }
    let s = std::str::from_utf8(&bytes[..4]).ok()?;
    Some((s, &bytes[4..]))
}

fn parse_name_string(mut bytes: &[u8]) -> Option<(String, &[u8])> {
    let mut name = String::new();
    if bytes.first() == Some(&b'\\') {
        name.push('\\');
        bytes = &bytes[1..];
    } else {
        while bytes.first() == Some(&b'^') {
            name.push('^');
            bytes = &bytes[1..];
        }
    }
    match *bytes.first()? {
        0x00 => Some((name, &bytes[1..])),
        0x2e => {
            // DualNamePrefix
            let (a, rest) = parse_name_seg(&bytes[1..])?;
            let (b, rest) = parse_name_seg(rest)?;
            name.push_str(a);
            name.push('.');
            name.push_str(b);
            Some((name, rest))
        }
        0x2f => {
            // MultiNamePrefix
            let count = usize::from(*bytes.get(1)?);
            let mut rest = &bytes[2..];
            for i in 0..count {
                let (seg, next) = parse_name_seg(rest)?;
                if i > 0 {
                    name.push('.');
                }
                name.push_str(seg);
                rest = next;
            }
            Some((name, rest))
        }
        _ => {
            let (seg, rest) = parse_name_seg(bytes)?;
            name.push_str(seg);
            Some((name, rest))
        }
    }
}

fn join_scope(parent: &str, child: &str) -> String {
    if parent.is_empty() || child.starts_with('\\') {
        child.to_owned()
    } else {
        format!("{parent}.{child}")
    }
}
