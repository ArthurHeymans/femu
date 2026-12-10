//! ACPI table & AML support: `_PRT` reader for firmware interrupt verification,
//! plus a shared ACPI table builder (`builder`) and AML combinators (`aml`).

pub mod aml;
pub mod builder;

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
    let rsdp = find_rsdp(ram)?;
    let tables = sdt_tables(ram, rsdp);
    let mut entries = Vec::new();
    for table in tables {
        match &table[0..4] {
            b"FACP" if table.len() >= 44 => {
                let dsdt_addr = if table.len() >= 148 {
                    let x = read_u64(table, 140);
                    if x != 0 {
                        x
                    } else {
                        u64::from(read_u32(table, 40))
                    }
                } else {
                    u64::from(read_u32(table, 40))
                };
                if let Some(dsdt) = read_table(ram, dsdt_addr) {
                    parse_aml_prt(&dsdt[36..], "", &mut entries);
                }
            }
            b"SSDT" if table.len() > 36 => {
                parse_aml_prt(&table[36..], "", &mut entries);
            }
            _ => {}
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

fn find_rsdp(ram: &[u8]) -> Option<usize> {
    let start = 0xe_0000usize;
    let end = ram.len().min(0x10_0000);
    if end <= start + 20 {
        return None;
    }
    for addr in (start..=end - 20).step_by(16) {
        if &ram[addr..addr + 8] == b"RSD PTR " && checksum(&ram[addr..addr + 20]) == 0 {
            return Some(addr);
        }
    }
    None
}

fn sdt_tables(ram: &[u8], rsdp: usize) -> Vec<&[u8]> {
    let revision = ram.get(rsdp + 15).copied().unwrap_or(0);
    let mut out = Vec::new();
    if revision >= 2 && rsdp + 36 <= ram.len() && checksum(&ram[rsdp..rsdp + 36]) == 0 {
        let xsdt_addr = read_u64(ram, rsdp + 24);
        if let Some(xsdt) = read_table(ram, xsdt_addr) {
            for off in (36..xsdt.len()).step_by(8) {
                if off + 8 <= xsdt.len()
                    && let Some(t) = read_table(ram, read_u64(xsdt, off))
                {
                    out.push(t);
                }
            }
            return out;
        }
    }
    let rsdt_addr = u64::from(read_u32(ram, rsdp + 16));
    if let Some(rsdt) = read_table(ram, rsdt_addr) {
        for off in (36..rsdt.len()).step_by(4) {
            if off + 4 <= rsdt.len()
                && let Some(t) = read_table(ram, u64::from(read_u32(rsdt, off)))
            {
                out.push(t);
            }
        }
    }
    out
}

fn read_table(ram: &[u8], addr: u64) -> Option<&[u8]> {
    let base = usize::try_from(addr).ok()?;
    if base.checked_add(36)? > ram.len() {
        return None;
    }
    let len = read_u32(ram, base + 4) as usize;
    if len < 36 || base.checked_add(len)? > ram.len() {
        return None;
    }
    let slice = &ram[base..base + len];
    (checksum(slice) == 0).then_some(slice)
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

fn read_u32(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

fn read_u64(bytes: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap())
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
        0x0c if bytes.len() >= 5 => Some((u64::from(read_u32(bytes, 1)), 5)),
        0x0e if bytes.len() >= 9 => Some((read_u64(bytes, 1), 9)),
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

#[cfg(test)]
mod tests {
    use femu_pci::Bdf;

    use super::*;

    fn aml_pkg(opcode: &[u8], body: &[u8]) -> Vec<u8> {
        let len = body.len() + 1;
        assert!(len < 64);
        let mut out = opcode.to_vec();
        out.push(len as u8);
        out.extend_from_slice(body);
        out
    }

    #[test]
    fn parses_device_prt_and_detects_mismatches() {
        // Build: Device(PCI0) { Name(_PRT, Package(
        //   Package(0x001DFFFF, 0, 0, 16),
        //   Package(0x001FFFFF, 0, 0, 23),
        // )) }
        let entry1 = aml_pkg(
            &[0x12],
            &[
                4, // 4 elements
                0x0c, 0xff, 0xff, 0x1d, 0x00, // 0x001DFFFF
                0x00, // INTA#
                0x00, // Source = 0 (APIC)
                0x0a, 16, // GSI 16
            ],
        );
        let entry2 = aml_pkg(
            &[0x12],
            &[
                4, 0x0c, 0xff, 0xff, 0x1f, 0x00, // 0x001FFFFF
                0x00, // INTA#
                0x00, // Source = 0 (APIC)
                0x0a, 23, // GSI 23
            ],
        );
        let mut prt_body = vec![2];
        prt_body.extend_from_slice(&entry1);
        prt_body.extend_from_slice(&entry2);
        let prt_pkg = aml_pkg(&[0x12], &prt_body);

        let mut dev_body = b"PCI0".to_vec();
        dev_body.push(0x08); // NameOp
        dev_body.extend_from_slice(b"_PRT");
        dev_body.extend_from_slice(&prt_pkg);
        let aml = aml_pkg(&[0x5b, 0x82], &dev_body);

        let mut entries = Vec::new();
        parse_aml_prt(&aml, "", &mut entries);
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].device, 0x1d);
        assert_eq!(entries[0].gsi, Some(16));
        assert_eq!(entries[1].device, 0x1f);
        assert_eq!(entries[1].gsi, Some(23));

        let ok_routes = [
            Route {
                function: Bdf::new(0, 0x1d, 0),
                pin: 0,
                pirq: 0,
                gsi: 16,
                pic_irq: None,
            },
            Route {
                function: Bdf::new(0, 0x1f, 3),
                pin: 0,
                pirq: 7,
                gsi: 23,
                pic_irq: None,
            },
        ];
        assert!(verify_root_routes(&ok_routes, &entries).is_empty());

        let bad_routes = [Route {
            function: Bdf::new(0, 0x1d, 0),
            pin: 0,
            pirq: 1,
            gsi: 17,
            pic_irq: None,
        }];
        assert_eq!(
            verify_root_routes(&bad_routes, &entries),
            vec![RouteMismatch::GsiMismatch {
                route: bad_routes[0],
                acpi_gsi: 16,
            }]
        );
    }
}
