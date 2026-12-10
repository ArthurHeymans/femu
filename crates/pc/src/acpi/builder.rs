//! Shared ACPI table builder (RSDP v2, XSDT, FADT, MADT, MCFG, TPM2, DSDT).

use std::ops::Range;

use femu_bus::{Device, Ram, Width};

/// Default physical address in legacy BIOS memory (`0xE0000`) for ACPI tables.
pub const DEFAULT_ACPI_BASE: u64 = 0x000e_0000;

/// FADT power-management register configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FadtConfig {
    pub pm1a_evt_blk: u32,
    pub pm1a_cnt_blk: u32,
    pub pm1_evt_len: u8,
    pub pm1_cnt_len: u8,
}

impl Default for FadtConfig {
    fn default() -> Self {
        Self {
            pm1a_evt_blk: 0x0400,
            pm1a_cnt_blk: 0x0404,
            pm1_evt_len: 4,
            pm1_cnt_len: 2,
        }
    }
}

/// MADT (`APIC`) interrupt controller configuration.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MadtConfig {
    pub local_apic_addr: u32,
    pub pcat_compat: bool,
    /// `(acpi_processor_uid, apic_id)` pairs for enabled Processor Local APIC entries.
    pub local_apics: Vec<(u8, u8)>,
    /// `(ioapic_id, address, gsi_base)` tuples for I/O APIC entries.
    pub io_apics: Vec<(u8, u32, u32)>,
}

impl Default for MadtConfig {
    fn default() -> Self {
        Self {
            local_apic_addr: 0xfee0_0000,
            pcat_compat: true,
            local_apics: vec![(0, 0)],
            io_apics: vec![(0, 0xfec0_0000, 0)],
        }
    }
}

/// One PCIe ECAM allocation entry in the `MCFG` table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct McfgEntry {
    pub base_address: u64,
    pub segment_group: u16,
    pub start_bus: u8,
    pub end_bus: u8,
}

/// `TPM2` ACPI table configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tpm2Config {
    pub platform_class: u16,
    pub control_area: u64,
    pub start_method: u32,
    /// Emit the 76-byte table with LAML/LASA event log fields (52 bytes if false).
    pub include_log_area: bool,
    /// Optional pre-populated `(lasa, laml)` event log area.
    pub log_area: Option<(u64, u32)>,
}

/// Extra raw SDT table to append to XSDT.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExtraTable {
    pub signature: [u8; 4],
    pub revision: u8,
    pub payload: Vec<u8>,
}

/// Addresses and reserved RAM range of installed ACPI tables.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InstalledAcpi {
    pub rsdp_addr: u64,
    pub xsdt_addr: u64,
    pub fadt_addr: u64,
    pub dsdt_addr: u64,
    pub madt_addr: Option<u64>,
    pub mcfg_addr: Option<u64>,
    pub tpm2_addr: Option<u64>,
    /// Contiguous physical range occupied by all installed ACPI tables, suitable
    /// for passing into [`crate::coreboot::CorebootConfig::reserved`].
    pub reserved: Range<u64>,
}

/// Builder for a self-consistent set of ACPI v2+ tables.
#[derive(Clone, Debug)]
pub struct AcpiTables {
    pub oem_id: [u8; 6],
    pub oem_table_id: [u8; 8],
    pub fadt: FadtConfig,
    pub madt: Option<MadtConfig>,
    pub mcfg: Vec<McfgEntry>,
    pub tpm2: Option<Tpm2Config>,
    pub dsdt_aml: Vec<u8>,
    pub extra_tables: Vec<ExtraTable>,
}

impl Default for AcpiTables {
    fn default() -> Self {
        Self {
            oem_id: *b"FEMU  ",
            oem_table_id: *b"FEMUTEST",
            fadt: FadtConfig::default(),
            madt: Some(MadtConfig::default()),
            mcfg: Vec::new(),
            tpm2: None,
            dsdt_aml: Vec::new(),
            extra_tables: Vec::new(),
        }
    }
}

impl AcpiTables {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_dsdt_aml(mut self, aml: Vec<u8>) -> Self {
        self.dsdt_aml = aml;
        self
    }

    pub fn with_madt(mut self, madt: Option<MadtConfig>) -> Self {
        self.madt = madt;
        self
    }

    pub fn with_mcfg(mut self, entries: Vec<McfgEntry>) -> Self {
        self.mcfg = entries;
        self
    }

    pub fn with_tpm2(mut self, tpm2: Tpm2Config) -> Self {
        self.tpm2 = Some(tpm2);
        self
    }

    pub fn with_extra_table(mut self, signature: [u8; 4], revision: u8, payload: Vec<u8>) -> Self {
        self.extra_tables.push(ExtraTable {
            signature,
            revision,
            payload,
        });
        self
    }

    /// Serializes all tables into a contiguous byte image anchored at `base_addr`.
    pub fn build(&self, base_addr: u64) -> (Vec<u8>, InstalledAcpi) {
        let dsdt = self.wrap_sdt(b"DSDT", 2, &self.dsdt_aml);
        let madt = self.madt.as_ref().map(|m| self.build_madt(m));
        let mcfg = (!self.mcfg.is_empty()).then(|| self.build_mcfg(&self.mcfg));
        let tpm2 = self.tpm2.map(|t| self.build_tpm2(t));
        let extras: Vec<Vec<u8>> = self
            .extra_tables
            .iter()
            .map(|t| self.wrap_sdt(&t.signature, t.revision, &t.payload))
            .collect();

        let xsdt_entry_count = 1
            + usize::from(madt.is_some())
            + usize::from(mcfg.is_some())
            + usize::from(tpm2.is_some())
            + extras.len();
        let xsdt_len = 36 + xsdt_entry_count * 8;
        let fadt_len = 276usize;

        let mut offset = 0usize;
        let rsdp_off = alloc_aligned(&mut offset, 36);
        let xsdt_off = alloc_aligned(&mut offset, xsdt_len);
        let fadt_off = alloc_aligned(&mut offset, fadt_len);
        let madt_off = madt.as_ref().map(|t| alloc_aligned(&mut offset, t.len()));
        let mcfg_off = mcfg.as_ref().map(|t| alloc_aligned(&mut offset, t.len()));
        let tpm2_off = tpm2.as_ref().map(|t| alloc_aligned(&mut offset, t.len()));
        let extra_offs: Vec<usize> = extras
            .iter()
            .map(|t| alloc_aligned(&mut offset, t.len()))
            .collect();
        let dsdt_off = alloc_aligned(&mut offset, dsdt.len());
        let total_len = align_up(offset, 16);

        let rsdp_addr = base_addr + rsdp_off as u64;
        let xsdt_addr = base_addr + xsdt_off as u64;
        let fadt_addr = base_addr + fadt_off as u64;
        let madt_addr = madt_off.map(|o| base_addr + o as u64);
        let mcfg_addr = mcfg_off.map(|o| base_addr + o as u64);
        let tpm2_addr = tpm2_off.map(|o| base_addr + o as u64);
        let dsdt_addr = base_addr + dsdt_off as u64;

        let fadt = self.build_fadt(dsdt_addr);

        let mut xsdt_entries = Vec::with_capacity(xsdt_entry_count);
        xsdt_entries.push(fadt_addr);
        if let Some(a) = madt_addr {
            xsdt_entries.push(a);
        }
        if let Some(a) = mcfg_addr {
            xsdt_entries.push(a);
        }
        if let Some(a) = tpm2_addr {
            xsdt_entries.push(a);
        }
        for &o in &extra_offs {
            xsdt_entries.push(base_addr + o as u64);
        }
        let xsdt = self.build_xsdt(&xsdt_entries);
        let rsdp = self.build_rsdp_v2(xsdt_addr);

        let mut image = vec![0u8; total_len];
        image[rsdp_off..rsdp_off + rsdp.len()].copy_from_slice(&rsdp);
        image[xsdt_off..xsdt_off + xsdt.len()].copy_from_slice(&xsdt);
        image[fadt_off..fadt_off + fadt.len()].copy_from_slice(&fadt);
        if let (Some(off), Some(bytes)) = (madt_off, &madt) {
            image[off..off + bytes.len()].copy_from_slice(bytes);
        }
        if let (Some(off), Some(bytes)) = (mcfg_off, &mcfg) {
            image[off..off + bytes.len()].copy_from_slice(bytes);
        }
        if let (Some(off), Some(bytes)) = (tpm2_off, &tpm2) {
            image[off..off + bytes.len()].copy_from_slice(bytes);
        }
        for (off, bytes) in extra_offs.iter().zip(&extras) {
            image[*off..*off + bytes.len()].copy_from_slice(bytes);
        }
        image[dsdt_off..dsdt_off + dsdt.len()].copy_from_slice(&dsdt);

        let installed = InstalledAcpi {
            rsdp_addr,
            xsdt_addr,
            fadt_addr,
            dsdt_addr,
            madt_addr,
            mcfg_addr,
            tpm2_addr,
            reserved: base_addr..base_addr + total_len as u64,
        };
        (image, installed)
    }

    /// Builds and installs all configured ACPI tables into guest `ram` at `base_addr`.
    pub fn install(&self, ram: &mut Ram, base_addr: u64) -> InstalledAcpi {
        let (image, installed) = self.build(base_addr);
        for (i, &b) in image.iter().enumerate() {
            ram.write(base_addr + i as u64, Width::B1, u64::from(b));
        }
        installed
    }

    fn wrap_sdt(&self, signature: &[u8; 4], revision: u8, payload: &[u8]) -> Vec<u8> {
        let total = 36 + payload.len();
        let mut table = vec![0u8; total];
        table[0..4].copy_from_slice(signature);
        table[4..8].copy_from_slice(&(total as u32).to_le_bytes());
        table[8] = revision;
        table[10..16].copy_from_slice(&self.oem_id);
        table[16..24].copy_from_slice(&self.oem_table_id);
        table[24..28].copy_from_slice(&1u32.to_le_bytes());
        table[28..32].copy_from_slice(b"FEMU");
        table[32..36].copy_from_slice(&1u32.to_le_bytes());
        table[36..].copy_from_slice(payload);
        table[9] = acpi_checksum(&table);
        table
    }

    fn build_rsdp_v2(&self, xsdt_addr: u64) -> [u8; 36] {
        let mut rsdp = [0u8; 36];
        rsdp[0..8].copy_from_slice(b"RSD PTR ");
        rsdp[9..15].copy_from_slice(&self.oem_id);
        rsdp[15] = 2; // ACPI 2.0+
        rsdp[20..24].copy_from_slice(&36u32.to_le_bytes());
        rsdp[24..32].copy_from_slice(&xsdt_addr.to_le_bytes());
        rsdp[8] = acpi_checksum(&rsdp[..20]);
        rsdp[32] = acpi_checksum(&rsdp);
        rsdp
    }

    fn build_xsdt(&self, entries: &[u64]) -> Vec<u8> {
        let mut payload = Vec::with_capacity(entries.len() * 8);
        for &addr in entries {
            payload.extend_from_slice(&addr.to_le_bytes());
        }
        self.wrap_sdt(b"XSDT", 1, &payload)
    }

    fn build_fadt(&self, dsdt_addr: u64) -> Vec<u8> {
        let mut payload = vec![0u8; 240];
        // Offset 40 in table = offset 4 in payload: 32-bit DSDT pointer
        payload[4..8].copy_from_slice(&(dsdt_addr as u32).to_le_bytes());
        // Offset 56 in table = offset 20 in payload: PM1a_EVT_BLK
        payload[20..24].copy_from_slice(&self.fadt.pm1a_evt_blk.to_le_bytes());
        // Offset 64 in table = offset 28 in payload: PM1a_CNT_BLK
        payload[28..32].copy_from_slice(&self.fadt.pm1a_cnt_blk.to_le_bytes());
        // Offset 88..90: PM1_EVT_LEN, PM1_CNT_LEN
        payload[52] = self.fadt.pm1_evt_len;
        payload[53] = self.fadt.pm1_cnt_len;
        // Offset 140 in table = offset 104 in payload: X_DSDT
        payload[104..112].copy_from_slice(&dsdt_addr.to_le_bytes());
        // Offset 148: X_PM1a_EVT_BLK (SystemIO = 1)
        write_gas(
            &mut payload[112..124],
            1,
            self.fadt.pm1_evt_len * 8,
            2,
            u64::from(self.fadt.pm1a_evt_blk),
        );
        // Offset 172: X_PM1a_CNT_BLK (SystemIO = 1)
        write_gas(
            &mut payload[136..148],
            1,
            self.fadt.pm1_cnt_len * 8,
            2,
            u64::from(self.fadt.pm1a_cnt_blk),
        );
        self.wrap_sdt(b"FACP", 6, &payload)
    }

    fn build_madt(&self, cfg: &MadtConfig) -> Vec<u8> {
        let mut payload = Vec::new();
        payload.extend_from_slice(&cfg.local_apic_addr.to_le_bytes());
        payload.extend_from_slice(&u32::from(cfg.pcat_compat).to_le_bytes());
        for &(uid, apic_id) in &cfg.local_apics {
            payload.extend_from_slice(&[0, 8, uid, apic_id, 1, 0, 0, 0]);
        }
        for &(id, addr, gsi_base) in &cfg.io_apics {
            payload.extend_from_slice(&[1, 12, id, 0]);
            payload.extend_from_slice(&addr.to_le_bytes());
            payload.extend_from_slice(&gsi_base.to_le_bytes());
        }
        self.wrap_sdt(b"APIC", 3, &payload)
    }

    fn build_mcfg(&self, entries: &[McfgEntry]) -> Vec<u8> {
        let mut payload = Vec::with_capacity(8 + entries.len() * 16);
        payload.extend_from_slice(&[0u8; 8]); // Reserved
        for entry in entries {
            payload.extend_from_slice(&entry.base_address.to_le_bytes());
            payload.extend_from_slice(&entry.segment_group.to_le_bytes());
            payload.push(entry.start_bus);
            payload.push(entry.end_bus);
            payload.extend_from_slice(&0u32.to_le_bytes()); // Reserved
        }
        self.wrap_sdt(b"MCFG", 1, &payload)
    }

    fn build_tpm2(&self, cfg: Tpm2Config) -> Vec<u8> {
        let payload_len = if cfg.include_log_area || cfg.log_area.is_some() {
            40 // 76 - 36
        } else {
            16 // 52 - 36
        };
        let mut payload = vec![0u8; payload_len];
        payload[0..2].copy_from_slice(&cfg.platform_class.to_le_bytes());
        payload[4..12].copy_from_slice(&cfg.control_area.to_le_bytes());
        payload[12..16].copy_from_slice(&cfg.start_method.to_le_bytes());
        if let Some((lasa, laml)) = cfg.log_area {
            // Table offset 64 = payload offset 28: LAML (u32), offset 68 = payload offset 32: LASA (u64)
            payload[28..32].copy_from_slice(&laml.to_le_bytes());
            payload[32..40].copy_from_slice(&lasa.to_le_bytes());
        }
        self.wrap_sdt(b"TPM2", 4, &payload)
    }
}

fn acpi_checksum(data: &[u8]) -> u8 {
    data.iter()
        .fold(0u8, |acc, &b| acc.wrapping_add(b))
        .wrapping_neg()
}

fn write_gas(buf: &mut [u8], space_id: u8, bit_width: u8, access_size: u8, address: u64) {
    buf[0] = space_id;
    buf[1] = bit_width;
    buf[2] = 0; // bit_offset
    buf[3] = access_size;
    buf[4..12].copy_from_slice(&address.to_le_bytes());
}

fn align_up(val: usize, align: usize) -> usize {
    (val + align - 1) & !(align - 1)
}

fn alloc_aligned(cursor: &mut usize, size: usize) -> usize {
    let off = align_up(*cursor, 16);
    *cursor = off + size;
    off
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::acpi::{aml, read_prt_from_ram};

    #[test]
    fn builds_valid_rsdp_xsdt_fadt_madt_mcfg_tpm2_and_dsdt() {
        let prt_entry = aml::package(&[
            &aml::integer(0x001d_ffff),
            &aml::integer(0),
            &aml::integer(0),
            &aml::integer(16),
        ]);
        let pci0 = aml::device(b"PCI0", &aml::name(b"_PRT", &aml::package(&[&prt_entry])));
        let i2c_dev = aml::device(
            b"TPAD",
            &aml::concat(&[
                &aml::name(b"_HID", &aml::string("PNP0C50")),
                &aml::name(b"_STA", &aml::integer(0x0f)),
                &aml::hid_i2c_dsm(0x0001),
                &aml::name(
                    b"_CRS",
                    &aml::crs(&[
                        &aml::i2c_serial_bus_v2(0x15, 400_000, "\\_SB.I2C0"),
                        &aml::gpio_int(7, true, true, "\\_SB.GPIO"),
                    ]),
                ),
            ]),
        );
        let dsdt_aml = aml::scope("\\_SB", &aml::concat(&[&pci0, &i2c_dev]));

        let mut ram = Ram::new(2 * 1024 * 1024);
        let installed = AcpiTables::new()
            .with_dsdt_aml(dsdt_aml)
            .with_mcfg(vec![McfgEntry {
                base_address: 0xe000_0000,
                segment_group: 0,
                start_bus: 0,
                end_bus: 255,
            }])
            .with_tpm2(Tpm2Config {
                platform_class: 0,
                control_area: 0xfed4_0040,
                start_method: 7,
                include_log_area: true,
                log_area: None,
            })
            .install(&mut ram, DEFAULT_ACPI_BASE);

        assert_eq!(installed.rsdp_addr, DEFAULT_ACPI_BASE);
        assert!(installed.madt_addr.is_some());
        assert!(installed.mcfg_addr.is_some());
        assert!(installed.tpm2_addr.is_some());
        assert!(installed.reserved.start == DEFAULT_ACPI_BASE);
        assert!(installed.reserved.end > DEFAULT_ACPI_BASE);

        // Round-trip through our own ACPI RSDP/XSDT/FADT/DSDT `_PRT` parser!
        let prt = read_prt_from_ram(ram.bytes().unwrap()).expect("RSDP + DSDT should parse");
        assert_eq!(prt.len(), 1);
        assert_eq!(prt[0].device, 0x1d);
        assert_eq!(prt[0].gsi, Some(16));
    }
}
