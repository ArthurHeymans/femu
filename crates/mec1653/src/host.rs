//! Native MEC1653/MEC1632 host-interface peripheral models:
//! - ACPI Embedded Controller Channel 0 (EC0: `0xff0900..=0xff0908`, BAR `0xff336c`, GIRQ20:4..5)
//! - 8042 Emulated Keyboard Controller (KBC: `0xff0500..=0xff0514`, BAR `0xff3368`, GIRQ19:0..1)
//! - Keyboard Scan Matrix Controller (KSC: `0xf02004..=0xf02014`, GIRQ18:16)
//!
//! Register layouts follow Microchip MEC1632 DS00001592B Chapters 5, 9, 10, 17, and 38,
//! cross-checked against `mec1653-pac` and `mec1653-hal`.
//!
//! This module models only hardware registers, LPC I/O BAR decoding, passive matrix wiring,
//! and edge-triggered GIRQ outputs. It never answers host commands on behalf of firmware.

mod bar {
    use tock_registers::{LocalRegisterCopy, register_bitfields};

    register_bitfields![u32,
        LPC_BAR [
            MASK OFFSET(0) NUMBITS(7) [],
            RSVD7 OFFSET(7) NUMBITS(1) [],
            FRAME OFFSET(8) NUMBITS(6) [],
            RSVD14 OFFSET(14) NUMBITS(1) [],
            VALID OFFSET(15) NUMBITS(1) [],
            HOST_ADDR OFFSET(16) NUMBITS(16) [],
        ]
    ];

    /// MEC1632 32-bit LPC I/O Base Address Register (DS00001592B Table 5-5 & 5-6).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct LpcIoBar {
        base: u16,
        valid: bool,
        frame: u8,
        mask: u8,
        mask_writable: u8,
    }

    impl LpcIoBar {
        pub const fn new(
            default_base: u16,
            frame: u8,
            default_mask: u8,
            mask_writable: u8,
        ) -> Self {
            Self {
                base: default_base,
                valid: false,
                frame,
                mask: default_mask,
                mask_writable,
            }
        }

        pub const fn is_open(&self) -> bool {
            self.valid
        }

        pub fn read_u32(&self) -> u32 {
            (LPC_BAR::HOST_ADDR.val(u32::from(self.base))
                + LPC_BAR::VALID.val(u32::from(self.valid))
                + LPC_BAR::FRAME.val(u32::from(self.frame))
                + LPC_BAR::MASK.val(u32::from(self.mask)))
            .value
        }

        /// Update writable fields (`HOST_ADDRESS`, `VALID`, and device-programmable `MASK` bits).
        ///
        /// Hardware `FRAME` bits are read-only; firmware commonly writes `0` in `[13:8]`
        /// (for example `0x0062_8004` / `0x0060_8004`) or writes back the fixed frame ID.
        /// Any other non-zero frame value, reserved bit, or unwritable mask bit is rejected.
        pub fn write_u32(&mut self, value: u32) -> bool {
            let reg = LocalRegisterCopy::<u32, LPC_BAR::Register>::new(value);
            if reg.is_set(LPC_BAR::RSVD7) || reg.is_set(LPC_BAR::RSVD14) {
                return false;
            }
            let mask = u8::try_from(reg.read(LPC_BAR::MASK)).expect("7-bit mask");
            if (mask & !self.mask_writable) != 0 {
                return false;
            }
            let written_frame = u8::try_from(reg.read(LPC_BAR::FRAME)).expect("6-bit frame");
            if written_frame != 0 && written_frame != self.frame {
                return false;
            }
            self.base = u16::try_from(reg.read(LPC_BAR::HOST_ADDR)).expect("16-bit host addr");
            self.valid = reg.is_set(LPC_BAR::VALID);
            self.mask = mask & self.mask_writable;
            true
        }

        /// Match an LPC I/O port per DS00001592B §5.6.3:
        /// `(port & !mask) == (base & !mask) && valid`, returning `port & mask` as offset.
        pub const fn match_port(&self, port: u16) -> Option<u8> {
            if !self.valid {
                return None;
            }
            let mask = self.mask as u16;
            if (port & !mask) == (self.base & !mask) {
                Some((port & mask) as u8)
            } else {
                None
            }
        }
    }
}

/// Distinguishes host writes to the data port (`CMD/C_D = 0`) vs command port (`CMD/C_D = 1`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum HostWriteKind {
    #[default]
    Data,
    Command,
}

/// Pending edge-triggered GIRQ masks for GIRQ18, GIRQ19, and GIRQ20.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct IrqEdges {
    girq18: u32,
    girq19: u32,
    girq20: u32,
}

impl IrqEdges {
    const GIRQ18_KEYSCAN: u32 = 1 << 16;
    const GIRQ19_KBD_OBF: u32 = 1 << 0;
    const GIRQ19_KBD_IBF: u32 = 1 << 1;

    fn raise_ksc(&mut self) {
        self.girq18 |= Self::GIRQ18_KEYSCAN;
    }

    fn raise_kbc_obf_cleared(&mut self) {
        self.girq19 |= Self::GIRQ19_KBD_OBF;
    }

    fn take(&mut self) -> [u32; 3] {
        let out = [self.girq18, self.girq19, self.girq20];
        self.girq18 = 0;
        self.girq19 = 0;
        self.girq20 = 0;
        out
    }
}

mod acpi_ec {
    use super::bar::LpcIoBar;
    use super::{HostWriteKind, IrqEdges};

    /// EC-side registers of channel 0; each channel has its own 1 KiB frame.
    const BASE: u32 = 0x00ff_0900;
    const OUTPUT: u32 = 0x0;
    const STATUS: u32 = 0x4;
    const BYTE_CONTROL: u32 = 0x5;
    const INPUT: u32 = 0x8;
    const BARS: u32 = 0x00ff_336c;

    /// An ACPI EC channel (DS00001592B Table 4-2).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Channel {
        Ec0,
        Ec1,
        Ec2,
        Ec3,
    }

    /// A channel register as the EC addresses it.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Register {
        Output,
        Status,
        ByteControl,
        Input,
        Bar,
    }

    impl Channel {
        pub const ALL: [Self; 4] = [Self::Ec0, Self::Ec1, Self::Ec2, Self::Ec3];

        pub fn decode(addr: u32) -> Option<(Self, Register)> {
            Self::ALL.into_iter().enumerate().find_map(|(i, channel)| {
                let i = i as u32;
                if addr == BARS + 4 * i {
                    return Some((channel, Register::Bar));
                }
                let register = match addr.checked_sub(BASE + 0x400 * i)? {
                    OUTPUT => Register::Output,
                    STATUS => Register::Status,
                    BYTE_CONTROL => Register::ByteControl,
                    INPUT => Register::Input,
                    _ => return None,
                };
                Some((channel, register))
            })
        }

        /// GIRQ20 (OBF, IBF) source bits (Table 17-57).
        ///
        /// IBF is a level. OBF is modeled as an edge when the host empties
        /// it, unlike the inverted level of the sibling's Table 9-2: stock
        /// enables it before its first output and would never leave it.
        const fn irqs(self) -> (u32, u32) {
            match self {
                Self::Ec0 => (1 << 4, 1 << 5),
                Self::Ec1 => (1 << 2, 1 << 3),
                Self::Ec2 => (1 << 0, 1 << 1),
                Self::Ec3 => (1 << 6, 1 << 7),
            }
        }

        const fn bar(self) -> LpcIoBar {
            match self {
                // Table 5-6 Note 5-1: LDN 2h default 0x0062_0204, mask[3:0] writable.
                Self::Ec0 => LpcIoBar::new(0x0062, 0x02, 0x04, 0x0f),
                // Stock writes masks 4 and 7.
                Self::Ec1 => LpcIoBar::new(0x0062, 0x03, 0x07, 0x07),
                Self::Ec2 => LpcIoBar::new(0x0062, 0x04, 0x07, 0x07),
                Self::Ec3 => LpcIoBar::new(0x0062, 0x05, 0x07, 0x07),
            }
        }

        pub const fn port_label(self, command: bool) -> &'static str {
            match (self, command) {
                (Self::Ec0, false) => "ec0_data",
                (Self::Ec0, true) => "ec0_cmd",
                (Self::Ec1, false) => "ec1_data",
                (Self::Ec1, true) => "ec1_cmd",
                (Self::Ec2, false) => "ec2_data",
                (Self::Ec2, true) => "ec2_cmd",
                (Self::Ec3, false) => "ec3_data",
                (Self::Ec3, true) => "ec3_cmd",
            }
        }
    }

    const STAT_OBF: u8 = 1 << 0;
    const STAT_IBF: u8 = 1 << 1;
    const STAT_CMD: u8 = 1 << 3;
    /// Software-writable status bits: UD7 (7), SMI_EVT (6), SCI_EVT (5), BURST (4), UD2 (2).
    const STAT_SW_MASK: u8 = 0xf4;

    /// ACPI Embedded Controller channel (DS00001592B Chapter 9), in byte
    /// mode: the upper bytes of a four-byte transfer are not modeled.
    #[derive(Clone, Debug)]
    pub struct AcpiEc {
        channel: Channel,
        /// Byte Control: bit 0, Four Byte Access.
        four_byte: bool,
        bar: LpcIoBar,
        /// Pending EC -> Host byte (`Some` iff OBF = 1).
        ec_to_host: Option<u8>,
        /// Last byte written to `EC2OS_DATA_B0` (retained for EC readback without side effects).
        last_output: u8,
        /// Pending Host -> EC byte (`Some` iff IBF = 1).
        host_to_ec: Option<u8>,
        /// Preserved across EC input reads until the next host data or command write.
        last_write_kind: HostWriteKind,
        /// Guest-controlled software status flags (including `SCI_EVT`, `SMI_EVT`, `BURST`).
        sw_status: u8,
    }

    impl AcpiEc {
        pub const fn new(channel: Channel) -> Self {
            Self {
                channel,
                four_byte: false,
                bar: channel.bar(),
                ec_to_host: None,
                last_output: 0,
                host_to_ec: None,
                last_write_kind: HostWriteKind::Data,
                sw_status: 0,
            }
        }
    }

    impl AcpiEc {
        pub const fn input_irq(&self) -> u32 {
            if self.host_to_ec.is_some() {
                self.channel.irqs().1
            } else {
                0
            }
        }

        pub const fn channel(&self) -> Channel {
            self.channel
        }

        pub(super) fn pltrst(&self) -> Self {
            Self {
                bar: self.bar,
                four_byte: self.four_byte,
                ..Self::new(self.channel)
            }
        }
        pub const fn is_ready(&self) -> bool {
            self.bar.is_open()
        }

        pub const fn match_port(&self, port: u16) -> Option<u8> {
            self.bar.match_port(port)
        }

        pub fn status(&self) -> u8 {
            let mut s = self.sw_status & STAT_SW_MASK;
            if matches!(self.last_write_kind, HostWriteKind::Command) {
                s |= STAT_CMD;
            }
            if self.host_to_ec.is_some() {
                s |= STAT_IBF;
            }
            if self.ec_to_host.is_some() {
                s |= STAT_OBF;
            }
            s
        }

        pub fn mmio_read(&mut self, register: Register, size: u8) -> Option<u32> {
            match (register, size) {
                (Register::Bar, 4) => Some(self.bar.read_u32()),
                (Register::Output, 1) => Some(u32::from(self.last_output)),
                (Register::Status, 1) => Some(u32::from(self.status())),
                (Register::ByteControl, 1) => Some(self.four_byte.into()),
                (Register::Input, 1) => {
                    // Reject reading OS2EC when IBF is clear; clears IBF while preserving CMD.
                    let byte = self.host_to_ec.take()?;
                    Some(u32::from(byte))
                }
                _ => None,
            }
        }

        pub fn mmio_write(&mut self, register: Register, size: u8, value: u32) -> bool {
            match (register, size) {
                (Register::Bar, 4) => self.bar.write_u32(value),
                (Register::Output, 1) => {
                    if self.ec_to_host.is_some() {
                        return false;
                    }
                    let byte = value as u8;
                    self.last_output = byte;
                    self.ec_to_host = Some(byte);
                    true
                }
                (Register::ByteControl, 1) if value <= 1 => {
                    self.four_byte = value == 1;
                    true
                }
                (Register::Status, 1) => {
                    // Hardware bits (CMD, IBF, OBF) are read-only to the EC; SCI_EVT et al. are R/W.
                    self.sw_status = (value as u8) & STAT_SW_MASK;
                    true
                }
                _ => false,
            }
        }

        pub fn host_inb(&mut self, offset: u8, irqs: &mut IrqEdges) -> Option<u8> {
            match offset {
                // Byte 3 ends a four-byte transfer, which is not modeled.
                0x00 if self.four_byte => None,
                0x00 => match self.ec_to_host.take() {
                    Some(byte) => {
                        irqs.girq20 |= self.channel.irqs().0;
                        Some(byte)
                    }
                    // guess: returns the latched output byte on empty-OBF reads without raising an IRQ
                    // (no DS00001592B section cited; avoids rejecting firmware polling reads).
                    None => Some(self.last_output),
                },
                0x04 => Some(self.status()),
                _ => None,
            }
        }

        pub fn host_outb(&mut self, offset: u8, value: u8) -> bool {
            let kind = match offset {
                0x00 => HostWriteKind::Data,
                0x04 => HostWriteKind::Command,
                _ => return false,
            };
            let unsupported = self.four_byte && matches!(kind, HostWriteKind::Data);
            if self.host_to_ec.is_some() || unsupported {
                return false;
            }
            self.host_to_ec = Some(value);
            self.last_write_kind = kind;
            true
        }
    }
}

use acpi_ec::{AcpiEc, Channel};

mod kbc {
    use super::bar::LpcIoBar;
    use super::{HostWriteKind, IrqEdges};

    pub const ADDR_DATA: u32 = 0x00ff_0500;
    pub const ADDR_STATUS: u32 = 0x00ff_0504;
    pub const ADDR_CTRL: u32 = 0x00ff_0508;
    pub const ADDR_AUX_DATA: u32 = 0x00ff_050c;
    pub const ADDR_PCOBF: u32 = 0x00ff_0514;
    pub const ADDR_BAR: u32 = 0x00ff_3368;
    /// Activate (Table 5-12).
    pub const ADDR_ACTIVATE: u32 = 0x00ff_0730;

    const STAT_OBF: u8 = 1 << 0;
    const STAT_IBF: u8 = 1 << 1;
    const STAT_CD: u8 = 1 << 3;
    const STAT_AUXOBF: u8 = 1 << 5;
    /// Software-writable status bits when `AUXH = 0`: bits 7, 6, 5, 4, 2.
    const STAT_SW_MASK_NO_AUXH: u8 = 0xf4;
    /// Software-writable status bits when `AUXH = 1`: bits 7, 6, 4, 2 (bit 5 is hardware `AUXOBF`).
    const STAT_SW_MASK_AUXH: u8 = 0xd4;

    use tock_registers::{LocalRegisterCopy, register_bitfields};

    register_bitfields![u8,
        KBC_CTRL [
            PCOBFEN OFFSET(2) NUMBITS(1) [],
            OBFEN OFFSET(5) NUMBITS(1) [],
            AUXH OFFSET(7) NUMBITS(1) [],
        ]
    ];

    /// Typed wrapper for MEC1632 Keyboard Control Register (`0xff0508`, Table 10-13).
    #[derive(Clone, Copy, Debug)]
    struct KbcControl(LocalRegisterCopy<u8, KBC_CTRL::Register>);

    impl Default for KbcControl {
        fn default() -> Self {
            Self::new(0)
        }
    }

    impl KbcControl {
        const fn new(raw: u8) -> Self {
            Self(LocalRegisterCopy::new(raw))
        }

        fn raw(self) -> u8 {
            self.0.get()
        }

        fn auxh(self) -> bool {
            self.0.is_set(KBC_CTRL::AUXH)
        }

        fn obfen(self) -> bool {
            self.0.is_set(KBC_CTRL::OBFEN)
        }

        fn pcobfen(self) -> bool {
            self.0.is_set(KBC_CTRL::PCOBFEN)
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    enum OutputSource {
        #[default]
        Keyboard,
        Aux,
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    enum OutputBuffer {
        #[default]
        Empty,
        Keyboard(u8),
        Aux(u8),
    }

    impl OutputBuffer {
        const fn is_full(self) -> bool {
            !matches!(self, Self::Empty)
        }

        const fn is_keyboard(self) -> bool {
            matches!(self, Self::Keyboard(_))
        }

        const fn is_aux(self) -> bool {
            matches!(self, Self::Aux(_))
        }

        fn take(&mut self) -> Option<u8> {
            match core::mem::replace(self, Self::Empty) {
                Self::Empty => None,
                Self::Keyboard(byte) | Self::Aux(byte) => Some(byte),
            }
        }
    }

    /// 8042 Emulated Keyboard Controller (LDN 1h, DS00001592B Chapter 10).
    #[derive(Clone, Debug)]
    pub struct Kbc {
        bar: LpcIoBar,
        /// Pending EC -> Host byte and hardware KIRQ/MIRQ source (`Empty` iff OBF = 0).
        ec_to_host: OutputBuffer,
        /// Last byte written to `KBC_DATA` or `AUX_DATA` (returned on empty-`OBF` reads).
        last_output: u8,
        /// Pending Host -> EC byte (`Some` iff IBF = 1).
        host_to_ec: Option<u8>,
        /// Preserved across EC input reads until the next host data or command write.
        last_write_kind: HostWriteKind,
        /// Software-controlled status bits (`UD`, `UD1`, and bit 5 when `AUXH = 0`).
        sw_status: u8,
        /// Sticky hardware `AUXOBF` status bit (DS00001592B §10.8.3: Aux on `0xff050c`, Keyboard on `0xff0500`).
        last_output_source: OutputSource,
        /// Firmware `PCOBF` latch at `0xff0514` bit 0 (selected onto KIRQ when `PCOBFEN = 1`).
        pcobf_fw: bool,
        ctrl: KbcControl,
        /// Powered (§5.9.1).
        active: bool,
    }

    impl Default for Kbc {
        fn default() -> Self {
            Self {
                // DS00001592B Table 5-6: LDN 1h default 0x0060_0104, mask[6:0] writable.
                bar: LpcIoBar::new(0x0060, 0x01, 0x04, 0x7f),
                ec_to_host: OutputBuffer::Empty,
                last_output: 0,
                host_to_ec: None,
                last_write_kind: HostWriteKind::Data,
                sw_status: 0,
                last_output_source: OutputSource::Keyboard,
                pcobf_fw: false,
                ctrl: KbcControl::default(),
                active: false,
            }
        }
    }

    impl Kbc {
        pub(super) fn pltrst(&self) -> Self {
            Self {
                bar: self.bar,
                ctrl: self.ctrl,
                active: self.active,
                ..Self::default()
            }
        }

        pub const fn input_full(&self) -> bool {
            self.host_to_ec.is_some()
        }

        pub const fn is_ready(&self) -> bool {
            self.active && self.bar.is_open()
        }

        pub const fn match_port(&self, port: u16) -> Option<u8> {
            if self.active {
                self.bar.match_port(port)
            } else {
                None
            }
        }

        /// Live host-side KIRQ (IRQ1) and MIRQ (IRQ12) levels per Tables 10-11 & 10-12.
        pub fn host_irqs(&self) -> (bool, bool) {
            if !self.active || !self.ctrl.obfen() {
                return (false, false);
            }
            let kirq = if self.ctrl.pcobfen() {
                self.pcobf_fw
            } else {
                self.ec_to_host.is_keyboard()
            };
            let mirq = self.ec_to_host.is_aux();
            (kirq, mirq)
        }

        pub fn status(&self) -> u8 {
            let mut s = if self.ctrl.auxh() {
                (self.sw_status & STAT_SW_MASK_AUXH)
                    | if matches!(self.last_output_source, OutputSource::Aux) {
                        STAT_AUXOBF
                    } else {
                        0
                    }
            } else {
                self.sw_status & STAT_SW_MASK_NO_AUXH
            };
            if matches!(self.last_write_kind, HostWriteKind::Command) {
                s |= STAT_CD;
            }
            if self.host_to_ec.is_some() {
                s |= STAT_IBF;
            }
            if self.ec_to_host.is_full() {
                s |= STAT_OBF;
            }
            s
        }

        pub fn mmio_read(&mut self, addr: u32, size: u8) -> Option<u32> {
            if addr == ADDR_BAR {
                return (size == 4).then(|| self.bar.read_u32());
            }
            if addr == ADDR_ACTIVATE {
                return (size == 1).then_some(self.active.into());
            }
            if size != 1 || !self.is_ready() {
                return None;
            }
            match addr {
                ADDR_DATA => {
                    // Reject empty IBF read; clears IBF while preserving C/D.
                    let byte = self.host_to_ec.take()?;
                    Some(u32::from(byte))
                }
                ADDR_STATUS => Some(u32::from(self.status())),
                ADDR_CTRL => Some(u32::from(self.ctrl.raw())),
                ADDR_PCOBF => {
                    // DS00001592B §10.9.1: reflects firmware latch if PCOBFEN=1, else HW PCOBF.
                    let bit = if self.ctrl.pcobfen() {
                        self.pcobf_fw
                    } else {
                        self.ec_to_host.is_keyboard()
                    };
                    Some(u32::from(bit))
                }
                _ => None,
            }
        }

        pub fn mmio_write(&mut self, addr: u32, size: u8, value: u32) -> bool {
            if addr == ADDR_BAR {
                return size == 4 && self.bar.write_u32(value);
            }
            if addr == ADDR_ACTIVATE {
                let valid = size == 1 && value <= 1;
                if valid {
                    self.active = value == 1;
                }
                return valid;
            }
            if size != 1 || !self.is_ready() {
                return false;
            }
            match addr {
                ADDR_DATA => self.write_output(value as u8, OutputSource::Keyboard),
                ADDR_AUX_DATA => self.write_output(value as u8, OutputSource::Aux),
                ADDR_STATUS => {
                    let mask = if self.ctrl.auxh() {
                        STAT_SW_MASK_AUXH
                    } else {
                        STAT_SW_MASK_NO_AUXH
                    };
                    self.sw_status = (self.sw_status & !mask) | ((value as u8) & mask);
                    true
                }
                ADDR_CTRL => {
                    self.ctrl = KbcControl::new(value as u8);
                    true
                }
                ADDR_PCOBF => {
                    self.pcobf_fw = (value & 1) != 0;
                    true
                }
                _ => false,
            }
        }

        fn write_output(&mut self, byte: u8, source: OutputSource) -> bool {
            if self.ec_to_host.is_full() {
                return false;
            }
            self.last_output = byte;
            self.last_output_source = source;
            self.ec_to_host = match source {
                OutputSource::Keyboard => OutputBuffer::Keyboard(byte),
                OutputSource::Aux => OutputBuffer::Aux(byte),
            };
            true
        }

        pub fn host_inb(&mut self, offset: u8, irqs: &mut IrqEdges) -> Option<u8> {
            match offset {
                0x00 => match self.ec_to_host.take() {
                    Some(byte) => {
                        irqs.raise_kbc_obf_cleared();
                        Some(byte)
                    }
                    // guess: returns the latched output byte on empty-OBF reads without raising an IRQ
                    // (no DS00001592B section cited; avoids rejecting firmware polling reads).
                    None => Some(self.last_output),
                },
                0x04 => Some(self.status()),
                _ => None,
            }
        }

        pub fn host_outb(&mut self, offset: u8, value: u8) -> bool {
            let kind = match offset {
                0x00 => HostWriteKind::Data,
                0x04 => HostWriteKind::Command,
                _ => return false,
            };
            if self.host_to_ec.is_some() {
                return false;
            }
            self.host_to_ec = Some(value);
            self.last_write_kind = kind;
            true
        }
    }
}

mod ksc {
    use super::IrqEdges;

    pub const ADDR_KSO_SEL: u32 = 0x00f0_2004;
    pub const ADDR_KSI_IN: u32 = 0x00f0_2008;
    pub const ADDR_KSI_STATUS: u32 = 0x00f0_200c;
    pub const ADDR_KSI_IEN: u32 = 0x00f0_2010;
    pub const ADDR_EXT_CTRL: u32 = 0x00f0_2014;

    const KSO_COUNT: usize = 18;
    const KSO_ALL_MASK: u32 = (1u32 << KSO_COUNT) - 1;
    const KSI_COUNT: u8 = 8;
    /// Coordinate convention shared with T480 stock and integrated tests for GPIO161 (`-HOTKEY`).
    const EXTRA_GPIO161_COL: u8 = 15;
    const EXTRA_GPIO161_ROW: u8 = 15;

    use tock_registers::{LocalRegisterCopy, register_bitfields};

    register_bitfields![u8,
        KSO_SEL [
            SEL OFFSET(0) NUMBITS(5) [],
            ALL OFFSET(5) NUMBITS(1) [],
            KSEN OFFSET(6) NUMBITS(1) [],
            INVERT OFFSET(7) NUMBITS(1) [],
        ]
    ];

    /// Typed wrapper for MEC1632 KSO Select Register (`0xf02004`, Table 38-5 & 38-7).
    #[derive(Clone, Copy, Debug)]
    struct KsoSelect(LocalRegisterCopy<u8, KSO_SEL::Register>);

    impl KsoSelect {
        /// VTR POR default (`0x40`): `KSEN = 1` (all KSO output buffers disabled/tri-stated).
        const POR: Self = Self(LocalRegisterCopy::new(
            KSO_SEL::KSEN.mask << KSO_SEL::KSEN.shift,
        ));

        const fn new(raw: u8) -> Self {
            Self(LocalRegisterCopy::new(raw))
        }

        fn raw(self) -> u8 {
            self.0.get()
        }

        /// Bitmask of `KSO[17:0]` outputs actively driven low per DS00001592B Table 38-7.
        fn driven_low_mask(self) -> u32 {
            if self.0.is_set(KSO_SEL::KSEN) {
                return 0;
            }
            let invert = self.0.is_set(KSO_SEL::INVERT);
            if self.0.is_set(KSO_SEL::ALL) {
                return if invert { 0 } else { KSO_ALL_MASK };
            }
            let sel = usize::from(self.0.read(KSO_SEL::SEL));
            if sel < KSO_COUNT {
                let bit = 1u32 << sel;
                if invert { KSO_ALL_MASK & !bit } else { bit }
            } else if invert {
                KSO_ALL_MASK
            } else {
                0
            }
        }
    }

    /// MEC1632 Keyboard Scan Matrix Controller (LDN 8h, DS00001592B Chapter 38)
    /// plus T480 extra-key GPIO bank 14 (`0xf0c70e`).
    #[derive(Clone, Debug)]
    pub struct Ksc {
        kso_sel: KsoSelect,
        ksi_status: u8,
        ksi_ien: u8,
        ext_ctrl: u8,
        /// Active-high pressed switch state per KSO column (`matrix[col] & (1 << row)`).
        matrix: [u8; KSO_COUNT],
        /// T480 passive diode-less membrane by default (`false`); `true` disables sneak paths.
        diodes: bool,
        /// Lines whose pins are on their key scan function.
        kso_mux: u32,
        ksi_mux: u8,
        /// Active-low GPIO161 (`-HOTKEY`) pressed state.
        extra_gpio161_down: bool,
        /// Last observed active-low `KSI[7:0]` bus level for falling-edge detection.
        prev_ksi: u8,
        /// Current asserted level of `KSC_INT` (`(ksi_status & ksi_ien) != 0`) for GIRQ18 edge.
        irq_asserted: bool,
    }

    impl Default for Ksc {
        fn default() -> Self {
            Self {
                kso_sel: KsoSelect::POR,
                ksi_status: 0,
                ksi_ien: 0,
                ext_ctrl: 0,
                matrix: [0; KSO_COUNT],
                diodes: false,
                kso_mux: KSO_ALL_MASK,
                ksi_mux: 0xff,
                extra_gpio161_down: false,
                prev_ksi: 0xff,
                irq_asserted: false,
            }
        }
    }

    impl Ksc {
        pub(super) fn extra_gpio161_high(&self) -> bool {
            !self.extra_gpio161_down
        }

        pub(super) fn warm_reset(&self) -> Self {
            Self {
                matrix: self.matrix,
                diodes: self.diodes,
                extra_gpio161_down: self.extra_gpio161_down,
                ..Self::default()
            }
        }

        pub fn set_mux(&mut self, kso: u32, ksi: u8) {
            self.kso_mux = kso;
            self.ksi_mux = ksi;
            self.prev_ksi = self.sample_ksi();
        }

        pub fn set_diodes(&mut self, diodes: bool) {
            self.diodes = diodes;
            self.prev_ksi = self.sample_ksi();
        }

        /// Compute active-low `KSI[7:0]` levels for the current `KSO_SEL` drive state.
        ///
        /// When `diodes == false` (passive switch matrix), computes exact bipartite
        /// connected-component reachability from all low-driven KSO wires through closed
        /// bidirectional contacts, reproducing 3-corner and multi-hop sneak-path ghosting.
        pub fn sample_ksi(&self) -> u8 {
            self.matrix_rows() | !self.ksi_mux
        }

        fn matrix_rows(&self) -> u8 {
            let driven_low = self.kso_sel.driven_low_mask() & self.kso_mux;
            if driven_low == 0 {
                return 0xff;
            }
            if self.diodes {
                let low_rows = self
                    .matrix
                    .iter()
                    .enumerate()
                    .fold(0u8, |acc, (col, &rows)| {
                        if (driven_low & (1u32 << col)) != 0 {
                            acc | rows
                        } else {
                            acc
                        }
                    });
                return !low_rows;
            }

            let mut low_cols = driven_low;
            let mut low_rows = 0u8;
            loop {
                let next_rows =
                    self.matrix
                        .iter()
                        .enumerate()
                        .fold(low_rows, |acc, (col, &rows)| {
                            if (low_cols & (1u32 << col)) != 0 {
                                acc | rows
                            } else {
                                acc
                            }
                        });
                let next_cols =
                    self.matrix
                        .iter()
                        .enumerate()
                        .fold(low_cols, |acc, (col, &rows)| {
                            if (rows & next_rows) != 0 {
                                acc | (1u32 << col)
                            } else {
                                acc
                            }
                        });
                if next_rows == low_rows && next_cols == low_cols {
                    break;
                }
                low_rows = next_rows;
                low_cols = next_cols;
            }
            !low_rows
        }

        fn update_irq_line(&mut self, irqs: &mut IrqEdges) {
            let now_asserted = (self.ksi_status & self.ksi_ien) != 0;
            if !self.irq_asserted && now_asserted {
                irqs.raise_ksc();
            }
            self.irq_asserted = now_asserted;
        }

        pub fn set_key(&mut self, col: u8, row: u8, down: bool, irqs: &mut IrqEdges) {
            if col == EXTRA_GPIO161_COL && row == EXTRA_GPIO161_ROW {
                self.extra_gpio161_down = down;
                return;
            }
            if usize::from(col) >= KSO_COUNT || row >= KSI_COUNT {
                return;
            }
            let mask = 1u8 << row;
            if down {
                self.matrix[usize::from(col)] |= mask;
            } else {
                self.matrix[usize::from(col)] &= !mask;
            }
            let new_ksi = self.sample_ksi();
            let falling = self.prev_ksi & !new_ksi;
            self.prev_ksi = new_ksi;
            if falling != 0 {
                self.ksi_status |= falling;
                self.update_irq_line(irqs);
            }
        }

        pub fn mmio_read(&self, addr: u32, size: u8) -> Option<u32> {
            if size != 1 {
                return None;
            }
            match addr {
                ADDR_KSO_SEL => Some(u32::from(self.kso_sel.raw())),
                ADDR_KSI_IN => Some(u32::from(self.sample_ksi())),
                ADDR_KSI_STATUS => Some(u32::from(self.ksi_status)),
                ADDR_KSI_IEN => Some(u32::from(self.ksi_ien)),
                ADDR_EXT_CTRL => Some(u32::from(self.ext_ctrl)),
                _ => None,
            }
        }

        pub fn mmio_write(&mut self, addr: u32, size: u8, value: u32, irqs: &mut IrqEdges) -> bool {
            if size != 1 {
                return false;
            }
            match addr {
                ADDR_KSO_SEL => {
                    self.kso_sel = KsoSelect::new(value as u8);
                    // Track bus level across column muxing without synthesizing wake edges.
                    self.prev_ksi = self.sample_ksi();
                    true
                }
                ADDR_KSI_STATUS => {
                    self.ksi_status &= !(value as u8);
                    self.update_irq_line(irqs);
                    true
                }
                ADDR_KSI_IEN => {
                    self.ksi_ien = value as u8;
                    self.update_irq_line(irqs);
                    true
                }
                ADDR_EXT_CTRL => {
                    // DS00001592B §38.8.6: bit 0 is PREDRIVE_EN, bits [7:1] reserved RO 0.
                    self.ext_ctrl = (value as u8) & 1;
                    true
                }
                // KSI_IN (0xf02008) and GPIO bank 14 (0xf0c70e) are strictly read-only.
                _ => false,
            }
        }
    }
}

/// Combined native MEC1653 host-facing peripheral model (ACPI EC0..3, KBC 8042, KSC matrix + GPIO161).
#[derive(Clone, Debug)]
pub struct Host {
    /// In channel order.
    acpi: [AcpiEc; 4],
    kbc: kbc::Kbc,
    ksc: ksc::Ksc,
    irqs: IrqEdges,
}

impl Default for Host {
    fn default() -> Self {
        Self {
            acpi: Channel::ALL.map(AcpiEc::new),
            kbc: kbc::Kbc::default(),
            ksc: ksc::Ksc::default(),
            irqs: IrqEdges::default(),
        }
    }
}

/// The device whose open BAR claims a host port, and the offset in it.
enum Claim {
    Acpi(usize, u8),
    Kbc(u8),
}

impl Host {
    /// `None` when no BAR claims `port`, or more than one does.
    fn claim(&self, port: u16) -> Option<Claim> {
        let acpi = self
            .acpi
            .iter()
            .enumerate()
            .filter_map(|(i, ec)| Some(Claim::Acpi(i, ec.match_port(port)?)));
        let mut claims = acpi.chain(self.kbc.match_port(port).map(Claim::Kbc));
        let claim = claims.next()?;
        claims.next().is_none().then_some(claim)
    }

    pub(crate) fn warm_reset(&mut self) {
        *self = Self {
            ksc: self.ksc.warm_reset(),
            ..Self::default()
        };
    }

    /// Host `PLTRST#`: clears pending host-facing EC0/KBC buffers and edges while
    /// keeping EC-owned LPC BARs, KBC control bits (`OBFEN`, etc.), and KSC scanner
    /// state + pending GIRQ18 edge intact until a `PLTRST#` interrupt into the
    /// ARC600 core is modeled (`guess`).
    pub(crate) fn pltrst(&mut self) {
        *self = Self {
            acpi: self.acpi.each_ref().map(AcpiEc::pltrst),
            kbc: self.kbc.pltrst(),
            ksc: self.ksc.clone(),
            irqs: IrqEdges {
                girq18: self.irqs.girq18,
                ..IrqEdges::default()
            },
        };
    }

    pub fn new() -> Self {
        Self::default()
    }

    /// EC MMIO read at an absolute MEC1653 address with width `size` in bytes.
    /// Returns `None` for unowned addresses, wrong widths, write-only registers, or
    /// strictly rejected hardware states (empty IBF read, inactive KBC BAR).
    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        if let Some((channel, register)) = Channel::decode(addr) {
            return self.acpi[channel as usize].mmio_read(register, size);
        }
        match addr {
            kbc::ADDR_DATA
            | kbc::ADDR_STATUS
            | kbc::ADDR_CTRL
            | kbc::ADDR_AUX_DATA
            | kbc::ADDR_PCOBF
            | kbc::ADDR_BAR
            | kbc::ADDR_ACTIVATE => self.kbc.mmio_read(addr, size),
            ksc::ADDR_KSO_SEL
            | ksc::ADDR_KSI_IN
            | ksc::ADDR_KSI_STATUS
            | ksc::ADDR_KSI_IEN
            | ksc::ADDR_EXT_CTRL => self.ksc.mmio_read(addr, size),
            _ => None,
        }
    }

    /// EC MMIO write at an absolute MEC1653 address with width `size` in bytes.
    /// Returns `false` for unowned addresses, wrong widths, read-only registers, or
    /// strictly rejected hardware states (OBF overwrite, inactive KBC BAR, invalid BAR value).
    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        if let Some((channel, register)) = Channel::decode(addr) {
            return self.acpi[channel as usize].mmio_write(register, size, value);
        }
        match addr {
            kbc::ADDR_DATA
            | kbc::ADDR_STATUS
            | kbc::ADDR_CTRL
            | kbc::ADDR_AUX_DATA
            | kbc::ADDR_PCOBF
            | kbc::ADDR_BAR
            | kbc::ADDR_ACTIVATE => self.kbc.mmio_write(addr, size, value),
            ksc::ADDR_KSO_SEL
            | ksc::ADDR_KSI_IN
            | ksc::ADDR_KSI_STATUS
            | ksc::ADDR_KSI_IEN
            | ksc::ADDR_EXT_CTRL => self.ksc.mmio_write(addr, size, value, &mut self.irqs),
            _ => false,
        }
    }

    /// `[GIRQ18, GIRQ19, GIRQ20]` sources: pending edges, and the sources
    /// that stay asserted while IBF is set: the 8042 (§10.4) and the ACPI
    /// ECs (Table 9-2). Table 9-2 has the ACPI ECs' OBF interrupt follow
    /// the inverted OBF too, but stock arms it before its first output byte
    /// and must not take it there, so it is an edge, as in the 8042.
    pub fn take_irqs(&mut self) -> [u32; 3] {
        let [girq18, girq19, girq20] = self.irqs.take();
        let kbc = if self.kbc.input_full() {
            IrqEdges::GIRQ19_KBD_IBF
        } else {
            0
        };
        let acpi = self
            .acpi
            .iter()
            .fold(0, |levels, ec| levels | ec.input_irq());
        [girq18, girq19 | kbc, girq20 | acpi]
    }

    /// Whether `addr` is a register of an ACPI EC channel.
    pub(crate) fn owns_acpi(addr: u32) -> bool {
        Channel::decode(addr).is_some()
    }

    /// Returns the owning host interface label if an open LPC BAR uniquely claims `port`.
    pub fn claims_port(&self, port: u16) -> Option<&'static str> {
        Some(match self.claim(port)? {
            Claim::Acpi(i, offset) => self.acpi[i].channel().port_label(offset != 0),
            Claim::Kbc(0) => "ec_kbc_data",
            Claim::Kbc(_) => "ec_kbc_cmd",
        })
    }

    /// Host x86/LPC I/O port read (`inb`).
    /// Returns `None` only if no open BAR claims `port` or if BARs conflict.
    /// Reading a data register while `OBF = 0` returns the last latched output byte without side effects.
    pub fn inb(&mut self, port: u16) -> Option<u8> {
        match self.claim(port)? {
            Claim::Acpi(i, offset) => self.acpi[i].host_inb(offset, &mut self.irqs),
            Claim::Kbc(offset) => self.kbc.host_inb(offset, &mut self.irqs),
        }
    }

    /// Host x86/LPC I/O port write (`outb`).
    /// Returns `false` if no open BAR claims `port`, if BARs conflict, or if `IBF = 1`.
    pub fn outb(&mut self, port: u16, value: u8) -> bool {
        match self.claim(port) {
            Some(Claim::Acpi(i, offset)) => self.acpi[i].host_outb(offset, value),
            Some(Claim::Kbc(offset)) => self.kbc.host_outb(offset, value),
            None => false,
        }
    }

    /// Update a keyboard matrix contact (`col` in `0..18`, `row` in `0..8`) or
    /// the extra T480 `-HOTKEY` GPIO161 contact (`col == 15, row == 15`).
    pub fn key(&mut self, col: u8, row: u8, down: bool) {
        self.ksc.set_key(col, row, down, &mut self.irqs);
    }

    /// Returns `true` when the EC0 LPC I/O BAR (`0xff336c`) is open (`VALID = 1`).
    pub fn ec_ready(&self) -> bool {
        self.acpi[Channel::Ec0 as usize].is_ready()
    }

    /// Returns `true` when the KBC 8042 LPC I/O BAR (`0xff3368`) is open (`VALID = 1`).
    pub fn kbc_ready(&self) -> bool {
        self.kbc.is_ready()
    }

    /// Live host-side KBC interrupt levels `(kirq_irq1, mirq_irq12)`.
    pub fn kbc_host_irqs(&self) -> (bool, bool) {
        self.kbc.host_irqs()
    }

    /// External GPIO input driven by the host interface (`GPIO161` = `-HOTKEY`).
    pub(crate) fn gpio_input_pin(&self, pin: u32) -> Option<bool> {
        (pin == 0o161).then(|| self.ksc.extra_gpio161_high())
    }

    /// KSO and KSI lines whose pins are on their key scan function.
    pub(crate) fn set_matrix_mux(&mut self, kso: u32, ksi: u8) {
        self.ksc.set_mux(kso, ksi);
    }

    /// Configure whether the keyscan matrix has per-switch isolation diodes (`false` = T480 passive).
    pub fn set_matrix_diodes(&mut self, diodes: bool) {
        self.ksc.set_diodes(diodes);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GIRQ18_KEYSCAN: u32 = 1 << 16;
    const GIRQ19_OBF: u32 = 1 << 0;
    const GIRQ19_IBF: u32 = 1 << 1;
    const GIRQ20_OBF: u32 = 1 << 4;
    const GIRQ20_IBF: u32 = 1 << 5;

    #[test]
    fn ec0_bar_gating_mailbox_sci_and_irq20_edges() {
        let mut h = Host::default();
        assert!(!h.ec_ready());
        // Host ports are closed before EC0 BAR opens.
        assert_eq!(h.inb(0x66), None);
        assert!(!h.outb(0x66, 0x84));

        // Guest publishes startup 0x55 before opening BAR (matches mec1653-hal::Mailbox::start).
        assert_eq!(h.read(0xff0904, 1), Some(0x00));
        assert!(h.write(0xff0904, 1, 0x00));
        assert!(h.write(0xff0900, 1, 0x55));
        assert_eq!(h.read(0xff0904, 1), Some(0x01)); // OBF=1
        // Reject second output write while OBF=1.
        assert!(!h.write(0xff0900, 1, 0xaa));
        // Reject EC input read when IBF=0.
        assert_eq!(h.read(0xff0908, 1), None);

        // Wrong width or reserved BAR bits are rejected.
        assert!(!h.write(0xff336c, 2, 0x0062_8004));
        assert!(!h.write(0xff336c, 4, 0x0062_8014)); // EC0 mask[6:4] RO 0
        assert!(!h.ec_ready());

        // Open EC0 BAR at 0x62/0x66; readback preserves hardware frame 0x02.
        assert!(h.write(0xff336c, 4, 0x0062_8004));
        assert!(h.ec_ready());
        assert_eq!(h.read(0xff336c, 4), Some(0x0062_8204));
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // Host drains startup 0x55 -> OBF clears and GIRQ20:4 edge fires.
        assert_eq!(h.inb(0x66), Some(0x01));
        assert_eq!(h.inb(0x62), Some(0x55));
        assert_eq!(h.inb(0x66), Some(0x00));
        assert_eq!(h.take_irqs(), [0, 0, GIRQ20_OBF]);
        assert_eq!(h.take_irqs(), [0, 0, 0]);
        // Empty host data read returns the last latched byte with no IRQ edge.
        assert_eq!(h.inb(0x62), Some(0x55));
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // Guest sets SCI_EVT via RMW; hardware never auto-clears SCI_EVT.
        assert!(h.write(0xff0904, 1, 0x20));
        assert_eq!(h.inb(0x66), Some(0x20));

        // Host sends READ_EC (0x80) command -> CMD=1, IBF=1, GIRQ20:5 edge; no firmware reply synthesized.
        assert!(h.outb(0x66, 0x80));
        assert_eq!(h.inb(0x66), Some(0x2a));
        assert_eq!(h.take_irqs(), [0, 0, GIRQ20_IBF]);
        // Second host write while IBF=1 is rejected.
        assert!(!h.outb(0x62, 0xf0));

        // Guest drains 0x80 -> IBF clears, CMD stays 1, SCI_EVT stays 1.
        assert_eq!(h.read(0xff0908, 1), Some(0x80));
        assert_eq!(h.inb(0x66), Some(0x28));

        // Host sends offset 0xf0 on data port -> CMD clears, IBF=1, GIRQ20:5 edge.
        assert!(h.outb(0x62, 0xf0));
        assert_eq!(h.inb(0x66), Some(0x22));
        assert_eq!(h.take_irqs(), [0, 0, GIRQ20_IBF]);
        assert_eq!(h.read(0xff0908, 1), Some(0xf0));
        assert_eq!(h.read(0xff0904, 1), Some(0x20));

        // Guest replies 'T' without clearing SCI_EVT; attempting to clobber HW bits in 0xff0904 is ignored.
        assert!(h.write(0xff0900, 1, u32::from(b'T')));
        assert!(h.write(0xff0904, 1, 0x20)); // OBF stays 1 despite bit 0 = 0 in write!
        assert_eq!(h.inb(0x66), Some(0x21));
        assert_eq!(h.inb(0x62), Some(b'T'));
        assert_eq!(h.take_irqs(), [0, 0, GIRQ20_OBF]);

        // Closing EC0 BAR gates host ports again.
        assert!(h.write(0xff336c, 4, 0));
        assert!(!h.ec_ready());
        assert_eq!(h.inb(0x66), None);
        assert!(!h.outb(0x66, 0x84));
    }

    #[test]
    fn bar_relocation_and_conflict_rejection() {
        let mut h = Host::default();
        // Relocate EC0 to non-legacy ports 0x1600/0x1604.
        assert!(h.write(0xff336c, 4, 0x1600_8004));
        assert_eq!(h.inb(0x66), None);
        assert_eq!(h.inb(0x1604), Some(0x00));
        assert!(h.outb(0x1604, 0x84));
        assert_eq!(h.read(0xff0908, 1), Some(0x84));

        // Open KBC on the exact same ports -> conflict rejects ambiguous host access.
        assert!(h.write(0xff3368, 4, 0x1600_8004));
        assert!(h.write(0xff0730, 1, 1));
        assert_eq!(h.inb(0x1604), None);
        assert!(!h.outb(0x1604, 0xae));
    }

    #[test]
    fn kbc_8042_bar_obf_ibf_aux_pcobf_and_irqs() {
        let mut h = Host::default();
        assert!(!h.kbc_ready());
        // KBC runtime registers reject before KBC BAR is active.
        assert_eq!(h.read(0xff0504, 1), None);
        assert!(!h.write(0xff0500, 1, 0xaa));
        assert_eq!(h.inb(0x64), None);

        // Open KBC BAR at 0x60/0x64.
        assert!(h.write(0xff3368, 4, 0x0060_8004));
        // The BAR alone does not power the 8042.
        assert!(!h.kbc_ready() && h.claims_port(0x64).is_none());
        assert_eq!(h.inb(0x64), None);
        assert!(!h.outb(0x64, 0xaa));
        assert!(!h.write(0xff0730, 4, 1) && !h.write(0xff0730, 1, 3));
        assert!(!h.kbc_ready());
        assert!(h.write(0xff0730, 1, 1));
        assert!(h.kbc_ready());
        assert_eq!(h.read(0xff3368, 4), Some(0x0060_8104));

        // Set SYS|INH (0x14), ctrl AUXH|OBFEN (0xa0).
        assert!(h.write(0xff0504, 1, 0x14));
        assert!(h.write(0xff0508, 1, 0xa0));
        assert_eq!(h.kbc_host_irqs(), (false, false));

        // Empty IBF read and reading write-only AUX_DATA are rejected.
        assert_eq!(h.read(0xff0500, 1), None);
        assert_eq!(h.read(0xff050c, 1), None);

        // Keyboard output 0xaa -> OBF=1, AUXOBF=0, KIRQ=1, MIRQ=0.
        assert!(h.write(0xff0500, 1, 0xaa));
        assert!(!h.write(0xff0500, 1, 0xbb)); // overwrite while OBF=1 rejected
        assert_eq!(h.inb(0x64), Some(0x15));
        assert_eq!(h.kbc_host_irqs(), (true, false));
        assert_eq!(h.read(0xff0514, 1), Some(1));

        // Host reads 0x60 -> clears OBF and KIRQ, fires GIRQ19:0; empty re-read returns stale byte with no edge.
        assert_eq!(h.inb(0x60), Some(0xaa));
        assert_eq!(h.inb(0x60), Some(0xaa));
        assert_eq!(h.kbc_host_irqs(), (false, false));
        assert_eq!(h.take_irqs(), [0, GIRQ19_OBF, 0]);

        // Host sends command 0x60 on 0x64 (C/D=1) then data 0x45 on 0x60 (C/D=0).
        assert!(h.outb(0x64, 0x60));
        assert!(!h.outb(0x60, 0x45)); // IBF full rejected
        assert_eq!(h.read(0xff0504, 1), Some(0x1e)); // SYS|INH|C/D|IBF
        assert_eq!(h.take_irqs(), [0, GIRQ19_IBF, 0]);
        assert_eq!(h.read(0xff0500, 1), Some(0x60));
        assert_eq!(h.read(0xff0504, 1), Some(0x1c)); // C/D preserved after EC read

        assert!(h.outb(0x60, 0x45));
        assert_eq!(h.read(0xff0504, 1), Some(0x16)); // C/D cleared, IBF set
        assert_eq!(h.take_irqs(), [0, GIRQ19_IBF, 0]);
        assert_eq!(h.read(0xff0500, 1), Some(0x45));

        // AUX output 0xfe -> OBF=1, AUXOBF=1, MIRQ=1, KIRQ=0.
        assert!(h.write(0xff050c, 1, 0xfe));
        assert_eq!(h.inb(0x64).map(|s| s & 0x21), Some(0x21));
        assert_eq!(h.kbc_host_irqs(), (false, true));
        assert_eq!(h.inb(0x60), Some(0xfe));
        assert_eq!(h.kbc_host_irqs(), (false, false));
        assert_eq!(h.take_irqs(), [0, GIRQ19_OBF, 0]);

        // OBFEN=0 suppresses KIRQ; keyboard write clears AUXOBF.
        assert!(h.write(0xff0508, 1, 0x80)); // AUXH only
        assert!(h.write(0xff0500, 1, 0x55));
        assert_eq!(h.inb(0x64).map(|s| s & 0x21), Some(0x01));
        assert_eq!(h.kbc_host_irqs(), (false, false));
        assert_eq!(h.inb(0x60), Some(0x55));

        // PCOBFEN=1 routes firmware latch 0xff0514 bit 0 onto KIRQ.
        assert!(h.write(0xff0508, 1, 0xa4)); // AUXH | OBFEN | PCOBFEN
        assert_eq!(h.kbc_host_irqs(), (false, false));
        assert!(h.write(0xff0514, 1, 0x01));
        assert_eq!(h.read(0xff0514, 1), Some(1));
        assert_eq!(h.kbc_host_irqs(), (true, false));
        assert!(h.write(0xff0514, 1, 0x00));
        assert_eq!(h.kbc_host_irqs(), (false, false));

        // AUXH=0 turns status bit 5 into a software-writable UD bit.
        assert!(h.write(0xff0508, 1, 0x00));
        assert!(h.write(0xff0504, 1, 0x34)); // bit 5 + INH + SYS
        assert_eq!(h.inb(0x64).map(|s| s & 0x20), Some(0x20));
    }

    #[test]
    fn ksc_matrix_sampling_passive_ghosting_diodes_and_gpio161() {
        let mut h = Host::default();
        // POR default: KSEN=1 (0x40), KSI_IN=0xff, GPIO161 idle high.
        assert_eq!(h.read(0xf02004, 1), Some(0x40));
        assert_eq!(h.read(0xf02008, 1), Some(0xff));
        assert_eq!(h.gpio_input_pin(0o161), Some(true));
        // Read-only KSI_IN and wrong widths rejected.
        assert!(!h.write(0xf02008, 1, 0));
        assert_eq!(h.read(0xf02008, 4), None);

        // Press 3-corner rectangle (0,0), (0,1), (1,0) plus extra GPIO161 (15,15).
        h.key(0, 0, true);
        h.key(0, 1, true);
        h.key(1, 0, true);
        h.key(15, 15, true);

        // While KSEN=1, KSI_IN stays 0xff even with keys closed; GPIO161 reads active-low.
        assert_eq!(h.read(0xf02008, 1), Some(0xff));
        assert_eq!(h.gpio_input_pin(0o161), Some(false));

        // Col 0: rows 0 & 1 low -> 0xfc.
        assert!(h.write(0xf02004, 1, 0));
        assert_eq!(h.read(0xf02008, 1), Some(0xfc));

        // Col 1: passive sneak path (1,0)-(0,0)-(0,1) ghosts row 1 -> 0xfc.
        assert!(h.write(0xf02004, 1, 1));
        assert_eq!(h.read(0xf02008, 1), Some(0xfc));

        // Col 2: unpressed, no crosstalk -> 0xff.
        assert!(h.write(0xf02004, 1, 2));
        assert_eq!(h.read(0xf02008, 1), Some(0xff));

        // Out-of-range KSO select (18..=31, INVERT=0) drives all KSOs high -> 0xff.
        assert!(h.write(0xf02004, 1, 18));
        assert_eq!(h.read(0xf02008, 1), Some(0xff));

        // KSO_ALL (0x20): rows 0 & 1 low -> 0xfc, excluding GPIO161.
        assert!(h.write(0xf02004, 1, 0x20));
        assert_eq!(h.read(0xf02008, 1), Some(0xfc));

        // With diodes enabled, col 1 sees only row 0 (0xfe), no ghost on row 1.
        h.set_matrix_diodes(true);
        assert!(h.write(0xf02004, 1, 1));
        assert_eq!(h.read(0xf02008, 1), Some(0xfe));

        // Release all keys -> matrix returns 0xff, GPIO161 returns 0x02.
        h.key(0, 0, false);
        h.key(0, 1, false);
        h.key(1, 0, false);
        h.key(15, 15, false);
        assert_eq!(h.read(0xf02008, 1), Some(0xff));
        assert_eq!(h.gpio_input_pin(0o161), Some(true));
    }

    #[test]
    fn ksc_girq18_falling_edge_bounce_and_scan_isolation() {
        let mut h = Host::default();
        // Arm KSO_ALL + clear status + enable all KSI interrupts.
        assert!(h.write(0xf02004, 1, 0x20));
        assert!(h.write(0xf0200c, 1, 0xff));
        assert!(h.write(0xf02010, 1, 0xff));
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // Press (0,0) -> falling edge latches KSI_STATUS bit 0 and fires GIRQ18:16.
        h.key(0, 0, true);
        assert_eq!(h.read(0xf0200c, 1), Some(0x01));
        assert_eq!(h.take_irqs(), [GIRQ18_KEYSCAN, 0, 0]);
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // ISR clears KSI_STATUS W1C, scans all 16 columns while key stays held, re-arms KSO_ALL:
        // must NOT fire spurious GIRQ18 edges while scanning a held key.
        assert!(h.write(0xf0200c, 1, 0x01));
        for col in 0..16u32 {
            assert!(h.write(0xf02004, 1, col));
            let expected = if col == 0 { 0xfe } else { 0xff };
            assert_eq!(h.read(0xf02008, 1), Some(expected));
        }
        assert!(h.write(0xf02004, 1, 0x20));
        assert!(h.write(0xf0200c, 1, 0xff));
        assert!(h.write(0xf02010, 1, 0xff));
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // Release (rising edge, no IRQ) then bounce press (second falling edge -> second GIRQ18:16).
        h.key(0, 0, false);
        assert_eq!(h.take_irqs(), [0, 0, 0]);
        h.key(0, 0, true);
        assert_eq!(h.read(0xf0200c, 1), Some(0x01));
        assert_eq!(h.take_irqs(), [GIRQ18_KEYSCAN, 0, 0]);

        // GPIO161 never triggers KSC GIRQ18.
        assert!(h.write(0xf0200c, 1, 0xff));
        h.key(15, 15, true);
        assert_eq!(h.read(0xf0200c, 1), Some(0x00));
        assert_eq!(h.take_irqs(), [0, 0, 0]);

        // Falling edge with KSI_IEN=0 latches KSI_STATUS without GIRQ18 until enabled.
        h.key(0, 0, false);
        assert!(h.write(0xf02010, 1, 0x00));
        assert!(h.write(0xf0200c, 1, 0xff));
        h.key(0, 3, true);
        assert_eq!(h.read(0xf0200c, 1), Some(1 << 3));
        assert_eq!(h.take_irqs(), [0, 0, 0]);
        assert!(h.write(0xf02010, 1, 1 << 3));
        assert_eq!(h.take_irqs(), [GIRQ18_KEYSCAN, 0, 0]);
    }
}
