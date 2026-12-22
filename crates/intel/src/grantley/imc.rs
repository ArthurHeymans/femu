//! The main function of memory controller 0 (`19.0`, E5 v3 vol. 2 §3.1): the
//! SMBus engines that read the modules' SPD, and RCOMP.

use femu_bus::{Device, Latch, Reg};
use femu_smbus::Bus;
use tock_registers::register_bitfields;

register_bitfields![u32,
    pub RCOMP_TIMER [
        FIRST_RCOMP_DONE OFFSET(16) NUMBITS(1) [],
        RCOMP OFFSET(30) NUMBITS(1) [],
        IN_PROGRESS OFFSET(31) NUMBITS(1) []
    ],
    pub SMBSTAT [
        RDATA OFFSET(0) NUMBITS(16) [],
        /// The device did not acknowledge.
        SBE OFFSET(29) NUMBITS(1) [],
        WOD OFFSET(30) NUMBITS(1) [],
        RDO OFFSET(31) NUMBITS(1) []
    ],
    pub SMBCMD [
        WDATA OFFSET(0) NUMBITS(16) [],
        BYTE_ADDRESS OFFSET(16) NUMBITS(8) [],
        SLAVE_ADDRESS OFFSET(24) NUMBITS(3) [],
        WRITE OFFSET(27) NUMBITS(1) [],
        WORD OFFSET(29) NUMBITS(1) [],
        /// Read at the device's own address pointer.
        POINTER OFFSET(30) NUMBITS(1) [],
        TRIGGER OFFSET(31) NUMBITS(1) []
    ],
    pub SMBCNTL [
        /// Turns every write command into a read. Only SMM may change it.
        DIS_WRT OFFSET(26) NUMBITS(1) [],
        CKOVRD OFFSET(27) NUMBITS(1) [],
        /// Device type: the upper four bits of the slave address.
        DTI OFFSET(28) NUMBITS(4) [
            Spd = 0xa
        ]
    ]
];

/// One SMBus engine. Transactions finish at once, so it is never busy.
#[derive(Device, Default)]
pub struct SmbusEngine {
    #[reg(0x0, ro)]
    pub status: Reg<u32, SMBSTAT::Register>,
    #[reg(0x4, write = Self::command_written)]
    pub command: Reg<u32, SMBCMD::Register>,
    #[reg(0x8, reset = (SMBCNTL::DTI::Spd + SMBCNTL::CKOVRD::SET + SMBCNTL::DIS_WRT::SET).value, write = Self::control_written)]
    pub control: Reg<u32, SMBCNTL::Register>,
    #[rest]
    rest: Latch<0x10>,

    pub bus: Bus,
    in_smm: bool,
    events: Vec<String>,
}

impl SmbusEngine {
    fn control_written(&mut self, old: u32) {
        if !self.in_smm {
            self.control
                .modify(SMBCNTL::DIS_WRT.val(SMBCNTL::DIS_WRT.read(old)));
        }
    }

    fn command_written(&mut self, _old: u32) {
        if !self.command.is_set(SMBCMD::TRIGGER) {
            return;
        }
        self.command.modify(SMBCMD::TRIGGER::CLEAR);

        let device_type = self.control.read(SMBCNTL::DTI);
        let slave_address = self.command.read(SMBCMD::SLAVE_ADDRESS);
        let at = self.command.read(SMBCMD::BYTE_ADDRESS) as u8;
        let write = self.command.is_set(SMBCMD::WRITE) && !self.control.is_set(SMBCNTL::DIS_WRT);
        let word = self.command.is_set(SMBCMD::WORD);
        let data = self.command.read(SMBCMD::WDATA) as u16;

        let status = self
            .bus
            .slave((device_type << 3 | slave_address) as u8)
            .and_then(|slave| {
                if write {
                    let done = if word {
                        slave.write_word_data(at, data)
                    } else {
                        slave.write_byte_data(at, data as u8)
                    };
                    return done.then_some(SMBSTAT::WOD::SET);
                }
                let value = if self.command.is_set(SMBCMD::POINTER) {
                    slave.receive_byte().map(u16::from)
                } else if word {
                    slave.read_word_data(at)
                } else {
                    slave.read_byte_data(at).map(u16::from)
                };
                value.map(|value| SMBSTAT::RDO::SET + SMBSTAT::RDATA.val(value.into()))
            })
            .unwrap_or(SMBSTAT::SBE::SET);
        self.status.set(status.value);

        // An empty socket shows up once, at the first byte of its SPD.
        let probe = self.control.matches_all(SMBCNTL::DTI::Spd) && at == 0;
        if probe || !self.status.is_set(SMBSTAT::SBE) {
            self.events.push(format!(
                "dti={device_type:#x} sa={slave_address} ba={at:#04x} w={} => stat={:#010x}",
                u8::from(write),
                self.status.get()
            ));
        }
    }
}

#[derive(Device, Default)]
pub struct Imc {
    #[reg(0xc0, write = Self::rcomp_written)]
    pub rcomp_timer: Reg<u32, RCOMP_TIMER::Register>,
    /// Channels 0 and 1, then channels 2 and 3.
    #[block(0x180, len = 0x10)]
    pub smbus: [SmbusEngine; 2],
    #[rest]
    rest: Latch<0x1000>,
}

impl Imc {
    /// Impedance calibration has finished by the time firmware looks.
    fn rcomp_written(&mut self, _old: u32) {
        if self.rcomp_timer.is_set(RCOMP_TIMER::RCOMP) {
            self.rcomp_timer
                .modify(RCOMP_TIMER::IN_PROGRESS::CLEAR + RCOMP_TIMER::FIRST_RCOMP_DONE::SET);
        }
    }

    pub fn set_in_smm(&mut self, in_smm: bool) {
        for engine in &mut self.smbus {
            engine.in_smm = in_smm;
        }
    }

    pub fn take_events(&mut self) -> Vec<String> {
        let tagged = |(index, engine): (usize, &mut SmbusEngine)| {
            std::mem::take(&mut engine.events)
                .into_iter()
                .map(move |event| format!("iMC0 SMB[{index}] {event}"))
        };
        self.smbus.iter_mut().enumerate().flat_map(tagged).collect()
    }
}

/// Bytes on the DDR4 module that `spd` describes (JEDEC 21-C annex L).
pub fn ddr4_capacity(spd: &[u8]) -> Option<u64> {
    const DDR4: u8 = 0x0c;

    let [
        _,
        _,
        DDR4,
        _,
        density,
        _,
        _,
        _,
        _,
        _,
        _,
        _,
        organization,
        bus,
        ..,
    ] = spd
    else {
        return None;
    };
    let die_bytes = (256 << 20 >> 3) << (density & 0xf);
    let die_width = 4 << (organization & 7);
    let ranks = u64::from(organization >> 3 & 7) + 1;
    let bus_width = 8u64 << (bus & 7);
    Some(die_bytes * (bus_width / die_width) * ranks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Width;
    use femu_smbus::Ee1004;

    /// A dual-rank 16 GiB module.
    const SPD: &[u8] = include_bytes!("../../../smbus/testdata/hma42gr7mfr4n-tf.spd");

    #[test]
    fn capacity_counts_data_dies_and_ranks() {
        assert_eq!(ddr4_capacity(SPD), Some(16 << 30));
    }

    #[test]
    fn only_smm_unlocks_writes_which_select_the_spd_page() {
        const COMMAND: u64 = 0x184;
        const CONTROL: u64 = 0x188;
        let mut imc = Imc::default();
        imc.reset();
        Ee1004::attach_all(&mut imc.smbus[0].bus, [(0x50, SPD.to_vec())]);
        let transaction = |imc: &mut Imc, control, command| {
            imc.write(CONTROL, Width::B4, control);
            imc.write(COMMAND, Width::B4, command);
            imc.read(0x180, Width::B4)
        };
        let read_byte = |imc: &mut Imc| transaction(imc, 0xa800_0000, 0x8040_0000);
        let select_page_1 = |imc: &mut Imc| transaction(imc, 0x6800_0000, 0x8f00_0000);

        assert_eq!(imc.read(CONTROL, Width::B4), 0xac00_0000);
        assert_eq!(select_page_1(&mut imc), 0x2000_0000);
        assert_eq!(read_byte(&mut imc), 0x8000_000b);
        imc.set_in_smm(true);
        assert_eq!(select_page_1(&mut imc), 0x4000_0000);
        assert_eq!(read_byte(&mut imc), 0x8000_0080);
    }
}
