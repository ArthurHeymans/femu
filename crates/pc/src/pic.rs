//! The pair of 8259A interrupt controllers of the PC/AT.

use femu_bus::{Device, Line, Width};

/// Which initialisation command word the next data write is.
#[derive(Clone, Copy, Default)]
enum Init {
    #[default]
    Done,
    /// ICW2, the vector base.
    Vector { icw4: bool },
    /// ICW3, the cascade wiring.
    Cascade { icw4: bool },
    /// ICW4, the mode.
    Mode,
}

/// One 8259A.
#[derive(Default)]
pub struct I8259 {
    /// Requests waiting to be acknowledged.
    requests: u8,
    in_service: u8,
    mask: u8,
    /// Inputs that are level-triggered instead of edge-triggered.
    pub level_triggered: u8,
    vector_base: u8,
    init: Init,
    auto_eoi: bool,
    read_in_service: bool,
}

impl I8259 {
    /// The highest-priority unmasked request that outranks whatever is in
    /// service. Input 0 has the highest priority.
    fn highest(&self) -> Option<u8> {
        let waiting = self.requests & !self.mask;
        let request = waiting.trailing_zeros();
        (waiting != 0 && request < self.in_service.trailing_zeros()).then_some(request as u8)
    }

    fn acknowledge(&mut self, input: u8) {
        if !self.auto_eoi {
            self.in_service |= 1 << input;
        }
        if self.level_triggered & 1 << input == 0 {
            self.requests &= !(1 << input);
        }
    }
}

impl Device for I8259 {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match (offset, self.read_in_service) {
            (0, false) => self.requests,
            (0, true) => self.in_service,
            _ => self.mask,
        }
        .into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let value = value as u8;
        match (offset, self.init) {
            // ICW1 starts initialisation.
            (0, _) if value & 0x10 != 0 => {
                (self.mask, self.in_service, self.requests) = (0, 0, 0);
                self.read_in_service = false;
                self.auto_eoi = false;
                self.init = Init::Vector {
                    icw4: value & 1 != 0,
                };
            }
            // OCW3 selects what a read of the command port returns.
            (0, _) if value & 0x08 != 0 => {
                if value & 2 != 0 {
                    self.read_in_service = value & 1 != 0;
                }
            }
            // OCW2: end of interrupt, specific (bit 6) or highest priority.
            (0, _) if value & 0x20 != 0 => {
                let input = if value & 0x40 != 0 {
                    u32::from(value & 7)
                } else {
                    self.in_service.trailing_zeros()
                };
                self.in_service &= !(1u8.checked_shl(input).unwrap_or(0));
            }
            (0, _) => {}
            (_, Init::Vector { icw4 }) => {
                self.vector_base = value & 0xf8;
                self.init = Init::Cascade { icw4 };
            }
            (_, Init::Cascade { icw4: true }) => self.init = Init::Mode,
            (_, Init::Cascade { icw4: false }) => self.init = Init::Done,
            (_, Init::Mode) => {
                self.auto_eoi = value & 0x02 != 0;
                self.init = Init::Done;
            }
            (_, Init::Done) => self.mask = value,
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(if offset == 0 { "command" } else { "data" }.into())
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Master and slave, with the slave on the master's input 2.
pub struct Pic {
    pub master: I8259,
    pub slave: I8259,
    inputs: [Line; 16],
    elcr2_mask: u8,
}

const CASCADE: u8 = 2;

impl Pic {
    /// `inputs` are IRQ0 to IRQ15. Uses the 200-series PCH ELCR2 mask (`0xfe`,
    /// IRQ8 fixed edge-triggered).
    pub fn new(inputs: [Line; 16]) -> Self {
        Self::with_elcr2_mask(inputs, 0xfe)
    }

    /// `inputs` are IRQ0 to IRQ15, with chipset-specific writable bits in
    /// ELCR2 (`0x4d1`).
    pub fn with_elcr2_mask(inputs: [Line; 16], elcr2_mask: u8) -> Self {
        Self {
            master: I8259::default(),
            slave: I8259::default(),
            inputs,
            elcr2_mask,
        }
    }

    /// Latches what the inputs did since the last call.
    fn sample(&mut self) -> u16 {
        let mut edges = 0;
        for (irq, line) in self.inputs.iter().enumerate() {
            let chip = if irq < 8 {
                &mut self.master
            } else {
                &mut self.slave
            };
            let bit = 1u8 << (irq % 8);
            let rose = line.take_edge();
            if rose {
                edges |= 1 << irq;
            }
            if chip.level_triggered & bit != 0 {
                chip.requests = chip.requests & !bit | if line.level() { bit } else { 0 };
            } else if rose {
                chip.requests |= bit;
            }
        }
        let cascade = if self.slave.highest().is_some() {
            1 << CASCADE
        } else {
            0
        };
        self.master.requests = self.master.requests & !(1 << CASCADE) | cascade;
        edges
    }

    /// Sample the shared ISA wires once for both the PIC and an I/O APIC.
    /// A masked PIC input still produces an edge at the parallel controller.
    pub fn pending_with_edges(&mut self) -> (bool, u16) {
        let edges = self.sample();
        (self.master.highest().is_some(), edges)
    }

    /// Whether INTR is asserted.
    pub fn pending(&mut self) -> bool {
        self.pending_with_edges().0
    }

    /// The interrupt acknowledge cycle. A request that went away again is
    /// answered with input 7 and nothing in service, the spurious interrupt.
    pub fn acknowledge(&mut self) -> u8 {
        self.sample();
        let Some(input) = self.master.highest() else {
            return self.master.vector_base + 7;
        };
        if input != CASCADE {
            self.master.acknowledge(input);
            return self.master.vector_base + input;
        }
        if !self.master.auto_eoi {
            self.master.in_service |= 1 << input;
        }
        match self.slave.highest() {
            Some(input) => {
                self.slave.acknowledge(input);
                self.slave.vector_base + input
            }
            None => self.slave.vector_base + 7,
        }
    }
}

/// The pair at its PC/AT ports, plus the edge/level control registers
/// (ELCR) at `0x4d0`/`0x4d1` that PCH-era chipsets add. The offset is the port.
impl Device for Pic {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        // The IRR a command-port read returns reflects the wires now, even
        // while the CPU has interrupts masked and never polls INTR.
        self.sample();
        match offset {
            0x20 | 0x21 => self.master.read(offset & 1, width),
            0xa0 | 0xa1 => self.slave.read(offset & 1, width),
            0x4d0 => self.master.level_triggered.into(),
            0x4d1 => self.slave.level_triggered.into(),
            _ => width.mask(),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match offset {
            0x20 | 0x21 => self.master.write(offset & 1, width, value),
            0xa0 | 0xa1 => self.slave.write(offset & 1, width, value),
            // ELCR1 bits 2:0 (IRQ0-2) are reserved on all ICH/PCH chipsets; ELCR2
            // writable bits vary by generation (e.g. 0xde on C610/ICH, 0xfe on 200-series).
            0x4d0 => self.master.level_triggered = value as u8 & 0xf8,
            0x4d1 => self.slave.level_triggered = value as u8 & self.elcr2_mask,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(
            match offset {
                0x20 | 0xa0 => "command",
                0x21 | 0xa1 => "data",
                _ => "elcr",
            }
            .into(),
        )
    }

    fn reset(&mut self) {
        self.master.reset();
        self.slave.reset();
        for line in &self.inputs {
            line.set(false);
            let _ = line.take_edge();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The PC BIOS programming: vectors 08h and 70h, everything unmasked.
    fn pic() -> (Pic, [Line; 16]) {
        let lines: [Line; 16] = std::array::from_fn(|_| Line::new());
        let mut pic = Pic::new(lines.clone());
        for (chip, base) in [(&mut pic.master, 0x08), (&mut pic.slave, 0x70)] {
            chip.write(0, Width::B1, 0x11);
            chip.write(1, Width::B1, base);
            chip.write(1, Width::B1, 0x04);
            chip.write(1, Width::B1, 0x01);
            chip.write(1, Width::B1, 0x00);
        }
        (pic, lines)
    }

    #[test]
    fn priority_masking_and_end_of_interrupt() {
        let (mut pic, lines) = pic();
        assert!(!pic.pending());
        lines[4].pulse();
        lines[1].pulse();
        assert_eq!(pic.acknowledge(), 0x09, "input 1 outranks input 4");
        assert!(!pic.pending(), "input 4 waits for input 1 to finish");
        pic.master.write(0, Width::B1, 0x20);
        assert_eq!(pic.acknowledge(), 0x0c);
        pic.master.write(0, Width::B1, 0x20);
        assert!(!pic.pending(), "an edge is delivered once");

        pic.master.write(1, Width::B1, 0x01);
        lines[0].pulse();
        assert!(!pic.pending(), "input 0 is masked");
        pic.master.write(1, Width::B1, 0x00);
        assert_eq!(pic.acknowledge(), 0x08, "and was remembered");
    }

    #[test]
    fn the_slave_interrupts_through_the_cascade_input() {
        let (mut pic, lines) = pic();
        lines[12].pulse();
        assert!(pic.pending());
        assert_eq!(pic.acknowledge(), 0x74);
        // Both controllers need an end of interrupt.
        lines[12].pulse();
        assert!(!pic.pending());
        pic.slave.write(0, Width::B1, 0x20);
        pic.master.write(0, Width::B1, 0x20);
        assert_eq!(pic.acknowledge(), 0x74);
    }

    #[test]
    fn a_level_triggered_input_follows_its_line() {
        let (mut pic, lines) = pic();
        pic.master.level_triggered = 1 << 5;
        lines[5].set(true);
        assert_eq!(pic.acknowledge(), 0x0d);
        pic.master.write(0, Width::B1, 0x20);
        assert!(pic.pending(), "still asserted, so it interrupts again");
        lines[5].set(false);
        assert!(!pic.pending());
        // Acknowledging a request that is gone is the spurious interrupt.
        assert_eq!(pic.acknowledge(), 0x0f);
    }

    #[test]
    fn auto_eoi_does_not_leave_in_service_set() {
        let (mut pic, lines) = pic();
        // Reinitialize master with ICW4 AEOI (bit 1) set.
        pic.master.write(0, Width::B1, 0x11);
        pic.master.write(1, Width::B1, 0x08);
        pic.master.write(1, Width::B1, 0x04);
        pic.master.write(1, Width::B1, 0x03); // 8086 mode + AEOI
        pic.master.write(1, Width::B1, 0x00);

        lines[4].pulse();
        lines[1].pulse();
        assert_eq!(pic.acknowledge(), 0x09);
        assert!(pic.pending(), "AEOI allows lower-priority IRQ immediately");
        assert_eq!(pic.acknowledge(), 0x0c);
        pic.master.write(0, Width::B1, 0x0b); // read ISR
        assert_eq!(pic.master.read(0, Width::B1), 0);
    }
}
