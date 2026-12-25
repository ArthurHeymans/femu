//! ASPEED's interrupt controllers, which collect lines for the GIC.
//!
//! INTC1 on the I/O die gathers its devices into groups. Each group is one
//! input of INTC0 on the CPU die, which passes it on to a GIC interrupt.

use femu_bus::{Device, Line, Width};

/// One pair of enable and status registers.
struct Group {
    inputs: Vec<(u32, Line)>,
    enable: u32,
    /// Stays set until software clears it, even if the input falls.
    status: u32,
    outputs: Outputs,
}

enum Outputs {
    /// One line for all inputs.
    Shared(Line),
    /// Each input has its own line.
    Separate(Vec<Line>),
}

impl Group {
    fn new(outputs: Outputs) -> Self {
        Self {
            inputs: Vec::new(),
            enable: 0,
            status: 0,
            outputs,
        }
    }

    fn sample(&mut self) {
        for (bit, line) in &self.inputs {
            if line.level() {
                self.status |= 1 << bit;
            }
        }
        let active = self.status & self.enable;
        match &self.outputs {
            Outputs::Shared(line) => line.set(active != 0),
            Outputs::Separate(lines) => {
                for (i, line) in lines.iter().enumerate() {
                    line.set(active >> i & 1 != 0);
                }
            }
        }
    }
}

pub struct Intc {
    name: &'static str,
    /// Where the registers of the first group are, and how far apart.
    base: u64,
    groups: Vec<Group>,
    /// The other registers: protection, and the reset interrupts.
    rest: [u32; 0x4000 / 4],
}

impl Intc {
    pub const GROUPS: usize = 6;
    pub const GIC_INPUTS: usize = 10;

    /// INTC0, with one output for each GIC interrupt from 192.
    pub fn cpu_die() -> Self {
        let outputs = (0..Self::GIC_INPUTS).map(|_| Line::new()).collect();
        Self {
            name: "intc0",
            base: 0x1b00,
            groups: vec![Group::new(Outputs::Separate(outputs))],
            rest: [0; 0x4000 / 4],
        }
    }

    /// INTC1, with one output for each group.
    pub fn io_die() -> Self {
        let group = |_| Group::new(Outputs::Shared(Line::new()));
        Self {
            name: "intc1",
            base: 0x100,
            groups: (0..Self::GROUPS).map(group).collect(),
            rest: [0; 0x4000 / 4],
        }
    }

    pub fn connect(&mut self, group: usize, bit: u32, line: Line) {
        self.groups[group].inputs.push((bit, line));
    }

    /// The output lines, of the groups or of the inputs of the only group.
    pub fn outputs(&self) -> Vec<Line> {
        self.groups
            .iter()
            .flat_map(|group| match &group.outputs {
                Outputs::Shared(line) => vec![line.clone()],
                Outputs::Separate(lines) => lines.clone(),
            })
            .collect()
    }

    pub fn sample(&mut self) {
        for group in &mut self.groups {
            group.sample();
        }
    }

    fn group(&mut self, offset: u64) -> Option<(&mut Group, u64)> {
        let at = offset.checked_sub(self.base)?;
        let group = self.groups.get_mut((at / 0x10) as usize)?;
        (at % 0x10 < 8).then_some((group, at % 0x10))
    }
}

impl Device for Intc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        u64::from(match self.group(offset) {
            Some((group, 0)) => group.enable,
            Some((group, _)) => group.status,
            None => self.rest[offset as usize / 4],
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let value = value as u32;
        match self.group(offset) {
            Some((group, 0)) => group.enable = value,
            Some((group, _)) => group.status &= !value,
            None => self.rest[offset as usize / 4] = value,
        }
        self.sample();
    }

    fn storage_only(&self, offset: u64) -> bool {
        let groups = self.base..self.base + 0x10 * self.groups.len() as u64;
        !groups.contains(&offset)
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = self.name;
        Some(match offset.checked_sub(self.base) {
            Some(at) if at / 0x10 < self.groups.len() as u64 => {
                let register = if at % 0x10 < 4 { "enable" } else { "status" };
                format!("{name}[{}].{register}", at / 0x10)
            }
            _ => format!("{name}+{offset:#05x}"),
        })
    }

    fn reset(&mut self) {
        self.rest = [0; 0x4000 / 4];
        for group in &mut self.groups {
            (group.enable, group.status) = (0, 0);
        }
        self.sample();
    }
}
