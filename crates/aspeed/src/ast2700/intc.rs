//! ASPEED's interrupt controllers, which collect lines for the GIC.
//!
//! INTC1 on the I/O die gathers its devices into groups. Each group is one
//! input of INTC0 on the CPU die, which passes it on to the processor. Both
//! have a bank of registers for each processor that can take interrupts.

use femu_bus::{Device, Line, Width};

/// Who the interrupts of a bank are for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Ca35,
    Ssp,
    Tsp,
}

impl Target {
    pub const ALL: [Self; 3] = [Self::Ca35, Self::Ssp, Self::Tsp];
}

/// One pair of enable and status registers.
struct Group {
    /// Where the registers are.
    at: u64,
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
    fn new(at: u64, outputs: Outputs) -> Self {
        Self {
            at,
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
    /// The groups of each target, one target after the other.
    groups: Vec<Group>,
    /// The other registers: protection, and the reset interrupts.
    rest: [u32; 0x4000 / 4],
}

impl Intc {
    pub const GROUPS: usize = 6;
    pub const GIC_INPUTS: usize = 10;

    /// INTC0. Each input has an output for each target.
    pub fn cpu_die() -> Self {
        let group = |at| {
            let outputs = (0..Self::GIC_INPUTS).map(|_| Line::new()).collect();
            Group::new(at, Outputs::Separate(outputs))
        };
        Self {
            name: "intc0",
            groups: [0x1b00, 0x2b00, 0x3b00].map(group).into(),
            rest: [0; 0x4000 / 4],
        }
    }

    /// INTC1, with one output for each group.
    pub fn io_die() -> Self {
        let at = |bank: u64| (0..Self::GROUPS as u64).map(move |n| bank + 0x10 * n);
        let group = |at| Group::new(at, Outputs::Shared(Line::new()));
        Self {
            name: "intc1",
            groups: [0x100, 0x180, 0x200]
                .into_iter()
                .flat_map(at)
                .map(group)
                .collect(),
            rest: [0; 0x4000 / 4],
        }
    }

    fn per_target(&self) -> usize {
        self.groups.len() / Target::ALL.len()
    }

    /// Connects a device to bit `bit` of a group, for all targets.
    pub fn connect(&mut self, group: usize, bit: u32, line: Line) {
        let step = self.per_target();
        for group in self.groups.iter_mut().skip(group).step_by(step) {
            group.inputs.push((bit, line.clone()));
        }
    }

    /// Connects an input that only `target` has.
    pub fn connect_for(&mut self, target: Target, group: usize, bit: u32, line: Line) {
        let step = self.per_target();
        self.groups[target as usize * step + group]
            .inputs
            .push((bit, line));
    }

    /// The output lines for `target`.
    pub fn outputs(&self, target: Target) -> Vec<Line> {
        let step = self.per_target();
        let groups = self.groups.iter().skip(target as usize * step).take(step);
        groups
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
        let mut groups = self.groups.iter_mut();
        let group = groups.find(|group| (group.at..group.at + 8).contains(&offset))?;
        let register = offset - group.at;
        Some((group, register))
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
        !self
            .groups
            .iter()
            .any(|group| (group.at..group.at + 8).contains(&offset))
    }

    fn name(&self, offset: u64) -> Option<String> {
        let step = self.per_target();
        let mut groups = self.groups.iter().enumerate();
        let group = groups.find(|(_, group)| (group.at..group.at + 8).contains(&offset));
        Some(match group {
            Some((n, group)) => {
                let register = if offset == group.at {
                    "enable"
                } else {
                    "status"
                };
                format!(
                    "{}.{:?}[{}].{register}",
                    self.name,
                    Target::ALL[n / step],
                    n % step
                )
            }
            None => format!("{}+{offset:#05x}", self.name),
        })
    }

    fn reset(&mut self) {
        self.rest = [0; 0x4000 / 4];
        for group in self.groups.iter_mut() {
            (group.enable, group.status) = (0, 0);
        }
        self.sample();
    }
}
