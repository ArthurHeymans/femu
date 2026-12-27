//! Broken hardware on request: registers that read wrong, never change or
//! lose what is written to them, to see what firmware does about it.

use std::cell::RefCell;
use std::rc::Rc;
use std::str::FromStr;

/// Where the guest addresses a register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultSpace {
    Memory,
    Io,
    Msr,
    /// AMD's system management network, behind the host bridge.
    Smn,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Effect {
    /// Reads this.
    Value(u64),
    /// These bits read inverted.
    Flip(u64),
    /// Keeps reading what it did when the fault began.
    Stuck(Option<u64>),
    /// Writes don't arrive.
    Lost,
}

/// A register that is broken for some of its accesses. The access has to
/// start at the register's own address.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Fault {
    space: FaultSpace,
    addr: u64,
    effect: Effect,
    /// Reads, or writes for [`Effect::Lost`], that still work before it.
    healthy: u64,
    /// Those it breaks after them.
    broken: u64,
}

impl FromStr for Fault {
    type Err = String;

    /// `<mem|io|msr|smn>:<address>=<value|^bits|stuck|lost>[@<healthy>[+<broken>]]`,
    /// the address and value in hex.
    fn from_str(raw: &str) -> Result<Self, String> {
        let bad = || {
            format!(
                "{raw}: a fault is <mem|io|msr|smn>:<hex address>=\
                 <hex value|^hex bits|stuck|lost>[@<healthy>[+<broken>]]"
            )
        };
        let hex = |text: &str| {
            let digits = text.strip_prefix("0x").or_else(|| text.strip_prefix("0X"));
            u64::from_str_radix(digits.unwrap_or(text), 16).map_err(|_| bad())
        };
        let (space, rest) = raw.split_once(':').ok_or_else(bad)?;
        let (addr, rest) = rest.split_once('=').ok_or_else(bad)?;
        let (effect, when) = rest.split_once('@').unwrap_or((rest, "0"));
        let (healthy, broken) = match when.split_once('+') {
            Some((healthy, broken)) => (healthy, broken.parse().map_err(|_| bad())?),
            None => (when, u64::MAX),
        };
        Ok(Self {
            space: match space {
                "mem" => FaultSpace::Memory,
                "io" => FaultSpace::Io,
                "msr" => FaultSpace::Msr,
                "smn" => FaultSpace::Smn,
                _ => return Err(bad()),
            },
            addr: hex(addr)?,
            effect: match effect {
                "stuck" => Effect::Stuck(None),
                "lost" => Effect::Lost,
                _ => match effect.strip_prefix('^') {
                    Some(bits) => Effect::Flip(hex(bits)?),
                    None => Effect::Value(hex(effect)?),
                },
            },
            healthy: healthy.parse().map_err(|_| bad())?,
            broken,
        })
    }
}

impl Fault {
    /// Whether it breaks the access that comes now.
    fn strikes(&mut self) -> bool {
        if self.healthy > 0 {
            self.healthy -= 1;
            return false;
        }
        let strikes = self.broken > 0;
        self.broken = self.broken.saturating_sub(1);
        strikes
    }
}

/// The faults of a machine. Clones share them, and so do the boots of one
/// run: a reset repairs nothing.
#[derive(Debug, Clone, Default)]
pub struct Faults(Rc<RefCell<Vec<Fault>>>);

impl Faults {
    pub fn new(faults: Vec<Fault>) -> Self {
        Self(Rc::new(RefCell::new(faults)))
    }

    /// What the guest reads at `addr`, where the hardware has `value`.
    pub fn read(&self, space: FaultSpace, addr: u64, value: u64) -> u64 {
        let mut faults = self.0.borrow_mut();
        let here = faults.iter_mut().filter(|fault| {
            (fault.space, fault.addr) == (space, addr) && fault.effect != Effect::Lost
        });
        here.fold(value, |value, fault| {
            if !fault.strikes() {
                return value;
            }
            match &mut fault.effect {
                Effect::Value(wrong) => *wrong,
                Effect::Flip(bits) => value ^ *bits,
                Effect::Stuck(first) => *first.get_or_insert(value),
                Effect::Lost => value,
            }
        })
    }

    /// Whether a write to `addr` is lost.
    pub fn loses(&self, space: FaultSpace, addr: u64) -> bool {
        let mut faults = self.0.borrow_mut();
        faults
            .iter_mut()
            .filter(|fault| {
                (fault.space, fault.addr) == (space, addr) && fault.effect == Effect::Lost
            })
            // Not `any`, which stops: each of them counts the access.
            .filter_map(|fault| fault.strikes().then_some(()))
            .count()
            > 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fault_strikes_its_own_accesses_only() {
        let faults = Faults::new(
            ["smn:3b1057c=ff@1+2", "msr:c0010015=lost", "mem:10=stuck@1"]
                .map(|raw| raw.parse().unwrap())
                .to_vec(),
        );
        let smu = || faults.read(FaultSpace::Smn, 0x03b1_057c, 1);
        assert_eq!([smu(), smu(), smu(), smu()], [1, 0xff, 0xff, 1]);
        assert_eq!(faults.read(FaultSpace::Memory, 0x03b1_057c, 1), 1);
        assert!(faults.loses(FaultSpace::Msr, 0xc001_0015));
        assert!(!faults.loses(FaultSpace::Smn, 0x03b1_057c));
        let counter = |now| faults.read(FaultSpace::Memory, 0x10, now);
        assert_eq!([counter(1), counter(2), counter(3)], [1, 2, 2]);
        assert!("pci:0=1".parse::<Fault>().is_err());
        assert!("io:80=stuck@x".parse::<Fault>().is_err());
    }
}
