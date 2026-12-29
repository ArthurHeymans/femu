//! Memory that software handed to a device, which it may not touch before the
//! device is done with it.
//!
//! The device's model knows from its protocol which memory that is and until
//! when. The machine shows it every access of a processor to memory. Real
//! hardware does not complain about a wrong access: it corrupts data, and only
//! sometimes.

use std::cell::RefCell;
use std::fmt;
use std::ops::Range;
use std::rc::Rc;

/// What the device does with memory it was lent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoanUse {
    /// The processor may read it too.
    Reads,
    /// What the processor reads there is not the result yet.
    Writes,
}

#[derive(Debug)]
struct Loan {
    task: u32,
    label: &'static str,
    range: Range<u64>,
    usage: LoanUse,
    read_reported: bool,
    write_reported: bool,
}

/// The first wrong read or write of one piece of lent memory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoanViolation {
    /// The task it was lent for, as the device numbers them.
    pub task: u32,
    pub label: &'static str,
    pub range: Range<u64>,
    pub addr: u64,
    pub write: bool,
    /// Which processor did it, and where in its program.
    pub by: String,
}

impl fmt::Display for LoanViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let did = if self.write { "wrote" } else { "read" };
        let Self {
            by, label, addr, ..
        } = self;
        let Range { start, end } = self.range;
        write!(
            f,
            "{by} {did} {addr:#x} in the {label} {start:#x}..{end:#x} before it was done"
        )
    }
}

#[derive(Debug, Default)]
struct State {
    loans: Vec<Loan>,
    violations: Vec<LoanViolation>,
}

/// The memory one device was lent. Clones are the same list.
#[derive(Debug, Clone, Default)]
pub struct Loans(Rc<RefCell<State>>);

impl Loans {
    /// Lends `range` of physical memory to the device for `task`.
    pub fn lend(&self, task: u32, label: &'static str, range: Range<u64>, usage: LoanUse) {
        if range.is_empty() {
            return;
        }
        self.0.borrow_mut().loans.push(Loan {
            task,
            label,
            range,
            usage,
            read_reported: false,
            write_reported: false,
        });
    }

    /// Gives back the memory of every task that is not `running` any more.
    pub fn keep(&self, mut running: impl FnMut(u32) -> bool) {
        self.0.borrow_mut().loans.retain(|loan| running(loan.task));
    }

    /// Checks an access by a processor. `by` says which and where.
    pub fn check(&self, range: Range<u64>, write: bool, by: impl Fn() -> String) {
        if range.is_empty() {
            return;
        }
        let State { loans, violations } = &mut *self.0.borrow_mut();
        for loan in loans {
            let overlaps = loan.range.start < range.end && range.start < loan.range.end;
            let reported = if write {
                &mut loan.write_reported
            } else {
                &mut loan.read_reported
            };
            if !overlaps || *reported || !write && loan.usage == LoanUse::Reads {
                continue;
            }
            *reported = true;
            violations.push(LoanViolation {
                task: loan.task,
                label: loan.label,
                range: loan.range.clone(),
                addr: range.start,
                write,
                by: by(),
            });
        }
    }

    pub fn take_violations(&self) -> Vec<LoanViolation> {
        std::mem::take(&mut self.0.borrow_mut().violations)
    }
}
