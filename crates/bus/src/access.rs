//! An access whose address is resolved: which register, and what came of it.

use std::borrow::Cow;

use crate::windows::{Access, Windows};
use crate::{Device, Width};

/// Where the accesses of a system on a board go. Finding out changes nothing.
/// Only [`access`](Self::access) does.
pub trait Platform {
    type Access: Access;
    /// A range of addresses with registers behind it.
    type Window: Copy + PartialEq;
    /// A register block, down to the instance.
    type Register: Copy;

    /// What memory addresses reach, by priority. The machine compares this
    /// with the last one after everything that could change it.
    fn windows(&self, windows: &mut Windows<Self::Window, Self::Access>);

    /// The register at `offset` in a window. Reading an index register for
    /// this is fine, changing anything is not.
    fn register(&self, window: Self::Window, offset: u64) -> Option<Target<Self::Register>>;

    fn access(&mut self, target: &Target<Self::Register>, access: Self::Access, op: Op)
    -> Response;

    /// What the access log calls the block.
    fn label(&self, target: &Target<Self::Register>) -> Cow<'static, str>;

    /// The name of the register in the block, for the access log.
    fn name(&self, _target: &Target<Self::Register>) -> Option<String> {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Read(Width),
    Write(Width, u64),
}

impl Op {
    pub fn width(self) -> Width {
        let (Self::Read(width) | Self::Write(width, _)) = self;
        width
    }
}

/// The register an access goes to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target<R> {
    pub register: R,
    pub offset: u64,
}

/// What came of an access, and how much of it the model knows. The masks
/// have one bit per byte of the access.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Response {
    /// What a read returned.
    pub value: u64,
    /// Bytes that only keep what is written to them.
    pub stored: u8,
    /// Bytes no model claims.
    pub unknown: u8,
}

/// Carries out an access to a device that knows only its own registers.
pub fn drive(device: &mut dyn Device, offset: u64, op: Op) -> Response {
    let value = match op {
        Op::Read(width) => device.read(offset, width) & width.mask(),
        Op::Write(width, value) => {
            device.write(offset, width, value & width.mask());
            0
        }
    };
    let bytes = 0..op.width().bytes();
    let stored = bytes.filter(|&byte| {
        let at = offset.checked_add(byte);
        at.is_some_and(|at| device.storage_only(at))
    });
    Response {
        value,
        stored: stored.fold(0, |mask, byte| mask | 1 << byte),
        unknown: 0,
    }
}
