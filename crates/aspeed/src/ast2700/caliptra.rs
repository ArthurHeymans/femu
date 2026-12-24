//! Caliptra, the root of trust on the I/O die, seen from its SoC interface:
//! the mailbox (`0x14c6_0000`), the SHA accelerator (`0x14c6_1000`) and the
//! interface registers (`0x14c7_0000`).
//!
//! The core inside and its firmware are not executed. The mailbox commands
//! are answered from what the SoC gave it: an image is authorized if its
//! digest is the one in the manifest that the boot ROM handed over.

use femu_bus::{Device, Width};
use sha2::{Digest, Sha384, Sha512};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, little_endian::U32};

/// One image in the metadata collection of the authorization manifest.
#[derive(Clone, Debug, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
pub struct ImageMetadata {
    pub fw_id: U32,
    pub flags: U32,
    pub digest: [u8; 48],
}

#[derive(FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct AuthorizeAndStash {
    checksum: U32,
    fw_id: U32,
    measurement: [u8; 48],
    context: [u8; 48],
    svn: U32,
    flags: U32,
    source: U32,
}

/// Mailbox commands, by their four-character codes.
mod command {
    pub const AUTHORIZE_AND_STASH: u32 = u32::from_be_bytes(*b"ATSH");
    pub const SET_AUTH_MANIFEST: u32 = u32::from_be_bytes(*b"ATMN");
}

/// Results of `AUTHORIZE_AND_STASH`.
const AUTHORIZED: u32 = 0xdead_c0de;
const NOT_AUTHORIZED: u32 = 0x2152_3f21;
const HASH_MISMATCH: u32 = 0x8bfb_95cb;

/// The low bits of the mailbox status.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Status {
    #[default]
    Busy = 0,
    DataReady = 1,
    Failure = 3,
}

#[derive(Default)]
struct Mailbox {
    locked: bool,
    command: u32,
    length: u32,
    data: Vec<u8>,
    /// How much of the response the SoC has read.
    taken: usize,
    executing: bool,
    status: Status,
}

#[derive(Default)]
struct ShaAccelerator {
    locked: bool,
    mode: u32,
    length: u32,
    data: Vec<u8>,
    digest: [u32; 16],
    valid: bool,
}

impl ShaAccelerator {
    fn execute(&mut self) {
        self.data.truncate(self.length as usize);
        let digest = if self.mode & 1 == 0 {
            Sha384::digest(&self.data).to_vec()
        } else {
            Sha512::digest(&self.data).to_vec()
        };
        self.digest = [0; 16];
        for (word, bytes) in self.digest.iter_mut().zip(digest.as_chunks().0) {
            *word = u32::from_be_bytes(*bytes);
        }
        self.valid = true;
    }
}

#[derive(Default)]
pub struct Caliptra {
    images: Vec<ImageMetadata>,
    mailbox: Mailbox,
    sha: ShaAccelerator,
    /// What the model did that firmware cannot see.
    events: Vec<String>,
}

impl Caliptra {
    pub const SIZE: u64 = 0x2_0000;

    /// Takes the images of the manifest that the boot ROM verified.
    pub fn set_manifest(&mut self, images: Vec<ImageMetadata>) {
        self.images = images;
    }

    pub fn take_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    fn authorize(&mut self, request: &AuthorizeAndStash) -> u32 {
        let id = request.fw_id;
        match self.images.iter().find(|image| image.fw_id == id) {
            None => NOT_AUTHORIZED,
            Some(image) if image.digest == request.measurement => AUTHORIZED,
            Some(_) => HASH_MISMATCH,
        }
    }

    fn execute(&mut self) {
        self.mailbox.data.truncate(self.mailbox.length as usize);
        let input = std::mem::take(&mut self.mailbox.data);
        let output = match self.mailbox.command {
            command::AUTHORIZE_AND_STASH => AuthorizeAndStash::read_from_bytes(&input)
                .ok()
                .map(|request| self.authorize(&request).to_le_bytes().to_vec()),
            command::SET_AUTH_MANIFEST => {
                // Checksum and length come first.
                let manifest = input.get(8..).and_then(parse_manifest);
                manifest.map(|images| {
                    self.images = images;
                    Vec::new()
                })
            }
            _ => None,
        };
        let code = String::from_utf8_lossy(&self.mailbox.command.to_be_bytes()).into_owned();
        self.mailbox.taken = 0;
        match output {
            Some(output) => {
                self.mailbox.data = respond(&output);
                self.mailbox.length = self.mailbox.data.len() as u32;
                self.mailbox.status = Status::DataReady;
            }
            None => {
                self.events
                    .push(format!("CALIPTRA command {code:?} is not modelled: failed"));
                self.mailbox.status = Status::Failure;
            }
        }
    }

    fn read_mailbox(&mut self, offset: u64) -> u32 {
        let mailbox = &mut self.mailbox;
        match offset {
            // Reading the lock takes it.
            0x00 => u32::from(std::mem::replace(&mut mailbox.locked, true)),
            0x08 => mailbox.command,
            0x0c => mailbox.length,
            0x14 => {
                let word = mailbox.data.iter().skip(mailbox.taken).take(4);
                let word = word.enumerate();
                let value = word.fold(0, |value, (i, &byte)| value | u32::from(byte) << (8 * i));
                mailbox.taken += 4;
                value
            }
            0x18 => u32::from(mailbox.executing),
            0x1c => mailbox.status as u32 | u32::from(mailbox.locked) << 9,
            _ => 0,
        }
    }

    fn write_mailbox(&mut self, offset: u64, value: u32) {
        match offset {
            0x08 => {
                self.mailbox.command = value;
                self.mailbox.data.clear();
            }
            0x0c => self.mailbox.length = value,
            0x10 => self.mailbox.data.extend(value.to_le_bytes()),
            0x18 if value & 1 != 0 => {
                self.mailbox.executing = true;
                self.execute();
            }
            0x18 => self.mailbox = Mailbox::default(),
            _ => {}
        }
    }

    fn read_sha(&mut self, offset: u64) -> u32 {
        let sha = &mut self.sha;
        match offset {
            0x00 => u32::from(std::mem::replace(&mut sha.locked, true)),
            0x08 => sha.mode,
            0x10 => sha.length,
            0x1c => u32::from(sha.valid) | u32::from(sha.locked) << 1,
            0x20..0x60 => sha.digest[(offset - 0x20) as usize / 4],
            _ => 0,
        }
    }

    fn write_sha(&mut self, offset: u64, value: u32) {
        match offset {
            // Writing one releases the lock.
            0x00 if value & 1 != 0 => self.sha.locked = false,
            0x08 => self.sha.mode = value,
            0x10 => self.sha.length = value,
            0x14 => self.sha.data.extend(value.to_be_bytes()),
            0x18 if value & 1 != 0 => self.sha.execute(),
            0x60 if value & 1 != 0 => {
                self.sha = ShaAccelerator {
                    locked: self.sha.locked,
                    mode: self.sha.mode,
                    ..ShaAccelerator::default()
                };
            }
            _ => {}
        }
    }
}

/// Adds the header of a response: the checksum and the FIPS status, which is
/// zero while the self tests hold.
fn respond(output: &[u8]) -> Vec<u8> {
    let body = [&[0; 4], output].concat();
    let sum = body.iter().fold(0u32, |sum, &b| sum.wrapping_add(b.into()));
    [&sum.wrapping_neg().to_le_bytes()[..], &body].concat()
}

const MANIFEST_MARKER: &[u8] = b"NMTA";
/// Entries that a manifest always has room for.
const MANIFEST_IMAGES: usize = 127;

/// The image metadata of an authorization manifest: a count and entries that
/// fill the end of it, after keys and signatures whose size depends on the
/// version.
pub fn parse_manifest(manifest: &[u8]) -> Option<Vec<ImageMetadata>> {
    if !manifest.starts_with(MANIFEST_MARKER) {
        return None;
    }
    let entries = MANIFEST_IMAGES * size_of::<ImageMetadata>();
    let (_, rest) = manifest.split_at_checked(manifest.len().checked_sub(entries + 4)?)?;
    let (count, rest) = U32::read_from_prefix(rest).ok()?;
    let (images, _) = <[ImageMetadata]>::ref_from_prefix_with_elems(rest, MANIFEST_IMAGES).ok()?;
    images.get(..count.get() as usize).map(<[_]>::to_vec)
}

impl Device for Caliptra {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        const FLOW_STATUS: u64 = 0x3c;
        /// Ready for runtime commands and mailbox data.
        const READY: u32 = 1 << 29 | 1 << 28;
        u64::from(match offset {
            0x0000..0x1000 => self.read_mailbox(offset),
            0x1000..0x2000 => self.read_sha(offset - 0x1000),
            0x1_0000.. if offset - 0x1_0000 == FLOW_STATUS => READY,
            _ => 0,
        })
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0x0000..0x1000 => self.write_mailbox(offset, value as u32),
            0x1000..0x2000 => self.write_sha(offset - 0x1000, value as u32),
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0x0000..0x1000 => format!("mbox+{offset:#04x}"),
            0x1000..0x2000 => format!("sha+{:#04x}", offset - 0x1000),
            _ => format!("ifc+{:#05x}", offset - 0x1_0000),
        })
    }

    fn reset(&mut self) {
        *self = Self::default();
    }
}
