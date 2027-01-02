//! Stands in for the boot ROM: finds the eGON image on the SD card, checks it
//! as the ROM does and copies it to SRAM.

/// Where the ROM leaves the number of the boot medium in the header.
const MEDIUM: usize = 0x28;
const MAGIC: &[u8] = b"eGON.BT0";
/// The checksum field counts as this in the sum.
const STAMP: u32 = 0x5f0a_6c39;
const BLOCK: usize = 512;

/// A place on the SD card where the ROM looks for an image.
#[derive(Clone, Copy, Debug)]
pub struct Slot {
    pub offset: usize,
    /// How the ROM tells the image that it came from here.
    pub medium: u8,
}

/// 8 KiB into the card.
pub const SD: Slot = Slot {
    offset: 0x2000,
    medium: 0x00,
};
/// 128 KiB into the card, out of the way of a GPT.
pub const SD_HIGH: Slot = Slot {
    offset: 0x2_0000,
    medium: 0x10,
};

fn word(bytes: &[u8], at: usize) -> Option<u32> {
    let bytes = bytes.get(at..at + 4)?;
    Some(u32::from_le_bytes(bytes.try_into().ok()?))
}

/// The image at `slot`, or what the ROM does not like about it.
fn image(card: &[u8], slot: Slot, sram_len: usize) -> Result<Vec<u8>, String> {
    let image = card.get(slot.offset..).unwrap_or_default();
    if image.get(4..12) != Some(MAGIC) {
        return Err("no eGON header".into());
    }
    let (Some(sum), Some(len)) = (word(image, 12), word(image, 16)) else {
        return Err("the card ends in the header".into());
    };
    let len = len as usize;
    if len == 0 || !len.is_multiple_of(BLOCK) || len > sram_len {
        return Err(format!("{len:#x} bytes do not fit the SRAM or a block"));
    }
    let image = image.get(..len).ok_or("the card ends in the image")?;
    let (words, _) = image.as_chunks();
    let words = words.iter().map(|&word| u32::from_le_bytes(word));
    let total = words.fold(STAMP, u32::wrapping_add).wrapping_sub(sum);
    if total != sum {
        return Err(format!(
            "checksum {sum:#010x}, but the image has {total:#010x}"
        ));
    }
    let mut image = image.to_vec();
    image[MEDIUM] = slot.medium;
    Ok(image)
}

/// What the ROM copies to SRAM from the first good slot.
pub fn load(card: &[u8], slots: &[Slot], sram_len: usize) -> Result<Vec<u8>, String> {
    let mut complaints = Vec::new();
    for &slot in slots {
        match image(card, slot, sram_len) {
            Ok(image) => return Ok(image),
            Err(why) => complaints.push(format!("at {:#x}: {why}", slot.offset)),
        }
    }
    Err(format!(
        "the boot ROM finds no image: {}",
        complaints.join("; ")
    ))
}
