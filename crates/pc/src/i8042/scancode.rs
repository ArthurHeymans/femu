//! PS/2 Scancode Set 2 to Set 1 translation (IBM PC/AT i8042 translation).
//!
//! When bit 6 (`TRANSLATION`) of the i8042 controller configuration byte is set,
//! the controller translates incoming keyboard bytes from Scancode Set 2 to
//! Scancode Set 1, folding Set 2 break prefixes (`0xF0`) into bit 7 (`| 0x80`)
//! of the translated Set 1 code while passing through `0xE0`, `0xE1`, and
//! command responses (`0xFA`, `0xFE`, `0xAA`, `0xFC`, `0xEE`).

/// Stateful i8042 Set 2 -> Set 1 translator.
#[derive(Clone, Debug, Default)]
pub struct ScancodeTranslator {
    break_pending: bool,
}

impl ScancodeTranslator {
    pub const fn new() -> Self {
        Self {
            break_pending: false,
        }
    }

    pub fn reset(&mut self) {
        self.break_pending = false;
    }

    /// Feeds one byte from the keyboard port when translation is enabled.
    ///
    /// Returns `None` for the `0xF0` break prefix (which modifies the next
    /// byte), or `Some(translated_byte)` for all other bytes.
    pub fn translate(&mut self, byte: u8) -> Option<u8> {
        if byte == 0xf0 {
            self.break_pending = true;
            return None;
        }
        let is_break = core::mem::take(&mut self.break_pending);
        let mapped = SET2_TO_SET1[usize::from(byte)];
        let out = if mapped != 0 { mapped } else { byte };
        Some(if is_break { out | 0x80 } else { out })
    }
}

/// Complete IBM PC/AT i8042 Set 2 -> Set 1 translation table.
///
/// Entries with `0` pass through unchanged (e.g., `0xE0`, `0xE1`, `0xAA`,
/// `0xFA`, `0xFC`, `0xFE`, `0xEE`, `0xAB`). Note that `0x83` (F7) maps to
/// `0x41`, which also produces the real-hardware `0xAB 0x41` translated MF2
/// keyboard ID response from raw `0xAB 0x83`.
const SET2_TO_SET1: [u8; 256] = {
    let mut t = [0u8; 256];
    t[0x01] = 0x43; // F9
    t[0x02] = 0x41; // F7 (alternate / 84-key)
    t[0x03] = 0x3f; // F5
    t[0x04] = 0x3d; // F3
    t[0x05] = 0x3b; // F1
    t[0x06] = 0x3c; // F2
    t[0x07] = 0x58; // F12
    t[0x09] = 0x44; // F10
    t[0x0a] = 0x42; // F8
    t[0x0b] = 0x40; // F6
    t[0x0c] = 0x3e; // F4
    t[0x0d] = 0x0f; // Tab
    t[0x0e] = 0x29; // `
    t[0x11] = 0x38; // Left Alt / (E0) Right Alt
    t[0x12] = 0x2a; // Left Shift
    t[0x14] = 0x1d; // Left Ctrl / (E0) Right Ctrl
    t[0x15] = 0x10; // Q
    t[0x16] = 0x02; // 1
    t[0x1a] = 0x2c; // Z
    t[0x1b] = 0x1f; // S
    t[0x1c] = 0x1e; // A
    t[0x1d] = 0x11; // W
    t[0x1e] = 0x03; // 2
    t[0x21] = 0x2e; // C
    t[0x22] = 0x2d; // X
    t[0x23] = 0x20; // D
    t[0x24] = 0x12; // E
    t[0x25] = 0x05; // 4
    t[0x26] = 0x04; // 3
    t[0x29] = 0x39; // Space
    t[0x2a] = 0x2f; // V
    t[0x2b] = 0x21; // F
    t[0x2c] = 0x14; // T
    t[0x2d] = 0x13; // R
    t[0x2e] = 0x06; // 5
    t[0x31] = 0x31; // N
    t[0x32] = 0x30; // B
    t[0x33] = 0x23; // H
    t[0x34] = 0x22; // G
    t[0x35] = 0x15; // Y
    t[0x36] = 0x07; // 6
    t[0x3a] = 0x32; // M
    t[0x3b] = 0x24; // J
    t[0x3c] = 0x16; // U
    t[0x3d] = 0x08; // 7
    t[0x3e] = 0x09; // 8
    t[0x41] = 0x33; // ,
    t[0x42] = 0x25; // K
    t[0x43] = 0x17; // I
    t[0x44] = 0x18; // O
    t[0x45] = 0x0b; // 0
    t[0x46] = 0x0a; // 9
    t[0x49] = 0x34; // .
    t[0x4a] = 0x35; // /
    t[0x4b] = 0x26; // L
    t[0x4c] = 0x27; // ;
    t[0x4d] = 0x19; // P
    t[0x4e] = 0x0c; // -
    t[0x52] = 0x28; // '
    t[0x54] = 0x1a; // [
    t[0x55] = 0x0d; // =
    t[0x58] = 0x3a; // Caps Lock
    t[0x59] = 0x36; // Right Shift
    t[0x5a] = 0x1c; // Enter
    t[0x5b] = 0x1b; // ]
    t[0x5d] = 0x2b; // \
    t[0x61] = 0x56; // ISO 102nd key
    t[0x66] = 0x0e; // Backspace
    t[0x69] = 0x4f; // KP1 / (E0) End
    t[0x6b] = 0x4b; // KP4 / (E0) Left
    t[0x6c] = 0x47; // KP7 / (E0) Home
    t[0x70] = 0x52; // KP0 / (E0) Insert
    t[0x71] = 0x53; // KP. / (E0) Delete
    t[0x72] = 0x50; // KP2 / (E0) Down
    t[0x73] = 0x4c; // KP5
    t[0x74] = 0x4d; // KP6 / (E0) Right
    t[0x75] = 0x48; // KP8 / (E0) Up
    t[0x76] = 0x01; // Esc
    t[0x77] = 0x45; // Num Lock
    t[0x78] = 0x57; // F11
    t[0x79] = 0x4e; // KP+
    t[0x7a] = 0x51; // KP3 / (E0) Page Down
    t[0x7b] = 0x4a; // KP-
    t[0x7c] = 0x37; // KP*
    t[0x7d] = 0x49; // KP9 / (E0) Page Up
    t[0x7e] = 0x46; // Scroll Lock
    t[0x83] = 0x41; // F7 (and MF2 ID second byte 0x83 -> 0x41)
    t[0x84] = 0x54; // SysRq (Alt + PrintScreen)
    t
};

/// Common PS/2 Scancode Set 2 make codes for test injection.
pub mod set2 {
    pub const ESC: u8 = 0x76;
    pub const ENTER: u8 = 0x5a;
    pub const LSHIFT: u8 = 0x12;
    pub const LCTRL: u8 = 0x14;
    pub const LALT: u8 = 0x11;
    pub const CAPS_LOCK: u8 = 0x58;
    pub const KEY_S: u8 = 0x1b;
    pub const KEY_Q: u8 = 0x15;
    pub const KEY_F: u8 = 0x2b;
    pub const KEY_A: u8 = 0x1c;
    pub const UP: u8 = 0x75;
    pub const DOWN: u8 = 0x72;
    pub const LEFT: u8 = 0x6b;
    pub const RIGHT: u8 = 0x74;
    pub const HOME: u8 = 0x6c;
    pub const END: u8 = 0x69;
    pub const PAGE_UP: u8 = 0x7d;
    pub const PAGE_DOWN: u8 = 0x7a;

    /// Set 2 Pause/Break sequence (8 bytes -> translates to 6 Set 1 bytes:
    /// `E1 1D 45 E1 9D C5`).
    pub const PAUSE_BREAK: &[u8] = &[0xe1, 0x14, 0x77, 0xe1, 0xf0, 0x14, 0xf0, 0x77];
}
