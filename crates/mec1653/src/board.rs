//! The remaining T480 pads, non-burst EEPROM reads and VBAT control registers.
//! Addresses are absolute. Unsupported modes are not stored as if implemented.

use femu_core::Coverage;

#[derive(Default)]
enum EepromMode {
    #[default]
    Standby,
    Reading,
    Ready(u8),
}

/// DS00001592B §15.6: one outstanding synchronous read, no write or erase.
struct Eeprom {
    bytes: Box<[u8; 2048]>,
    mode: EepromMode,
}

impl Eeprom {
    fn read(&mut self, addr: u32) -> Option<u32> {
        match (addr, &self.mode) {
            (0xf02c0c, _) => Some(0), // neither FIFO full, synchronous device idle
            (0xf02c00, EepromMode::Ready(byte)) => {
                let value = *byte;
                self.mode = EepromMode::Reading;
                Some(u32::from(value))
            }
            _ => None,
        }
    }

    fn write(&mut self, addr: u32, value: u32) -> bool {
        self.mode = match (addr, value, &self.mode) {
            (0xf02c0c, v, _) if v & !0x300 == 0 => return true, // W1C command and busy errors
            (0xf02c08, 0, _) => EepromMode::Standby,
            (0xf02c08, 1, EepromMode::Standby) => EepromMode::Reading,
            (0xf02c04, 0..=2047, EepromMode::Reading) => {
                EepromMode::Ready(self.bytes[value as usize])
            }
            _ => return false,
        };
        true
    }
}

/// VBAT-powered control interface, DS00001592B §34 (MEC1632 sibling).
///
/// The T480 inputs are held deasserted (high) since VBAT POR: no button or
/// lid edge reaches VCI during the modeled boot. §34.7.1 sets every latch to
/// deasserted on VBAT POR and asserts one only when its pin goes low, so all
/// latches stay deasserted and edge detectors stay clear (§34.11.6/7).
///
/// §34.11.3 leaves reads of the latch-reset strobe undefined. A strobe only
/// deasserts latches, which are already deasserted, so any written mask is a
/// no-op here. The read therefore returns undetermined bits that the machine
/// fills. A latch that is asserted makes the read strict again.
struct Vci {
    enable: u32,
    latch_enable: u32,
    polarity: u32,
    buffers: u32,
    /// Latched VCI_IN[5:0]# state, 1 = deasserted.
    latches: u8,
    /// Strobe writes that changed a latch. Zero on every modeled path.
    effective_strobes: u64,
    pub strobes: Vec<u8>,
}

/// RTC with date and DST, DS00001592B §23. Every register resets on VBAT_POR
/// (§23.5.3), the cold-start scenario of this machine. Only RTC Control
/// (§23.9.15) is modeled; enabling the block would start a clock that is not.
#[derive(Default)]
struct Rtc {
    control: u8,
}

pub const RTC_CONTROL: u32 = 0xff4410;
const GPIO_INPUT: u32 = 0xf0c700;
const PIN_ALT_DATA: u32 = 1 << 16;
const PIN_INPUT: u32 = 1 << 24;
const PIN_PAD_BITS: u32 = PIN_ALT_DATA | PIN_INPUT;
const GPIO_INPUT_END: u32 = 0xf0c717;

impl Rtc {
    fn read(&self, addr: u32) -> Option<u32> {
        (addr == RTC_CONTROL).then_some(u32::from(self.control))
    }

    fn write(&mut self, addr: u32, value: u32) -> bool {
        // Bit 1 (soft reset) self-clears and resets only unmodeled registers.
        if addr != RTC_CONTROL || value > 0xff || value & 1 != 0 {
            return false;
        }
        self.control = value as u8 & 0x0c;
        true
    }
}

const VCI_INPUTS: u8 = 0x3f;
pub const VCI_LATCH_RESET: u32 = 0xf0d008;

impl Default for Vci {
    fn default() -> Self {
        Self {
            enable: 0xf,
            latch_enable: 0x30,
            polarity: 0,
            buffers: 0,
            latches: VCI_INPUTS,
            effective_strobes: 0,
            strobes: Vec::new(),
        }
    }
}

impl Vci {
    fn config(&mut self, addr: u32) -> Option<&mut u32> {
        match addr {
            0xf0d004 => Some(&mut self.latch_enable),
            0xf0d00c => Some(&mut self.enable),
            0xf0d014 => Some(&mut self.polarity),
            0xf0d020 => Some(&mut self.buffers),
            _ => None,
        }
    }

    /// §34.7.2: polarity inversion precedes latching, so an enabled, latched
    /// input held high becomes active (low) when its polarity bit is set.
    fn latch_inputs(&mut self) {
        let active = self.polarity & self.enable & self.latch_enable;
        self.latches &= !(active as u8);
    }

    fn quiescent(&self) -> bool {
        self.latches == VCI_INPUTS
    }

    fn read(&mut self, addr: u32) -> Option<u32> {
        match addr {
            VCI_LATCH_RESET => self.quiescent().then_some(0),
            // No input edges since VBAT POR.
            0xf0d018 | 0xf0d01c => Some(0),
            _ => self.config(addr).map(|reg| *reg),
        }
    }

    fn undetermined(&self, addr: u32) -> u32 {
        match addr {
            VCI_LATCH_RESET => u32::from(VCI_INPUTS),
            _ => 0,
        }
    }

    fn write(&mut self, addr: u32, value: u32) -> bool {
        if value > 0x3f {
            return false;
        }
        if let Some(reg) = self.config(addr) {
            *reg = value;
            self.latch_inputs();
            return true;
        }
        match addr {
            VCI_LATCH_RESET => {
                let before = self.latches;
                self.latches |= value as u8;
                self.latch_inputs(); // a still-active input re-asserts at once
                if self.latches != before {
                    self.effective_strobes += 1;
                }
                self.strobes.push(value as u8);
                true
            }
            // RWC edge status. Nothing is pending to clear.
            0xf0d018 | 0xf0d01c => true,
            _ => false,
        }
    }
}

/// Remaining MEC1632 DS00001592B Table 24-2 POR values (sibling manual,
/// not T480 measurements). Pads owned by other models are omitted.
const MEC1632_PIN_POR: &[(u32, u32)] = &[
    (0xf0c414, 0x0),    // GPIO005
    (0xf0c418, 0x0),    // GPIO006
    (0xf0c41c, 0x0),    // GPIO007
    (0xf0c420, 0x0),    // GPIO010
    (0xf0c424, 0x0),    // GPIO011
    (0xf0c430, 0x0),    // GPIO014
    (0xf0c434, 0x0),    // GPIO015
    (0xf0c438, 0x0),    // GPIO016
    (0xf0c44c, 0x0),    // GPIO023
    (0xf0c450, 0x0),    // GPIO024
    (0xf0c474, 0x0),    // GPIO035
    (0xf0c484, 0x0),    // GPIO041
    (0xf0c48c, 0x0),    // GPIO043
    (0xf0c4a4, 0x0),    // GPIO051
    (0xf0c4a8, 0x0),    // GPIO052
    (0xf0c4ac, 0x0),    // GPIO053
    (0xf0c4b4, 0x0),    // GPIO055
    (0xf0c4b8, 0x0),    // GPIO056
    (0xf0c4bc, 0x1000), // GPIO057
    (0xf0c4c0, 0x0),    // GPIO060
    (0xf0c4c4, 0x0),    // GPIO061
    (0xf0c4cc, 0x1000), // GPIO063
    (0xf0c4d0, 0x1000), // GPIO064
    (0xf0c4d4, 0x1000), // GPIO065
    (0xf0c4d8, 0x1000), // GPIO066
    (0xf0c4dc, 0x1000), // GPIO067
    (0xf0c4e0, 0x0),    // GPIO070
    (0xf0c4e4, 0x0),    // GPIO071
    (0xf0c4e8, 0x0),    // GPIO072
    (0xf0c4ec, 0x0),    // GPIO073
    (0xf0c4f0, 0x0),    // GPIO074
    (0xf0c4f4, 0x0),    // GPIO075
    (0xf0c4f8, 0x0),    // GPIO076
    (0xf0c510, 0x1000), // GPIO104
    (0xf0c514, 0x1000), // GPIO105
    (0xf0c524, 0x0),    // GPIO111
    (0xf0c530, 0x0),    // GPIO114
    (0xf0c534, 0x0),    // GPIO115
    (0xf0c55c, 0x1000), // GPIO127
    (0xf0c560, 0x0),    // GPIO130
    (0xf0c564, 0x0),    // GPIO131
    (0xf0c56c, 0x0),    // GPIO133
    (0xf0c570, 0x0),    // GPIO134
    (0xf0c584, 0x0),    // GPIO141
    (0xf0c588, 0x0),    // GPIO142
    (0xf0c590, 0x0),    // GPIO144
    (0xf0c594, 0x0),    // GPIO145
    (0xf0c598, 0x0),    // GPIO146
    (0xf0c59c, 0x0),    // GPIO147
    (0xf0c5a0, 0x0),    // GPIO150
    (0xf0c5a8, 0x0),    // GPIO152
    (0xf0c5ac, 0x0),    // GPIO153
    (0xf0c5b0, 0x0),    // GPIO154
    (0xf0c5b4, 0x0),    // GPIO155
    (0xf0c5c8, 0x1000), // GPIO162
    (0xf0c5d0, 0x1000), // GPIO164
    (0xf0c5d8, 0x0),    // GPIO166
    (0xf0c5f0, 0x0),    // GPIO174
    (0xf0c5f4, 0x0),    // GPIO175
    (0xf0c600, 0x1000), // GPIO200
    (0xf0c608, 0x1000), // GPIO202
    (0xf0c610, 0x1000), // GPIO204
    (0xf0c618, 0x1000), // GPIO206
    (0xf0c61c, 0x1000), // GPIO207
    (0xf0c620, 0x1000), // GPIO210
    (0xf0c628, 0x1000), // GPIO212
    (0xf0c62c, 0x1000), // GPIO213
    (0xf0c630, 0x1000), // GPIO214
    (0xf0c634, 0x1000), // GPIO215
    (0xf0c638, 0x1000), // GPIO216
    (0xf0c640, 0x0),    // GPIO220
    (0xf0c648, 0x0),    // GPIO222
    (0xf0c64c, 0x0),    // GPIO223
    (0xf0c674, 0x1000), // GPIO235
];

// Pin control words first reached by stock and replacement. GPIO numbers
// in the schematic are octal. Keep mux configuration separate from levels.
fn pin_reset(addr: u32) -> Option<u32> {
    match addr {
        0xf0c400 | 0xf0c5c4 | 0xf0c5cc | 0xf0c5e0 | 0xf0c604 | 0xf0c60c | 0xf0c614 | 0xf0c624
        | 0xf0c63c | 0xf0c670 => Some(0x1000),
        0xf0c5e4 => Some(0x1001),
        0xf0c4c8 => Some(0x200),
        0xf0c404 | 0xf0c40c | 0xf0c410 | 0xf0c428 | 0xf0c42c | 0xf0c43c | 0xf0c440 | 0xf0c444
        | 0xf0c448 | 0xf0c454 | 0xf0c458 | 0xf0c45c | 0xf0c460 | 0xf0c464 | 0xf0c468 | 0xf0c46c
        | 0xf0c470 | 0xf0c478 | 0xf0c480 | 0xf0c488 | 0xf0c490 | 0xf0c494 | 0xf0c498 | 0xf0c49c
        | 0xf0c4a0 | 0xf0c4b0 | 0xf0c51c | 0xf0c520 | 0xf0c528 | 0xf0c52c | 0xf0c540 | 0xf0c544
        | 0xf0c548 | 0xf0c54c | 0xf0c550 | 0xf0c554 | 0xf0c558 | 0xf0c568 | 0xf0c574 | 0xf0c580
        | 0xf0c58c | 0xf0c5a4 | 0xf0c5b8 | 0xf0c5bc | 0xf0c5d4 | 0xf0c5ec | 0xf0c650 | 0xf0c654
        | 0xf0c658 => Some(0),
        _ => MEC1632_PIN_POR
            .iter()
            .find(|&&(a, _)| a == addr)
            .map(|&(_, v)| v),
    }
}

pub(crate) struct Board {
    pins: [u32; 192],
    pub gpio036: bool,
    /// TPS65988 I2C1_IRQ# asserted.
    pub pd_irq: bool,
    /// LED0..2 CONTROL.
    pub leds: [u8; 3],
    /// GPIO220 pad level at the last interrupt check.
    gpio220_level: bool,
    eeprom: Eeprom,
    vci: Vci,
    rtc: Rtc,
    /// VBAT BGPO0..5 levels where the VBAT block owns the pin.
    pub bgpo: [Option<bool>; 6],
}

impl Default for Board {
    fn default() -> Self {
        let mut board = Self {
            pins: [0; 192],
            gpio036: false,
            pd_irq: false,
            leds: [0; 3],
            gpio220_level: true,
            eeprom: Eeprom {
                bytes: Box::new([0xff; 2048]),
                mode: EepromMode::Standby,
            },
            vci: Vci::default(),
            rtc: Rtc::default(),
            bgpo: [None; 6],
        };
        board.warm_reset();
        board
    }
}

impl Board {
    pub fn warm_reset(&mut self) {
        self.eeprom.mode = EepromMode::Standby;
        for (i, pin) in self.pins.iter_mut().enumerate() {
            if let Some(value) = pin_reset(0xf0c400 + i as u32 * 4) {
                *pin = value;
            }
        }
    }

    /// Stored Pin Control value of an octal-numbered pin.
    pub fn pin(&self, pin: u32) -> u32 {
        self.pins[pin as usize]
    }

    /// The caller supplies real pin control addresses, not GPIO numbers.
    pub fn function_one(&self, addr: u32) -> bool {
        self.pins[((addr - 0xf0c400) / 4) as usize] & 0x3000 == 0x1000
    }

    /// SMB00 (BT0), SMB07 (BT1), SMB02 (charger, GPIO154/155) and SMB05
    /// (TPS65988, GPIO141/142) pads.
    pub fn smbus_mux(&self) -> [bool; 4] {
        [
            (0xf0c40c, 0xf0c410),
            (0xf0c428, 0xf0c42c),
            (0xf0c5b0, 0xf0c5b4),
            (0xf0c584, 0xf0c588),
        ]
        .map(|(data, clock)| {
            [data, clock].iter().all(|&a| {
                self.function_one(a) && self.pins[((a - 0xf0c400) / 4) as usize] & 0x100 != 0
            })
        })
    }

    /// GIRQ22 source bits from GPIO220 (`-PD_I2C_INT`), the only pin whose
    /// interrupt detection is modeled: Pin Control bits 7:4 (DS00001592B
    /// Table 24-9), GPIO[227:220] on GIRQ22 bits 23:16 (Table 17-65).
    pub fn gpio_irqs(&mut self) -> u32 {
        let pin = 0o220;
        let level = self.pad(pin).unwrap_or(true);
        let prev = std::mem::replace(&mut self.gpio220_level, level);
        let c = self.pins[pin as usize];
        let fire = match (c >> 4) & 0xf {
            0b0000 => !level,
            0b0001 => level,
            0b1101 => level && !prev,
            0b1110 => !level && prev,
            0b1111 => level != prev,
            _ => false,
        };
        if fire { 1 << 16 } else { 0 }
    }

    pub fn set_eeprom(&mut self, contents: Box<[u8; 2048]>) {
        self.eeprom.bytes = contents;
    }

    pub fn strobes(&self) -> &[u8] {
        &self.vci.strobes
    }

    pub fn effective_strobes(&self) -> u64 {
        self.vci.effective_strobes
    }

    pub fn undetermined(&self, addr: u32) -> u32 {
        match addr {
            RTC_CONTROL => 0xf0, // reserved, no defined value
            GPIO_INPUT..=GPIO_INPUT_END => self.gpio_input(addr).1,
            _ if pin_reset(addr).is_some() => self.pin_control(addr).1,
            _ => self.vci.undetermined(addr),
        }
    }

    /// One GPIO input byte, DS00001592B §24.9.3: eight octal-numbered pins
    /// per byte. Returns `(level, undriven)`. A pin reads its own level when
    /// this EC drives it as a push-pull or low open-drain GPIO output from the
    /// Alternative GPIO Data bit (§24.9.1). Board scenario inputs are added
    /// here; every other pin is left to the caller's undetermined fill.
    fn gpio_input(&self, addr: u32) -> (u32, u32) {
        let mut level = 0;
        let mut undriven = 0;
        for bit in 0..8 {
            match self.pad((addr - GPIO_INPUT) * 8 + bit) {
                Some(high) => level |= u32::from(high) << bit,
                None => undriven |= 1 << bit,
            }
        }
        (level, undriven)
    }

    /// Pad level of a pin (octal GPIO number), if a model drives it: this EC
    /// as a GPIO output from its Alternative GPIO Data bit, or a scenario input.
    fn pad(&self, pin: u32) -> Option<bool> {
        if pin == 0o36 {
            return Some(self.gpio036);
        }
        // -PD_I2C_INT, open drain from the TPS65988 with a pull-up.
        if pin == 0o220 {
            return Some(!self.pd_irq);
        }
        // DS00001592B pin table: GPIO173/BGPO4, GPIO174/BGPO5.
        let bgpo = match pin {
            0o173 => self.bgpo[4],
            0o174 => self.bgpo[5],
            _ => None,
        };
        if bgpo.is_some() {
            return bgpo;
        }
        pin_reset(0xf0c400 + pin * 4)?;
        let c = self.pins[pin as usize];
        let high = c & PIN_ALT_DATA != 0;
        let driven = c & 0x3200 == 0x200 && c & 0x400 == 0 && !(high && c & 0x100 != 0);
        driven.then_some(high)
    }

    /// Pin Control read, §24.9.1: bit 24 is the pad input and reads of the
    /// Alternative GPIO Data bit (16) also return the pad, not the stored bit.
    fn pin_control(&self, addr: u32) -> (u32, u32) {
        let pin = (addr - 0xf0c400) / 4;
        let stored = self.pins[pin as usize] & !PIN_PAD_BITS;
        match self.pad(pin) {
            Some(high) => (stored | if high { PIN_PAD_BITS } else { 0 }, 0),
            None => (stored, PIN_PAD_BITS),
        }
    }

    /// Bits of a write to `addr` that cannot change device state now.
    pub fn without_effect(&self, addr: u32) -> u32 {
        match addr {
            RTC_CONTROL => 0xf0,
            // A strobe bit deasserts a latch; deasserted latches ignore it.
            VCI_LATCH_RESET => u32::from(self.vci.latches),
            // Bit 24 is read-only. The stored Alternative GPIO Data bit only
            // matters while it drives a GPIO output (§24.9.1, Table 24-8);
            // judged on the configuration in place before the write.
            _ if pin_reset(addr).is_some() => {
                let c = self.pins[((addr - 0xf0c400) / 4) as usize];
                let drives = c & 0x3200 == 0x200 && c & 0x400 == 0;
                PIN_INPUT | if drives { 0 } else { PIN_ALT_DATA }
            }
            _ => 0,
        }
    }

    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        match (addr, size) {
            (GPIO_INPUT..=GPIO_INPUT_END, 1) => Some(self.gpio_input(addr).0),
            (0xf02c00..=0xf02c0c, 4) => self.eeprom.read(addr),
            (0xf0d000..=0xf0d020, 4) => self.vci.read(addr),
            (RTC_CONTROL, 1) => self.rtc.read(addr),
            (_, 4) if pin_reset(addr).is_some() => Some(self.pin_control(addr).0),
            _ => None,
        }
    }

    pub fn write(&mut self, addr: u32, size: u8, value: u32) -> bool {
        if (addr, size) == (RTC_CONTROL, 1) {
            return self.rtc.write(addr, value);
        }
        if size != 4 {
            return false;
        }
        match addr {
            0xf02c00..=0xf02c0c => self.eeprom.write(addr, value),
            0xf0d000..=0xf0d020 => self.vci.write(addr, value),
            // LED_CFG CONTROL (bits 1:0): off, breathe, blink, on. Other
            // fields are not modeled.
            0xf08400 | 0xf08480 | 0xf08500 if value & !3 == 0 => {
                self.leds[((addr - 0xf08400) / 0x80) as usize] = value as u8;
                true
            }
            _ if pin_reset(addr).is_some() && value & !(0x13fff | PIN_INPUT) == 0 => {
                self.pins[((addr - 0xf0c400) / 4) as usize] = value & !PIN_INPUT;
                true
            }
            _ => false,
        }
    }

    pub fn coverage(addr: u32) -> Coverage {
        match addr {
            0xf0d018 | 0xf0d01c | 0xf02c00..=0xf02c0c => Coverage::AssumedSuccess,
            _ => Coverage::StorageOnly,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eeprom_reads_consume_data_and_standby_cancels_pending_read() {
        let mut b = Board::default();
        assert!(!b.write(0xf02c08, 4, 2));
        assert!(b.write(0xf02c08, 4, 1));
        assert!(b.write(0xf02c04, 4, 0x7f0));
        assert_eq!(b.read(0xf02c00, 4), Some(255));
        assert_eq!(b.read(0xf02c00, 4), None);
        assert!(b.write(0xf02c04, 4, 0x7f1));
        assert!(b.write(0xf02c08, 4, 0));
        assert_eq!(b.read(0xf02c00, 4), None);
    }

    #[test]
    fn latch_strobe_read_is_undetermined_and_strict_once_a_latch_asserts() {
        let mut b = Board::default();
        assert_eq!(b.read(VCI_LATCH_RESET, 4), Some(0));
        assert_eq!(b.undetermined(VCI_LATCH_RESET), 0x3f);
        assert!(!b.write(0xf0d020, 4, 0x40));
        assert!(b.write(VCI_LATCH_RESET, 4, 0x3f));
        assert_eq!(b.effective_strobes(), 0);
        b.vci.latches = 0x2f;
        assert_eq!(b.read(VCI_LATCH_RESET, 4), None);
        assert!(b.write(VCI_LATCH_RESET, 4, 0x10));
        assert_eq!(b.effective_strobes(), 1);
        assert_eq!(b.read(VCI_LATCH_RESET, 4), Some(0));
    }
}
