//! The remaining T480 pads, non-burst EEPROM reads, VCI latches, and RTC.
//! Addresses are absolute. Unsupported modes are not stored as if implemented.

use crate::gpio::{
    GPIO_INPUT_BASE, GPIO_INPUT_END, PIN_ALT_DATA_BIT, PIN_COUNT, PIN_CTRL, PIN_CTRL_BASE,
    PIN_INPUT_BIT, PIN_PAD_BITS, PinControl, PinMux, pin_index, pin_reset, sample_input_bank,
};
use femu_core::Coverage;
use tock_registers::{LocalRegisterCopy, register_bitfields};

/// KSO0..15 and KSI0..7 with their pin functions: the numbers from the
/// MEC1632 pin table (DS00001592B Ch. 2) and NM-B501 sheet 55, the function
/// from stock, which scans the keyboard with them.
const KSO_PINS: [(u32, PinMux); 16] = {
    use PinMux::{Func1, Func2, Func3};
    [
        (0o040, Func3),
        (0o045, Func2),
        (0o046, Func2),
        (0o047, Func2),
        (0o107, Func1),
        (0o112, Func2),
        (0o113, Func2),
        (0o120, Func1),
        (0o121, Func2),
        (0o122, Func2),
        (0o123, Func2),
        (0o124, Func2),
        (0o125, Func2),
        (0o126, Func1),
        (0o132, Func2),
        (0o151, Func3),
    ]
};
const KSI_PINS: [(u32, PinMux); 8] = {
    use PinMux::{Func1, Func3};
    [
        (0o017, Func3),
        (0o020, Func1),
        (0o021, Func1),
        (0o026, Func3),
        (0o027, Func3),
        (0o030, Func3),
        (0o031, Func3),
        (0o032, Func3),
    ]
};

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

register_bitfields![u32,
    /// VCI Register (DS00001592B §34.11.1).
    VCI_REG [
        IN OFFSET(0) NUMBITS(6) [],
        OVRD_IN OFFSET(8) NUMBITS(1) [],
        OUT OFFSET(9) NUMBITS(1) [],
        FW_CNTRL OFFSET(10) NUMBITS(1) [],
        GPO_NEXT OFFSET(11) NUMBITS(1) [],
        FILTERS_BYPASS OFFSET(12) NUMBITS(1) [],
    ],
];

register_bitfields![u32,
    /// LED Configuration (DS00001592B §36.8.1).
    LED_CFG [
        CONTROL OFFSET(0) NUMBITS(2) [],
        CLKSRC OFFSET(2) NUMBITS(1) [],
        SYNC OFFSET(3) NUMBITS(1) [],
        PSIZE OFFSET(4) NUMBITS(2) [],
        /// Self-clearing: this model applies an update at once.
        ENUP OFFSET(6) NUMBITS(1) [],
        RESET OFFSET(7) NUMBITS(1) [],
        WDTLD OFFSET(8) NUMBITS(8) [],
        SYM OFFSET(16) NUMBITS(1) [],
    ],
];

/// A blinking/breathing PWM (Ch. 36). It holds the configuration; the
/// waveform is not modeled, nor the watchdog that turns an LED on.
#[derive(Clone, Copy)]
struct Led {
    config: LocalRegisterCopy<u32, LED_CFG::Register>,
    /// LIMITS, DELAY, UPDATE STEPSIZE, UPDATE INTERVAL, OUTPUT DELAY.
    parameters: [u32; 5],
}

impl Default for Led {
    fn default() -> Self {
        Self {
            config: LocalRegisterCopy::new(LED_CFG::WDTLD.val(0x14).value),
            parameters: [0; 5],
        }
    }
}

const LED_BASE: u32 = 0xf08400;

#[derive(Clone, Copy)]
enum LedRegister {
    Config,
    /// Index into `Led::parameters`.
    Parameter(usize),
}

/// LED and register of an LED block address.
fn led_register(addr: u32) -> Option<(usize, LedRegister)> {
    let offset = addr.checked_sub(LED_BASE)? as usize;
    let (led, register) = (offset / 0x80, offset % 0x80);
    let register = match register {
        0 => LedRegister::Config,
        4..=0x14 if register.is_multiple_of(4) => LedRegister::Parameter(register / 4 - 1),
        _ => return None,
    };
    (led < 3).then_some((led, register))
}

/// What an LED shows.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LedState {
    Off,
    On,
    Blinking,
    Breathing,
    /// Set to breathe, with limits or steps that leave it at one level.
    Frozen,
}

impl Led {
    fn state(&self) -> LedState {
        let [limits, _, step, interval, _] = self.parameters;
        let (min, max) = (limits & 0xff, limits >> 8 & 0xff);
        match self.config.read(LED_CFG::CONTROL) {
            0 => LedState::Off,
            1 if max > min && step != 0 && interval != 0 => LedState::Breathing,
            1 => LedState::Frozen,
            2 => LedState::Blinking,
            _ => LedState::On,
        }
    }

    fn read(&self, register: LedRegister) -> u32 {
        match register {
            LedRegister::Config => self.config.get(),
            LedRegister::Parameter(i) => self.parameters[i],
        }
    }

    fn write(&mut self, register: LedRegister, value: u32) -> bool {
        if let LedRegister::Parameter(i) = register {
            self.parameters[i] = value;
            return true;
        }
        if value >> 17 != 0 {
            return false;
        }
        self.config.set(value);
        if self.config.is_set(LED_CFG::RESET) {
            *self = Self::default();
        }
        self.config.modify(LED_CFG::ENUP::CLEAR);
        true
    }
}

/// VBAT-powered control interface, DS00001592B §34 (MEC1632 sibling).
///
/// VCI_IN2# is `-HOTKEY` and VCI_IN3# `-LID_CLOSE` (NM-B501 sheets 55, 56).
/// The other T480 inputs never assert a latch here, and read as bits no
/// model drives. The interrupts of this block (GIRQ23) are not modeled.
///
/// §34.11.3 leaves reads of the latch-reset strobe undefined, so the machine
/// fills them. A strobe only deasserts latches: while none is asserted any
/// written mask is a no-op. An asserted latch makes the read strict again.
struct Vci {
    control: LocalRegisterCopy<u32, VCI_REG::Register>,
    enable: u32,
    latch_enable: u32,
    polarity: u32,
    buffers: u32,
    /// VCI_IN[5:0]# pin levels.
    pins: u8,
    /// Latched VCI_IN[5:0]# state, 1 = deasserted.
    latches: u8,
    posedge: u8,
    negedge: u8,
    /// Strobe writes that changed a latch. Zero on every modeled path.
    effective_strobes: u64,
}

/// RTC with date and DST, DS00001592B §23. Every register resets on VBAT_POR
/// (§23.5.3), the cold-start scenario of this machine. Only RTC Control
/// (§23.9.15) is modeled; enabling the block would start a clock that is not.
#[derive(Default)]
struct Rtc {
    control: u8,
}

pub const RTC_CONTROL: u32 = 0xff4410;

impl Rtc {
    fn read(&self, addr: u32) -> Option<u32> {
        (addr == RTC_CONTROL).then_some(u32::from(self.control))
    }

    fn write(&mut self, addr: u32, value: u32) -> bool {
        // Bit 1 (soft reset) self-clears and resets only unmodeled registers.
        if addr != RTC_CONTROL || value > 0xff || value & 1 != 0 {
            return false;
        }
        self.control = (value as u8) & 0x0c;
        true
    }
}

const VCI_INPUTS: u8 = 0x3f;
/// VCI_IN2# and VCI_IN3#.
const HOTKEY: u32 = 1 << 2;
const LID_CLOSE: u32 = 1 << 3;
const VCI_REGISTER: u32 = 0xf0d000;
pub const VCI_LATCH_RESET: u32 = 0xf0d008;

impl Default for Vci {
    fn default() -> Self {
        Self {
            control: LocalRegisterCopy::new(0),
            enable: 0xf,
            latch_enable: 0x30,
            polarity: 0,
            buffers: 0,
            pins: VCI_INPUTS,
            latches: VCI_INPUTS,
            posedge: 0,
            negedge: 0,
            effective_strobes: 0,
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

    /// VCI_IN[5:0]# after polarity inversion (§34.7.2), 1 = deasserted. An
    /// input that is not enabled does not affect the status (§34.11.4).
    fn inputs(&self) -> u8 {
        (self.pins ^ self.polarity as u8) | !(self.enable as u8) & VCI_INPUTS
    }

    fn latch_inputs(&mut self) {
        self.latches &= self.inputs() | !(self.latch_enable as u8);
    }

    /// New pin levels. Edges are detected before the polarity inversion and
    /// while the pin's input buffer is on (§34.7.3).
    fn set_pins(&mut self, pins: u8) {
        let changed = (self.pins ^ pins) & (self.enable | self.buffers) as u8;
        self.posedge |= changed & pins;
        self.negedge |= changed & !pins;
        self.pins = pins;
        self.latch_inputs();
    }

    /// VCI Register: the latched state where latching is enabled, else the
    /// pin. VCI_OUT follows firmware with GPO/nEXT set (Table 34-2).
    fn status(&self) -> u32 {
        let latched = self.latch_enable as u8;
        let inputs = self.latches & latched | self.inputs() & !latched;
        let out = if self.control.is_set(VCI_REG::GPO_NEXT) {
            self.control.is_set(VCI_REG::FW_CNTRL)
        } else {
            inputs != VCI_INPUTS
        };
        self.control.get() | (VCI_REG::IN.val(inputs.into()) + VCI_REG::OUT.val(out.into())).value
    }

    /// Nothing models VCI_OVRD_IN, which drives VCI_OUT unless firmware
    /// does, nor what the other enabled inputs are wired to.
    fn undetermined_status(&self) -> u32 {
        let others = self.enable & !(HOTKEY | LID_CLOSE) & u32::from(VCI_INPUTS);
        let out = !self.control.is_set(VCI_REG::GPO_NEXT) && self.status() & 0x3f == 0x3f;
        others | (VCI_REG::OVRD_IN::SET + VCI_REG::OUT.val(out.into())).value
    }

    fn quiescent(&self) -> bool {
        self.latches == VCI_INPUTS
    }

    fn read(&mut self, addr: u32) -> Option<u32> {
        match addr {
            VCI_REGISTER => Some(self.status()),
            VCI_LATCH_RESET => self.quiescent().then_some(0),
            0xf0d018 => Some(self.posedge.into()),
            0xf0d01c => Some(self.negedge.into()),
            _ => self.config(addr).copied(),
        }
    }

    fn undetermined(&self, addr: u32) -> u32 {
        match addr {
            VCI_REGISTER => self.undetermined_status(),
            VCI_LATCH_RESET => u32::from(VCI_INPUTS),
            _ => 0,
        }
    }

    fn write(&mut self, addr: u32, value: u32) -> bool {
        if addr == VCI_REGISTER {
            let writable =
                (VCI_REG::FW_CNTRL::SET + VCI_REG::GPO_NEXT::SET + VCI_REG::FILTERS_BYPASS::SET)
                    .value;
            self.control.set(value & writable);
            return true;
        }
        if value > u32::from(VCI_INPUTS) {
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
                true
            }
            0xf0d018 => {
                self.posedge &= !(value as u8);
                true
            }
            0xf0d01c => {
                self.negedge &= !(value as u8);
                true
            }
            _ => false,
        }
    }
}

pub(crate) struct Board {
    pins: [PinControl; PIN_COUNT],
    pub gpio036: bool,
    /// TPS65988 I2C1_IRQ# asserted.
    pub pd_irq: bool,
    leds: [Led; 3],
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
            pins: [PinControl::default(); PIN_COUNT],
            gpio036: false,
            pd_irq: false,
            leds: [Led::default(); 3],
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
        // §34.11.1: the firmware's VCI_OUT control resets on nSYS_RST.
        self.vci
            .control
            .modify(VCI_REG::FW_CNTRL::CLEAR + VCI_REG::GPO_NEXT::CLEAR);
        self.eeprom.mode = EepromMode::Standby;
        self.leds = [Led::default(); 3];
        self.gpio220_level = !self.pd_irq;
        for (i, pin) in self.pins.iter_mut().enumerate() {
            if let Some(value) = pin_reset(PIN_CTRL_BASE + i as u32 * 4) {
                *pin = PinControl::new(value);
            }
        }
    }

    /// Stored Pin Control value of an octal-numbered pin.
    pub fn pin(&self, pin: u32) -> u32 {
        self.pins[pin as usize].raw()
    }

    /// The caller supplies real pin control addresses, not GPIO numbers.
    pub fn function_one(&self, addr: u32) -> bool {
        pin_index(addr).is_some_and(|i| self.pins[i].mux() == PinMux::Func1)
    }

    fn all_on(&self, pins: &[(u32, PinMux)]) -> bool {
        pins.iter()
            .all(|&(pin, mux)| self.pins[pin as usize].mux() == mux)
    }

    /// KSO and KSI lines that reach the key scanner, as bit masks.
    pub fn matrix_mux(&self) -> (u32, u8) {
        let routed = |pins: &[(u32, PinMux)]| {
            (0..).zip(pins).fold(0u32, |mask, (i, pin)| {
                mask | u32::from(self.all_on(&[*pin])) << i
            })
        };
        (routed(&KSO_PINS), routed(&KSI_PINS) as u8)
    }

    /// PS2_0A: the ClickPad (NM-B501 sheet 55).
    pub fn clickpad_mux(&self) -> bool {
        self.all_on(&[(0o114, PinMux::Func1), (0o115, PinMux::Func1)])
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
            [data, clock].into_iter().all(|a| {
                pin_index(a).is_some_and(|i| {
                    self.pins[i].mux() == PinMux::Func1 && self.pins[i].is_open_drain()
                })
            })
        })
    }

    /// GIRQ22 source bits from GPIO220 (`-PD_I2C_INT`), the only pin whose
    /// interrupt detection is modeled: Pin Control bits 7:4 (DS00001592B
    /// Table 24-9), GPIO[227:220] on GIRQ22 bits 23:16 (Table 17-65).
    pub fn gpio_irqs(&mut self) -> u32 {
        let pin = 0o220;
        let level = !self.pd_irq;
        let prev = std::mem::replace(&mut self.gpio220_level, level);
        let fire = match self.pins[pin as usize].int_det() {
            Some(PIN_CTRL::INT_DET::Value::LowLevel) => !level,
            Some(PIN_CTRL::INT_DET::Value::HighLevel) => level,
            Some(PIN_CTRL::INT_DET::Value::RisingEdge) => level && !prev,
            Some(PIN_CTRL::INT_DET::Value::FallingEdge) => !level && prev,
            Some(PIN_CTRL::INT_DET::Value::BothEdges) => level != prev,
            None => false,
        };
        if fire { 1 << 16 } else { 0 }
    }

    pub fn set_eeprom(&mut self, contents: Box<[u8; 2048]>) {
        self.eeprom.bytes = contents;
    }

    /// LED0..2 as their pins show them.
    pub fn leds(&self) -> [LedState; 3] {
        let pins = [0o156, 0o157, 0o153];
        std::array::from_fn(|i| {
            if self.all_on(&[(pins[i], PinMux::Func1)]) {
                self.leds[i].state()
            } else {
                LedState::Off
            }
        })
    }

    /// Levels of `-HOTKEY` and `-LID_CLOSE`.
    pub fn set_vci_pins(&mut self, hotkey_n: bool, lid_close_n: bool) {
        let low = if hotkey_n { 0 } else { HOTKEY } | if lid_close_n { 0 } else { LID_CLOSE };
        let pins = VCI_INPUTS & !(low as u8);
        if pins != self.vci.pins {
            self.vci.set_pins(pins);
        }
    }

    pub fn effective_strobes(&self) -> u64 {
        self.vci.effective_strobes
    }

    /// Read one GPIO input byte (`0xf0c700..=0xf0c717`), combining external
    /// board/power/host inputs with EC-driven pad outputs in one place.
    pub fn gpio_input_with(&self, addr: u32, external: impl Fn(u32) -> Option<bool>) -> (u32, u32) {
        sample_input_bank(addr, |pin| external(pin).or_else(|| self.pad(pin)))
    }

    pub fn undetermined_with(&self, addr: u32, external: impl Fn(u32) -> Option<bool>) -> u32 {
        match addr {
            RTC_CONTROL => 0xf0, // reserved, no defined value
            GPIO_INPUT_BASE..=GPIO_INPUT_END => self.gpio_input_with(addr, external).1,
            _ if pin_reset(addr).is_some() => self.pin_control(addr).1,
            _ => self.vci.undetermined(addr),
        }
    }

    /// The level a GPIO output is set to, with an open-drain high as high.
    /// `None` for any other use of the pin.
    pub fn output(&self, pin: u32) -> Option<bool> {
        let bgpo = match pin {
            0o173 => self.bgpo[4],
            0o174 => self.bgpo[5],
            _ => None,
        };
        bgpo.or_else(|| {
            let control = self.pins[pin as usize];
            control
                .drives_alt_data()
                .then(|| control.raw() & PIN_ALT_DATA_BIT != 0)
        })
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
        pin_reset(PIN_CTRL_BASE + pin * 4)?;
        self.pins[pin as usize].driven_level()
    }

    /// Pin Control read, §24.9.1: bit 24 is the pad input and reads of the
    /// Alternative GPIO Data bit (16) also return the pad, not the stored bit.
    fn pin_control(&self, addr: u32) -> (u32, u32) {
        let pin = pin_index(addr).expect("verified pin address");
        let stored = self.pins[pin].raw() & !PIN_PAD_BITS;
        match self.pad(pin as u32) {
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
                let pin = self.pins[pin_index(addr).expect("verified pin address")];
                PIN_INPUT_BIT
                    | if pin.drives_alt_data() {
                        0
                    } else {
                        PIN_ALT_DATA_BIT
                    }
            }
            _ => 0,
        }
    }

    #[cfg(test)]
    pub fn read(&mut self, addr: u32, size: u8) -> Option<u32> {
        self.read_with(addr, size, |_| None)
    }

    pub fn read_with(
        &mut self,
        addr: u32,
        size: u8,
        external: impl Fn(u32) -> Option<bool>,
    ) -> Option<u32> {
        match (addr, size) {
            (GPIO_INPUT_BASE..=GPIO_INPUT_END, 1) => Some(self.gpio_input_with(addr, external).0),
            (0xf02c00..=0xf02c0c, 4) => self.eeprom.read(addr),
            (0xf0d000..=0xf0d020, 4) => self.vci.read(addr),
            (RTC_CONTROL, 1) => self.rtc.read(addr),
            (_, 4) if let Some((led, register)) = led_register(addr) => {
                Some(self.leds[led].read(register))
            }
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
            _ if let Some((led, register)) = led_register(addr) => {
                self.leds[led].write(register, value)
            }
            _ if pin_reset(addr).is_some() => {
                let Some(pin) = PinControl::parse_board(value) else {
                    return false;
                };
                self.pins[pin_index(addr).expect("verified pin address")] = pin;
                true
            }
            _ => false,
        }
    }

    pub fn coverage(addr: u32) -> Coverage {
        match addr {
            0xf0c700 | 0xf0c709 | 0xf0c70f | 0xf02c00..=0xf02c0c => Coverage::AssumedSuccess,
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
    fn bank15_exposes_bgpo_pins_alongside_external_rsmrst() {
        let mut b = Board::default();
        b.bgpo[4] = Some(true);
        b.bgpo[5] = Some(false);
        let (level, undriven) = b.gpio_input_with(0xf0c70f, |pin| (pin == 0o172).then_some(true));
        // Bit 2 = RSMRST (1), bit 3 = BGPO4 (1), bit 4 = BGPO5 (0).
        assert_eq!(level, (1 << 2) | (1 << 3));
        assert_eq!(undriven & ((1 << 2) | (1 << 3) | (1 << 4)), 0);
        assert_ne!(undriven & 1, 0);
    }
}
