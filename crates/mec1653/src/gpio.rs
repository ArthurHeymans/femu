//! Shared MEC1653/MEC1632 GPIO Pin Control register definitions, O(1) POR
//! lookup table, and unified input bank decoding (DS00001592B Ch. 24).

use femu_bus::Reg;
use tock_registers::register_bitfields;

pub const PIN_CTRL_BASE: u32 = 0x00f0_c400;
pub const PIN_CTRL_END: u32 = 0x00f0_c6ff;
pub const PIN_COUNT: usize = 192;
pub const GPIO_INPUT_BASE: u32 = 0x00f0_c700;
pub const GPIO_INPUT_END: u32 = 0x00f0_c717;

register_bitfields![u32,
    pub PIN_CTRL [
        PU_PD OFFSET(0) NUMBITS(2) [],
        PWR_GATE OFFSET(2) NUMBITS(2) [],
        INT_DET OFFSET(4) NUMBITS(4) [
            LowLevel = 0b0000,
            HighLevel = 0b0001,
            RisingEdge = 0b1101,
            FallingEdge = 0b1110,
            BothEdges = 0b1111,
        ],
        BUF OFFSET(8) NUMBITS(1) [
            PushPull = 0,
            OpenDrain = 1,
        ],
        DIR OFFSET(9) NUMBITS(1) [
            Input = 0,
            Output = 1,
        ],
        OUT_SRC OFFSET(10) NUMBITS(1) [
            AltData = 0,
            GpioOutReg = 1,
        ],
        MUX OFFSET(12) NUMBITS(2) [
            Gpio = 0,
            Func1 = 1,
            Func2 = 2,
            Func3 = 3,
        ],
        ALT_DATA OFFSET(16) NUMBITS(1) [],
        INPUT OFFSET(24) NUMBITS(1) [],
    ]
];

pub const PIN_PAD_BITS: u32 = PIN_CTRL::ALT_DATA.mask << PIN_CTRL::ALT_DATA.shift
    | PIN_CTRL::INPUT.mask << PIN_CTRL::INPUT.shift;
pub const PIN_INPUT_BIT: u32 = PIN_CTRL::INPUT.mask << PIN_CTRL::INPUT.shift;
pub const PIN_ALT_DATA_BIT: u32 = PIN_CTRL::ALT_DATA.mask << PIN_CTRL::ALT_DATA.shift;
/// Writable configuration bits excluding `ALT_DATA` (used by dedicated alt-func pads).
pub const PIN_CONFIG_MASK: u32 = 0x0000_3fff;
/// Writable bits including `ALT_DATA` (excluding read-only `INPUT`).
pub const PIN_WRITABLE_MASK: u32 = 0x0001_3fff;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PinMux {
    Gpio,
    Func1,
    Func2,
    Func3,
}

/// Decoded MEC1632/MEC1653 32-bit GPIO Pin Control Register.
#[derive(Clone, Copy, Debug, Default)]
pub struct PinControl(Reg<u32, PIN_CTRL::Register>);

impl PartialEq for PinControl {
    fn eq(&self, other: &Self) -> bool {
        self.0.get() == other.0.get()
    }
}

impl Eq for PinControl {}

impl PinControl {
    pub fn new(raw: u32) -> Self {
        Self(Reg::new(raw))
    }

    pub fn raw(self) -> u32 {
        self.0.get()
    }

    pub fn mux(self) -> PinMux {
        match self.0.read_as_enum(PIN_CTRL::MUX) {
            Some(PIN_CTRL::MUX::Value::Gpio) => PinMux::Gpio,
            Some(PIN_CTRL::MUX::Value::Func1) => PinMux::Func1,
            Some(PIN_CTRL::MUX::Value::Func2) => PinMux::Func2,
            Some(PIN_CTRL::MUX::Value::Func3) | None => PinMux::Func3,
        }
    }

    pub fn is_open_drain(self) -> bool {
        self.0.matches_all(PIN_CTRL::BUF::OpenDrain)
    }

    pub fn int_det(self) -> Option<PIN_CTRL::INT_DET::Value> {
        self.0.read_as_enum(PIN_CTRL::INT_DET)
    }

    /// Parse a write to a dedicated ECSPI pad (mux 0 or 2 only, no `ALT_DATA`).
    pub fn parse_ecspi(raw: u32) -> Option<Self> {
        if raw & !PIN_CONFIG_MASK != 0 {
            return None;
        }
        let pin = Self::new(raw);
        matches!(pin.mux(), PinMux::Gpio | PinMux::Func2).then_some(pin)
    }

    /// Parse a write to a GPIO Pin Control register. Accepts the read-only
    /// `INPUT` pad bit (DS00001592B §24.9.1) and strips it from stored state.
    pub fn parse_board(raw: u32) -> Option<Self> {
        if raw & !(PIN_WRITABLE_MASK | PIN_INPUT_BIT) != 0 {
            return None;
        }
        Some(Self::new(raw & !PIN_INPUT_BIT))
    }

    /// True while this pin actively drives a GPIO output from `ALT_DATA`.
    pub fn drives_alt_data(self) -> bool {
        self.0
            .matches_all(PIN_CTRL::MUX::Gpio + PIN_CTRL::DIR::Output + PIN_CTRL::OUT_SRC::AltData)
    }

    /// Pad level driven by this EC when configured as an `ALT_DATA` GPIO output.
    /// Open-drain high releases the pad (returns `None`).
    pub fn driven_level(self) -> Option<bool> {
        if !self.drives_alt_data() {
            return None;
        }
        let high = self.0.is_set(PIN_CTRL::ALT_DATA);
        (!(high && self.is_open_drain())).then_some(high)
    }

    pub fn drives_push_pull_high(self) -> bool {
        self.0.matches_all(
            PIN_CTRL::MUX::Gpio
                + PIN_CTRL::DIR::Output
                + PIN_CTRL::BUF::PushPull
                + PIN_CTRL::OUT_SRC::AltData
                + PIN_CTRL::ALT_DATA::SET,
        )
    }

    pub fn drives_open_drain_low(self) -> bool {
        self.0.matches_all(
            PIN_CTRL::MUX::Gpio
                + PIN_CTRL::DIR::Output
                + PIN_CTRL::BUF::OpenDrain
                + PIN_CTRL::OUT_SRC::AltData
                + PIN_CTRL::ALT_DATA::CLEAR,
        )
    }
}

/// Convert a Pin Control MMIO address to its octal-numbered pin index (`0..192`).
pub const fn pin_index(addr: u32) -> Option<usize> {
    if addr < PIN_CTRL_BASE || addr > PIN_CTRL_END || addr & 3 != 0 {
        return None;
    }
    let idx = ((addr - PIN_CTRL_BASE) / 4) as usize;
    if idx < PIN_COUNT { Some(idx) } else { None }
}

/// Evaluate one 8-pin GPIO input bank (`0xf0c700..=0xf0c717`) via `pad(pin)`.
/// Returns `(level_byte, undriven_mask)`.
pub fn sample_input_bank(addr: u32, pad: impl Fn(u32) -> Option<bool>) -> (u32, u32) {
    let Some(bank) = addr.checked_sub(GPIO_INPUT_BASE) else {
        return (0, 0xff);
    };
    let base = bank * 8;
    (0..8u32).fold((0u32, 0u32), |(level, undriven), bit| {
        match pad(base + bit) {
            Some(high) => (level | (u32::from(high) << bit), undriven),
            None => (level, undriven | (1 << bit)),
        }
    })
}

const fn fill_por(
    mut table: [Option<u32>; PIN_COUNT],
    pins: &[u32],
    val: u32,
) -> [Option<u32>; PIN_COUNT] {
    let mut i = 0;
    while i < pins.len() {
        table[pins[i] as usize] = Some(val);
        i += 1;
    }
    table
}

/// O(1) POR table for modeled MEC1653/MEC1632 pads (DS00001592B Table 24-2
/// plus T480 pads). Pads with `None` are rejected on direct MMIO access.
const PIN_POR: [Option<u32>; PIN_COUNT] = {
    let zeros: &[u32] = &[
        0o001, 0o003, 0o004, 0o005, 0o006, 0o007, 0o010, 0o011, 0o012, 0o013, 0o014, 0o015, 0o016,
        0o017, 0o020, 0o021, 0o022, 0o023, 0o024, 0o025, 0o026, 0o027, 0o030, 0o031, 0o032, 0o033,
        0o034, 0o035, 0o036, 0o040, 0o041, 0o042, 0o043, 0o044, 0o045, 0o046, 0o047, 0o050, 0o051,
        0o052, 0o053, 0o054, 0o055, 0o056, 0o060, 0o061, 0o070, 0o071, 0o072, 0o073, 0o074, 0o075,
        0o076, 0o107, 0o110, 0o111, 0o112, 0o113, 0o114, 0o115, 0o120, 0o121, 0o122, 0o123, 0o124,
        0o125, 0o126, 0o130, 0o131, 0o132, 0o133, 0o134, 0o135, 0o140, 0o141, 0o142, 0o143, 0o144,
        0o145, 0o146, 0o147, 0o150, 0o151, 0o152, 0o153, 0o154, 0o155, 0o156, 0o157, 0o165, 0o166,
        0o173, 0o174, 0o175, 0o220, 0o221, 0o222, 0o223, 0o224, 0o225, 0o226,
    ];
    let func1: &[u32] = &[
        0o000, 0o057, 0o063, 0o064, 0o065, 0o066, 0o067, 0o104, 0o105, 0o127, 0o161, 0o162, 0o163,
        0o164, 0o170, 0o200, 0o201, 0o202, 0o203, 0o204, 0o205, 0o206, 0o207, 0o210, 0o211, 0o212,
        0o213, 0o214, 0o215, 0o216, 0o217, 0o234, 0o235,
    ];
    let table = fill_por([None; PIN_COUNT], zeros, 0);
    let mut table = fill_por(table, func1, 0x1000);
    table[0o062] = Some(0x0200); // GPIO062
    table[0o171] = Some(0x1001); // GPIO171
    table
};

/// O(1) POR lookup for a Pin Control MMIO address.
pub const fn pin_reset(addr: u32) -> Option<u32> {
    let Some(idx) = pin_index(addr) else {
        return None;
    };
    PIN_POR[idx]
}
