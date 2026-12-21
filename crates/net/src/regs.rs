//! Intel GbE CSR bitfields and DMA descriptor codecs.

use tock_registers::register_bitfields;

register_bitfields![u32,
    pub CTRL [
        FD OFFSET(0) NUMBITS(1) [],
        GIO_MASTER_DISABLE OFFSET(2) NUMBITS(1) [],
        SLU OFFSET(6) NUMBITS(1) [],
        SPEED OFFSET(8) NUMBITS(2) [
            Speed10 = 0,
            Speed100 = 1,
            Speed1000 = 2
        ],
        FRCSPD OFFSET(11) NUMBITS(1) [],
        FRCDPLX OFFSET(12) NUMBITS(1) [],
        RST OFFSET(26) NUMBITS(1) [],
        PHY_RST OFFSET(31) NUMBITS(1) []
    ],

    pub STATUS [
        FD OFFSET(0) NUMBITS(1) [],
        LU OFFSET(1) NUMBITS(1) [],
        TXOFF OFFSET(4) NUMBITS(1) [],
        SPEED OFFSET(6) NUMBITS(2) [
            Speed10 = 0,
            Speed100 = 1,
            Speed1000 = 2
        ],
        LAN_INIT_DONE OFFSET(9) NUMBITS(1) [],
        GIO_MASTER_ENABLE OFFSET(19) NUMBITS(1) []
    ],

    pub EECD [
        SK OFFSET(0) NUMBITS(1) [],
        CS OFFSET(1) NUMBITS(1) [],
        DI OFFSET(2) NUMBITS(1) [],
        DO OFFSET(3) NUMBITS(1) [],
        FWE OFFSET(4) NUMBITS(2) [],
        REQ OFFSET(6) NUMBITS(1) [],
        GNT OFFSET(7) NUMBITS(1) [],
        PRES OFFSET(8) NUMBITS(1) [],
        AUTO_RD OFFSET(9) NUMBITS(1) [],
        SIZE OFFSET(10) NUMBITS(1) [],
        SEC1VAL OFFSET(22) NUMBITS(1) []
    ],

    pub EERD [
        START OFFSET(0) NUMBITS(1) [],
        DONE OFFSET(1) NUMBITS(1) [],
        ADDR OFFSET(2) NUMBITS(14) [],
        DATA OFFSET(16) NUMBITS(16) []
    ],

    pub CTRL_EXT [
        FORCE_SMBUS OFFSET(11) NUMBITS(1) [],
        EE_RST OFFSET(13) NUMBITS(1) [],
        DRV_LOAD OFFSET(28) NUMBITS(1) []
    ],

    pub MDIC [
        DATA OFFSET(0) NUMBITS(16) [],
        REGADD OFFSET(16) NUMBITS(5) [],
        PHYADD OFFSET(21) NUMBITS(5) [],
        OP OFFSET(26) NUMBITS(2) [
            Write = 1,
            Read = 2
        ],
        READY OFFSET(28) NUMBITS(1) [],
        INT_EN OFFSET(29) NUMBITS(1) [],
        ERROR OFFSET(30) NUMBITS(1) []
    ],

    pub EXTCNF_CTRL [
        MDIO_SW_OWNERSHIP OFFSET(5) NUMBITS(1) [],
        MDIO_HW_OWNERSHIP OFFSET(6) NUMBITS(1) []
    ],

    pub FWSM [
        FW_MODE OFFSET(1) NUMBITS(3) [],
        RSPCIPHY OFFSET(6) NUMBITS(1) [],
        ULP_CFG_DONE OFFSET(10) NUMBITS(1) [],
        FW_VALID OFFSET(15) NUMBITS(1) []
    ],

    pub H2ME [
        ULP OFFSET(11) NUMBITS(1) [],
        ENFORCE_SETTINGS OFFSET(12) NUMBITS(1) []
    ],

    pub ICR [
        TXDW OFFSET(0) NUMBITS(1) [],
        TXQE OFFSET(1) NUMBITS(1) [],
        LSC OFFSET(2) NUMBITS(1) [],
        RXDMT0 OFFSET(4) NUMBITS(1) [],
        RXO OFFSET(6) NUMBITS(1) [],
        RXT0 OFFSET(7) NUMBITS(1) [],
        MDAC OFFSET(9) NUMBITS(1) []
    ],

    pub RCTL [
        EN OFFSET(1) NUMBITS(1) [],
        SBP OFFSET(2) NUMBITS(1) [],
        UPE OFFSET(3) NUMBITS(1) [],
        MPE OFFSET(4) NUMBITS(1) [],
        LPE OFFSET(5) NUMBITS(1) [],
        MO OFFSET(12) NUMBITS(2) [
            Bits47_36 = 0,
            Bits46_35 = 1,
            Bits45_34 = 2,
            Bits43_32 = 3
        ],
        BAM OFFSET(15) NUMBITS(1) [],
        BSIZE OFFSET(16) NUMBITS(2) [],
        BSEX OFFSET(25) NUMBITS(1) [],
        SECRC OFFSET(26) NUMBITS(1) []
    ],

    pub TCTL [
        EN OFFSET(1) NUMBITS(1) [],
        PSP OFFSET(3) NUMBITS(1) [],
        CT OFFSET(4) NUMBITS(8) [],
        COLD OFFSET(12) NUMBITS(10) []
    ],

    pub RFCTL [
        EXSTEN OFFSET(15) NUMBITS(1) []
    ],

    pub RAH [
        RAH OFFSET(0) NUMBITS(16) [],
        AS OFFSET(16) NUMBITS(2) [],
        AV OFFSET(31) NUMBITS(1) []
    ],

    pub GFPREG [
        BASE OFFSET(0) NUMBITS(13) [],
        LIMIT OFFSET(16) NUMBITS(13) []
    ],

    pub HSFSTS [
        FDONE OFFSET(0) NUMBITS(1) [],
        FCERR OFFSET(1) NUMBITS(1) [],
        AEL OFFSET(2) NUMBITS(1) [],
        SCIP OFFSET(5) NUMBITS(1) [],
        FDV OFFSET(14) NUMBITS(1) []
    ],

    pub HSFCTL [
        FGO OFFSET(0) NUMBITS(1) [],
        FCYCLE OFFSET(1) NUMBITS(2) [
            Read = 0,
            Write = 2,
            Erase = 3
        ],
        FDBC OFFSET(8) NUMBITS(6) []
    ]
];

register_bitfields![u16,
    /// Upper two destination MAC bytes (`dst[4..6]`) indexed by `RCTL.MO`.
    pub MCAST_HASH [
        MO0 OFFSET(4) NUMBITS(12) [],
        MO1 OFFSET(3) NUMBITS(12) [],
        MO2 OFFSET(2) NUMBITS(12) [],
        MO3 OFFSET(0) NUMBITS(12) []
    ]
];

/// TX descriptor command bits shared by legacy and extended formats.
pub const TXD_CMD_EOP: u8 = 1 << 0;
pub const TXD_CMD_IFCS: u8 = 1 << 1;
pub const TXD_CMD_RS: u8 = 1 << 3;
pub const TXD_CMD_DEXT: u8 = 1 << 5;
pub const TXD_CMD_TSE: u8 = 1 << 7;

/// TX descriptor writeback status bit.
pub const TXD_STAT_DD: u8 = 1 << 0;

/// RX descriptor writeback status bits.
pub const RXD_STAT_DD: u8 = 1 << 0;
pub const RXD_STAT_EOP: u8 = 1 << 1;

/// RX descriptor error bits.
pub const RXD_ERR_RXE: u8 = 1 << 7;

/// Parsed 16-byte TX descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDesc {
    Legacy {
        addr: u64,
        len: usize,
        cmd: u8,
    },
    Context {
        cmd: u8,
        tse: bool,
    },
    ExtendedData {
        addr: u64,
        len: usize,
        dcmd: u8,
        popts: u8,
    },
    Unsupported {
        dtyp: u8,
        dcmd: u8,
    },
}

impl TxDesc {
    pub fn parse(raw: [u8; 16]) -> Self {
        let cmd = raw[11];
        if cmd & TXD_CMD_DEXT == 0 {
            let addr = u64::from_le_bytes(raw[0..8].try_into().unwrap());
            let len = usize::from(u16::from_le_bytes([raw[8], raw[9]]));
            return Self::Legacy { addr, len, cmd };
        }
        let dtyp = (raw[10] >> 4) & 0x0F;
        match dtyp {
            0x0 => Self::Context {
                cmd,
                tse: cmd & TXD_CMD_TSE != 0,
            },
            0x1 => {
                let addr = u64::from_le_bytes(raw[0..8].try_into().unwrap());
                let len = usize::from(raw[8])
                    | (usize::from(raw[9]) << 8)
                    | (usize::from(raw[10] & 0x0F) << 16);
                let popts = raw[13];
                Self::ExtendedData {
                    addr,
                    len,
                    dcmd: cmd,
                    popts,
                }
            }
            _ => Self::Unsupported { dtyp, dcmd: cmd },
        }
    }

    pub const fn wants_rs(self) -> bool {
        match self {
            Self::Legacy { cmd, .. } | Self::Context { cmd, .. } => cmd & TXD_CMD_RS != 0,
            Self::ExtendedData { dcmd, .. } | Self::Unsupported { dcmd, .. } => {
                dcmd & TXD_CMD_RS != 0
            }
        }
    }
}

/// RX writeback formatter for legacy and extended descriptors.
#[derive(Debug, Clone, Copy)]
pub enum RxWriteback {
    Legacy { len: u16, status: u8, errors: u8 },
    Extended { len: u16, status: u8, errors: u8 },
}

impl RxWriteback {
    pub fn encode(self, mut original: [u8; 16]) -> [u8; 16] {
        match self {
            Self::Legacy {
                len,
                status,
                errors,
            } => {
                original[8..10].copy_from_slice(&len.to_le_bytes());
                original[10..12].copy_from_slice(&0u16.to_le_bytes());
                original[12] = status;
                original[13] = errors;
                original[14..16].copy_from_slice(&0u16.to_le_bytes());
                original
            }
            Self::Extended {
                len,
                status,
                errors,
            } => {
                let mut wb = [0u8; 16];
                let ext_status = u32::from(status) | (u32::from(errors) << 20);
                wb[8..12].copy_from_slice(&ext_status.to_le_bytes());
                wb[12..14].copy_from_slice(&len.to_le_bytes());
                wb
            }
        }
    }
}
