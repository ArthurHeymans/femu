//! Interprocessor mailboxes. A block of 0x100 bytes carries four messages of
//! 32 bytes in one direction: the sender fills one and triggers it, the
//! receiver clears its status bit when it is done with it.

use femu_bus::{Device, Line, Width};

const BLOCK: u64 = 0x100;

#[derive(Clone)]
struct Block {
    enable: u32,
    status: u32,
    data: [u32; 4 * 8],
    irq: Line,
}

impl Block {
    fn update(&self) {
        self.irq.set(self.status & self.enable != 0);
    }
}

pub struct Ipc {
    name: &'static str,
    blocks: Vec<Block>,
}

impl Ipc {
    pub fn new(name: &'static str, irqs: impl IntoIterator<Item = Line>) -> Self {
        let block = |irq| Block {
            enable: 0,
            status: 0,
            data: [0; 32],
            irq,
        };
        Self {
            name,
            blocks: irqs.into_iter().map(block).collect(),
        }
    }
}

impl Device for Ipc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let Some(block) = self.blocks.get((offset / BLOCK) as usize) else {
            return 0;
        };
        let word = match offset % BLOCK {
            0x04..0x08 => block.enable,
            0x08..0x0c => block.status,
            data @ 0x10..0x90 => block.data[(data - 0x10) as usize / 4],
            _ => 0,
        };
        u64::from(word) >> (8 * (offset & 3)) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some(block) = self.blocks.get_mut((offset / BLOCK) as usize) else {
            return;
        };
        let bits = value as u32;
        match offset % BLOCK {
            0x00 => block.status |= bits & 0xf,
            0x04 => block.enable = bits & 0xf,
            0x08 => block.status &= !bits,
            data @ 0x10..0x90 => {
                let word = &mut block.data[(data - 0x10) as usize / 4];
                let shift = 8 * (offset & 3);
                let mask = (width.mask() << shift) as u32;
                *word = *word & !mask | (value << shift) as u32 & mask;
                if width == Width::B8 {
                    self.write(offset + 4, Width::B4, value >> 32);
                }
                return;
            }
            _ => {}
        }
        block.update();
    }

    fn name(&self, offset: u64) -> Option<String> {
        let (n, register) = (offset / BLOCK, offset % BLOCK);
        let register = match register {
            0x00 => "trigger".into(),
            0x04 => "enable".into(),
            0x08 => "status".into(),
            _ => format!("+{register:#x}"),
        };
        Some(format!("{}[{n}].{register}", self.name))
    }

    fn reset(&mut self) {
        for block in &mut self.blocks {
            (block.enable, block.status) = (0, 0);
            block.update();
        }
    }
}
