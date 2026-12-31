//! Physical disk placement for machines which reboot through the PSP.
use std::collections::BTreeMap;
use std::path::PathBuf;

use crate::{cli::Board, fw16::Bay, sp5};
use femu_amd::phoenix::{PhoenixConfig, pcie::LinkFault};

pub struct Drive {
    pub name: &'static str,
    pub image: PathBuf,
    pub save: Option<PathBuf>,
    pub fault: LinkFault,
}

#[derive(Default)]
pub struct Placement {
    images: BTreeMap<String, PathBuf>,
    saves: BTreeMap<String, PathBuf>,
    faults: BTreeMap<String, LinkFault>,
}

impl Placement {
    pub fn parse(&mut self, option: &str, value: &str) -> Result<(), String> {
        let (slot, arg) = value
            .split_once('=')
            .filter(|(s, v)| !s.is_empty() && !v.is_empty())
            .ok_or_else(|| format!("{option} requires slot=value"))?;
        let duplicate = match option {
            "--nvme" => self.images.insert(slot.into(), arg.into()).is_some(),
            "--save-nvme" => self.saves.insert(slot.into(), arg.into()).is_some(),
            "--nvme-fault" => {
                let fault = match arg {
                    "no-power" => LinkFault::NoPower,
                    "reset" => LinkFault::HeldReset,
                    "training" => LinkFault::Training,
                    "x1" => LinkFault::X1,
                    "x2" => LinkFault::X2,
                    _ => return Err(format!("unknown NVMe fault {arg}")),
                };
                self.faults.insert(slot.into(), fault).is_some()
            }
            _ => unreachable!(),
        };
        if duplicate {
            return Err(format!("duplicate {option} for socket {slot}"));
        }
        Ok(())
    }

    pub fn resolve(
        mut self,
        board: Board,
        bay: Bay,
        disk: Option<PathBuf>,
        save: Option<PathBuf>,
    ) -> Result<Vec<Drive>, String> {
        let slots = match board {
            Board::Fw16 => bay.slots(),
            Board::K11 => PhoenixConfig::default().m2,
            Board::S4056Genoa => sp5::GENOA,
            Board::S4056Turin => sp5::TURIN,
            Board::Turin2d24tm3 => sp5::TURIN2D24TM3,
            Board::S8040 => sp5::SIENA,
            Board::S8047 => sp5::S8047,
            _ => &[],
        };
        if slots.is_empty() {
            if !self.images.is_empty() || !self.saves.is_empty() || !self.faults.is_empty() {
                return Err(format!(
                    "named NVMe sockets are not supported on {}",
                    board.caps().name
                ));
            }
            return Ok(disk
                .into_iter()
                .map(|image| Drive {
                    name: "primary",
                    image,
                    save: save.clone(),
                    fault: LinkFault::None,
                })
                .collect());
        }
        let primary = slots[0].name;
        if let Some(path) = disk
            && self.images.insert(primary.into(), path).is_some()
        {
            return Err(format!("--disk and --nvme both populate {primary}"));
        }
        if let Some(path) = save
            && self.saves.insert(primary.into(), path).is_some()
        {
            return Err(format!("duplicate output for {primary}"));
        }
        let mut drives = Vec::<Drive>::new();
        for slot in slots {
            let name = slot.name;
            if let Some(image) = self.images.remove(name) {
                let save = self.saves.remove(name);
                if save.is_some() && drives.iter().any(|d| d.save == save) {
                    return Err("two NVMe drives cannot share an output file".into());
                }
                drives.push(Drive {
                    name,
                    image,
                    save,
                    fault: self.faults.remove(name).unwrap_or_default(),
                });
            }
        }
        if let Some(name) = self.images.keys().next() {
            return Err(format!(
                "no socket {name} in this configuration (available: {})",
                slots.iter().map(|s| s.name).collect::<Vec<_>>().join(", ")
            ));
        }
        if let Some(name) = self.saves.keys().chain(self.faults.keys()).next() {
            return Err(format!("no drive attached to {name}"));
        }
        Ok(drives)
    }
}
