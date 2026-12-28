//! Lists of model gaps in a file. Firmware that walks through a range leaves
//! a gap at each address, so a line can stand for a run of them:
//! `Unmapped read BUS+00400000-0041ffff/1`, or `BUS+00400000-0041fffc:4/1` for
//! one byte in every four.
use std::collections::BTreeSet;

use femu_bus::Width;

/// The gap of one access, taken apart. Sorts by what is accessed first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Gap<'a> {
    /// Kind of gap, direction and target.
    what: &'a str,
    /// In bytes.
    width: u64,
    offset: u64,
}

fn hex(digits: &str) -> Option<u64> {
    u64::from_str_radix(digits, 16).ok()
}

/// Splits `what+<offsets>/<width>`.
fn split(line: &str) -> Option<(&str, &str, u64)> {
    let (rest, width) = line.rsplit_once('/')?;
    let (what, offsets) = rest.rsplit_once('+')?;
    let width = Width::from_bytes(width.parse().ok()?)?.bytes();
    Some((what, offsets, width))
}

impl<'a> Gap<'a> {
    /// `None` for a gap that is not at an address.
    fn parse(key: &'a str) -> Option<Self> {
        let (what, offset, width) = split(key)?;
        let offset = hex(offset)?;
        let gap = Self {
            what,
            width,
            offset,
        };
        (gap.key() == key).then_some(gap)
    }

    fn key(&self) -> String {
        format!("{}+{:08x}/{}", self.what, self.offset, self.width)
    }

    /// How far `next` is after this one, if it is the same but for that.
    fn step_to(&self, next: &Self) -> Option<u64> {
        let same = (self.what, self.width) == (next.what, next.width);
        same.then(|| next.offset - self.offset)
    }
}

/// The lines for `keys`, with one for each run of evenly spaced accesses.
pub fn to_lines<'a>(keys: impl IntoIterator<Item = &'a str>) -> Vec<String> {
    let mut lines = Vec::new();
    let mut gaps = BTreeSet::new();
    for key in keys {
        match Gap::parse(key) {
            Some(gap) => _ = gaps.insert(gap),
            None => lines.push(key.to_owned()),
        }
    }
    let gaps: Vec<_> = gaps.into_iter().collect();
    let mut rest = &gaps[..];
    while let [first, after @ ..] = rest {
        let step = after.first().and_then(|next| first.step_to(next));
        let pairs = rest.windows(2);
        let more = pairs
            .take_while(|pair| step.is_some() && pair[0].step_to(&pair[1]) == step)
            .count();
        let Gap {
            what,
            width,
            offset,
        } = first;
        let last = rest[more].offset;
        let (line, len) = match step {
            Some(step) if step == *width => {
                (format!("{what}+{offset:08x}-{last:08x}/{width}"), more + 1)
            }
            // Two that are apart are not a run yet.
            Some(step) if more > 1 => (
                format!("{what}+{offset:08x}-{last:08x}:{step:x}/{width}"),
                more + 1,
            ),
            _ => (first.key(), 1),
        };
        lines.push(line);
        rest = &rest[len..];
    }
    lines
}

/// The keys that a line stands for.
pub fn from_line(line: &str) -> Result<Vec<String>, String> {
    let Some((what, (first, last), width)) = split(line)
        .and_then(|(what, offsets, width)| Some((what, offsets.split_once('-')?, width)))
    else {
        return Ok(vec![line.to_owned()]);
    };
    let run = || {
        let (last, step) = match last.split_once(':') {
            Some((last, step)) => (last, hex(step)?),
            None => (last, width),
        };
        let (first, last) = (hex(first)?, hex(last)?);
        let steps = last.checked_sub(first)?.checked_div(step)?;
        // No report has more gaps than this.
        (steps > 0 && steps < 0x1_0000 && first + steps * step == last).then(|| {
            let offsets = (0..=steps).map(|n| first + n * step);
            offsets
                .map(|offset| {
                    let gap = Gap {
                        what,
                        width,
                        offset,
                    };
                    gap.key()
                })
                .collect()
        })
    };
    run().ok_or_else(|| format!("not a run of gaps: {line}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(what: &str, offsets: impl Iterator<Item = u64>, width: u64) -> Vec<String> {
        offsets
            .map(|at| format!("{what}+{at:08x}/{width}"))
            .collect()
    }

    #[test]
    fn lines_stand_for_exactly_the_gaps_they_were_made_from() {
        let read = "Unmapped read BUS";
        let mut gaps = keys(read, 0x40_0000..0x40_0040, 1);
        gaps.extend(keys(read, (0x40_0000..0x40_0010).step_by(4), 4));
        gaps.extend(keys(read, (0x100..0x140).step_by(4), 1));
        gaps.extend([
            "AssumedSuccess boot firmware signature".into(),
            "StorageOnly read pci 00:1f.0+00000040/1".into(),
            "StorageOnly read pci 00:1f.0+00000042/1".into(),
            "Unmodelled read cpu0.msr+c0010015/8".into(),
        ]);
        let lines = to_lines(gaps.iter().map(String::as_str));
        assert_eq!(lines.len(), 7);
        assert!(lines.contains(&"Unmapped read BUS+00400000-0040003f/1".into()));
        assert!(lines.contains(&"Unmapped read BUS+00000100-0000013c:4/1".into()));
        let mut back: Vec<_> = lines.iter().flat_map(|l| from_line(l).unwrap()).collect();
        back.sort();
        gaps.sort();
        assert_eq!(back, gaps);
    }

    #[test]
    fn a_run_that_makes_no_sense_is_an_error() {
        for offsets in ["90-84", "80-83:4", "80-84:0", "0-ffffffff", "80-8x"] {
            assert!(from_line(&format!("Unmapped write IO+{offsets}/1")).is_err());
        }
    }
}
