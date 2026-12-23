//! The processor name that CPUID and the SMU both report.

use zerocopy::little_endian::U32;

/// The 48-byte name of CPUID leaves `0x8000_0002` to `0x8000_0004`.
pub(crate) struct BrandString([[U32; 4]; 3]);

impl BrandString {
    pub(crate) const fn new(name: &[u8; 48]) -> Self {
        Self(zerocopy::transmute!(*name))
    }

    /// EAX to EDX of the three CPUID leaves.
    pub(crate) const fn leaves(&self) -> [[u32; 4]; 3] {
        const fn registers([a, b, c, d]: [U32; 4]) -> [u32; 4] {
            [a.get(), b.get(), c.get(), d.get()]
        }
        let [first, second, third] = self.0;
        [registers(first), registers(second), registers(third)]
    }

    /// The dword that the SMU returns for `index`.
    pub(crate) fn word(&self, index: u32) -> Option<u32> {
        let index = usize::try_from(index).ok()?;
        self.0.as_flattened().get(index).map(|word| word.get())
    }
}
