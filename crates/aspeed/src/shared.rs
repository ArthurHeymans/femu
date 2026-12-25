//! A register block of the BMC that the host reaches as well.

use std::cell::{Ref, RefCell, RefMut};
use std::rc::Rc;

use femu_bus::{Device, Width};

/// A device with a second way in. Its clones are the same device.
pub struct Shared<T>(Rc<RefCell<T>>);

impl<T> Shared<T> {
    pub fn new(device: T) -> Self {
        Self(Rc::new(RefCell::new(device)))
    }

    pub fn borrow(&self) -> Ref<'_, T> {
        self.0.borrow()
    }

    pub fn borrow_mut(&self) -> RefMut<'_, T> {
        self.0.borrow_mut()
    }
}

impl<T> Clone for Shared<T> {
    fn clone(&self) -> Self {
        Self(Rc::clone(&self.0))
    }
}

impl<T: Device> Device for Shared<T> {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.borrow_mut().read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.borrow_mut().write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.borrow().name(offset)
    }

    fn reset(&mut self) {
        self.borrow_mut().reset();
    }
}
