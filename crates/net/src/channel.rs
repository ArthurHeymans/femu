//! Connections to a guest from within the process, where there are no host
//! sockets, such as in a browser.

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::io::{self, ErrorKind, Read, Write};
use std::rc::Rc;

use crate::user::{HostSide, HostStream};

/// Bytes a connection holds for a caller that does not read them. The guest
/// has to wait with more, as with a socket.
const BUFFER: usize = 256 * 1024;

#[derive(Default)]
struct Pipe {
    to_guest: VecDeque<u8>,
    /// At most [`BUFFER`] bytes.
    from_guest: Vec<u8>,
    /// The caller closed the connection.
    closed: bool,
    /// The guest sends nothing more, or the connection failed.
    received_all: bool,
}

#[derive(Default)]
struct State {
    pipes: HashMap<u32, Rc<RefCell<Pipe>>>,
    waiting: VecDeque<(u32, u16)>,
    next: u32,
}

/// Opens connections and moves their bytes. Clones share them.
#[derive(Clone, Default)]
pub struct Connector(Rc<RefCell<State>>);

impl Connector {
    /// Starts a connection to a port of the guest.
    pub fn connect(&self, guest_port: u16) -> u32 {
        let mut state = self.0.borrow_mut();
        let id = state.next;
        state.next += 1;
        state.pipes.insert(id, Rc::default());
        state.waiting.push_back((id, guest_port));
        id
    }

    pub fn send(&self, id: u32, bytes: &[u8]) {
        if let Some(pipe) = self.0.borrow().pipes.get(&id) {
            pipe.borrow_mut().to_guest.extend(bytes);
        }
    }

    /// The bytes that arrived since the last call. `None` once the guest has
    /// closed and everything was read.
    pub fn receive(&self, id: u32) -> Option<Vec<u8>> {
        let state = self.0.borrow();
        let mut pipe = state.pipes.get(&id)?.borrow_mut();
        let bytes = std::mem::take(&mut pipe.from_guest);
        (!bytes.is_empty() || !pipe.received_all).then_some(bytes)
    }

    /// Ends a connection and forgets it.
    pub fn close(&self, id: u32) {
        if let Some(pipe) = self.0.borrow_mut().pipes.remove(&id) {
            pipe.borrow_mut().closed = true;
        }
    }
}

impl HostSide for Connector {
    fn accept(&mut self) -> Option<(Box<dyn HostStream>, u16)> {
        let State { pipes, waiting, .. } = &mut *self.0.borrow_mut();
        // The caller may have closed some that still wait.
        let (pipe, port) = std::iter::from_fn(|| waiting.pop_front())
            .find_map(|(id, port)| Some((pipes.get(&id)?.clone(), port)))?;
        Some((Box::new(End(pipe)), port))
    }
}

struct End(Rc<RefCell<Pipe>>);

impl Read for End {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let mut pipe = self.0.borrow_mut();
        if pipe.to_guest.is_empty() && !pipe.closed {
            return Err(ErrorKind::WouldBlock.into());
        }
        pipe.to_guest.read(buf)
    }
}

impl Write for End {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let mut pipe = self.0.borrow_mut();
        if pipe.closed {
            // The caller closed the connection and reads nothing more.
            return Err(ErrorKind::BrokenPipe.into());
        }
        let len = buf.len().min(BUFFER - pipe.from_guest.len());
        if len == 0 {
            return Err(ErrorKind::WouldBlock.into());
        }
        pipe.from_guest.extend_from_slice(&buf[..len]);
        Ok(len)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl HostStream for End {
    fn finish(&mut self) {
        self.0.borrow_mut().received_all = true;
    }
}

impl Drop for End {
    fn drop(&mut self) {
        self.finish();
    }
}
