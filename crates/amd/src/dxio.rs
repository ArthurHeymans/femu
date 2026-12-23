//! The DXIO service that the SMU of AM4 and SP3 processors runs for firmware.

const RESULT_OK: u32 = 3;
const REPLY_SM_STATE: u32 = 2;

/// Where the link training state machine stopped, as `GET_SM_STATE` reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
enum State {
    Configured = 0x05,
    Done = 0x0d,
    Mapped = 0x0f,
}

/// The state machine and the stops that firmware asked for with `SET_VARIABLE`.
#[derive(Debug)]
pub(crate) struct Dxio {
    state: State,
    stop_after_map: bool,
    stop_after_configure: bool,
}

impl Default for Dxio {
    fn default() -> Self {
        Self {
            state: State::Done,
            stop_after_map: false,
            stop_after_configure: false,
        }
    }
}

impl Dxio {
    /// Runs the request in `args[0]`. Returns the arguments firmware reads
    /// back, and what to add to the trace.
    pub(crate) fn request(&mut self, args: [u32; 6]) -> ([u32; 6], String) {
        let [request, variable, value, ..] = args;
        let mut reply = args;
        reply[0] = RESULT_OK;
        let mut detail = String::new();
        match request {
            // GET_VERSION: major, minor
            0x13 => reply[1..4].copy_from_slice(&[0, 0x001e, 0x0413]),
            // SET_VARIABLE
            0x22 => match variable {
                0x0e => self.stop_after_map = value != 0,
                0x0f => self.stop_after_configure = value != 0,
                _ => {}
            },
            // SM_START
            0x307 => {
                self.state = if self.stop_after_map {
                    State::Mapped
                } else {
                    self.after_map()
                }
            }
            // SM_RESUME
            0x308 => {
                self.state = match self.state {
                    State::Mapped => self.after_map(),
                    State::Configured | State::Done => State::Done,
                }
            }
            // GET_SM_STATE
            0x09 => {
                let state = self.state as u32;
                reply[1..3].copy_from_slice(&[REPLY_SM_STATE, state]);
                detail = format!(" state={state:#04x}");
            }
            _ => {}
        }
        (reply, detail)
    }

    fn after_map(&self) -> State {
        if self.stop_after_configure {
            State::Configured
        } else {
            State::Done
        }
    }
}
