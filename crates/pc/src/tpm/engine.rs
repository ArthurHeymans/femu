//! TPM 2.0 command engine with SHA-256 / SHA-1 PCR banks and fault injection.

use sha1::{Digest, Sha1};
use sha2::Sha256;
use zerocopy::big_endian::{U16, U32};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// Wire header for every TPM 2.0 command frame.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct CmdHeader {
    tag: U16,
    size: U32,
    code: U32,
}

/// Wire header for every TPM 2.0 response frame.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct RespHeader {
    tag: U16,
    size: U32,
    rc: U32,
}

/// Fixed `TPM_ST_SESSIONS` success response with empty parameter and auth areas.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct SessionOkResponse {
    hdr: RespHeader,
    param_size: U32,
    nonce_size: U16,
    session_attrs: u8,
    hmac_size: U16,
}

/// Handle and authorization area byte count preceding a password session.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct AuthPrefix {
    handle: U32,
    auth_size: U32,
}

/// Parameters of `TPM2_HierarchyControl`.
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
struct HierarchyControlArgs {
    enable: U32,
    state: u8,
}

/// Bounds-checked big-endian TPM wire cursor.
struct Reader<'a> {
    rest: &'a [u8],
}

impl<'a> Reader<'a> {
    fn new(rest: &'a [u8]) -> Self {
        Self { rest }
    }

    fn take<T: FromBytes + Immutable>(&mut self, err: u32) -> Result<T, u32> {
        let (val, rest) = T::read_from_prefix(self.rest).map_err(|_| err)?;
        self.rest = rest;
        Ok(val)
    }

    fn take_slice(&mut self, len: usize, err: u32) -> Result<&'a [u8], u32> {
        let (head, tail) = self.rest.split_at_checked(len).ok_or(err)?;
        self.rest = tail;
        Ok(head)
    }

    fn take_tpm2b(&mut self, err: u32) -> Result<&'a [u8], u32> {
        let len = usize::from(self.take::<U16>(err)?.get());
        self.take_slice(len, err)
    }

    fn finish(self, err: u32) -> Result<(), u32> {
        self.rest.is_empty().then_some(()).ok_or(err)
    }
}

/// State of the TPM platform hierarchy.
#[derive(Debug, Clone, PartialEq, Eq)]
enum PlatformHierarchy {
    Enabled { auth: Vec<u8> },
    Disabled,
}

/// TCG algorithm IDs.
pub const TPM_ALG_SHA1: u16 = 0x0004;
pub const TPM_ALG_SHA256: u16 = 0x000B;

/// TPM 2.0 command/response tags.
pub const TPM_ST_NO_SESSIONS: u16 = 0x8001;
pub const TPM_ST_SESSIONS: u16 = 0x8002;

/// TPM 2.0 command codes.
pub const TPM2_CC_HIERARCHY_CONTROL: u32 = 0x0000_0121;
pub const TPM2_CC_HIERARCHY_CHANGE_AUTH: u32 = 0x0000_0129;
pub const TPM2_CC_SELF_TEST: u32 = 0x0000_0143;
pub const TPM2_CC_STARTUP: u32 = 0x0000_0144;
pub const TPM2_CC_GET_CAPABILITY: u32 = 0x0000_017A;
pub const TPM2_CC_GET_RANDOM: u32 = 0x0000_017B;
pub const TPM2_CC_PCR_READ: u32 = 0x0000_017E;
pub const TPM2_CC_PCR_EXTEND: u32 = 0x0000_0182;

/// TPM 2.0 hierarchy and session handles.
pub const TPM2_RH_PLATFORM: u32 = 0x4000_000C;
pub const TPM_RS_PW: u32 = 0x4000_0009;

/// TPM 2.0 response codes and format-one modifiers.
pub const TPM_RC_SUCCESS: u32 = 0x0000_0000;
pub const TPM_RC_P: u32 = 0x0000_0040;
pub const TPM_RC_S: u32 = 0x0000_0800;
pub const TPM_RC_1: u32 = 0x0000_0100;
pub const TPM_RC_2: u32 = 0x0000_0200;
pub const TPM_RC_INITIALIZE: u32 = 0x0000_0100;
pub const TPM_RC_FAILURE: u32 = 0x0000_0101;
pub const TPM_RC_AUTH_MISSING: u32 = 0x0000_0125;
pub const TPM_RC_COMMAND_SIZE: u32 = 0x0000_0142;
pub const TPM_RC_COMMAND_CODE: u32 = 0x0000_0143;
pub const TPM_RC_AUTH_SIZE: u32 = 0x0000_0144;
pub const TPM_RC_VALUE: u32 = 0x0000_0084;
pub const TPM_RC_HIERARCHY: u32 = 0x0000_0085;
pub const TPM_RC_HANDLE: u32 = 0x0000_008B;
pub const TPM_RC_SIZE: u32 = 0x0000_0095;
pub const TPM_RC_BAD_AUTH: u32 = 0x0000_00A2;
pub const TPM_RC_CANCELED: u32 = 0x0000_0909;
pub const TPM_RC_TESTING: u32 = 0x0000_090A;
pub const TPM_RC_RETRY: u32 = 0x0000_0922;

/// Maximum authValue length for the SHA-256 name/integrity hash.
const MAX_AUTH_SIZE: usize = 32;

/// TPM 2.0 capabilities & property tags.
const TPM_CAP_PCRS: u32 = 0x0000_0005;
const TPM_CAP_TPM_PROPERTIES: u32 = 0x0000_0006;
const TPM2_PT_FAMILY_INDICATOR: u32 = 0x0000_0100;
const TPM2_PT_LEVEL: u32 = 0x0000_0101;
const TPM2_PT_REVISION: u32 = 0x0000_0102;
const TPM2_PT_MANUFACTURER: u32 = 0x0000_0105;
const TPM2_PT_PCR_COUNT: u32 = 0x0000_0112;
const TPM2_PT_MAX_COMMAND_SIZE: u32 = 0x0000_011E;
const TPM2_PT_MAX_RESPONSE_SIZE: u32 = 0x0000_011F;

pub const PCR_COUNT: usize = 24;

/// Configuration for [`Tpm2Engine`].
#[derive(Debug, Clone)]
pub struct Tpm2Config {
    pub active_banks: Vec<u16>,
    pub manufacturer_id: u32,
    pub max_command_size: u32,
    pub max_response_size: u32,
    /// Simulates coreboot having already called `TPM2_Startup(CLEAR)`.
    pub already_started: bool,
    pub rng_seed: u64,
}

impl Default for Tpm2Config {
    fn default() -> Self {
        Self {
            active_banks: vec![TPM_ALG_SHA256],
            manufacturer_id: 0x4645_4D55, // "FEMU"
            max_command_size: 4096,
            max_response_size: 4096,
            already_started: false,
            rng_seed: 0x5450_4D32_C0DE_BEEF,
        }
    }
}

/// Fault injection knobs for [`Tpm2Engine`].
#[derive(Debug, Clone, Default)]
pub struct Tpm2Faults {
    /// Return `TPM_RC_RETRY` for the next N commands (optionally restricted to `retry_command_code`).
    pub retry_count: u32,
    /// If `Some(cc)`, only inject `TPM_RC_RETRY` on that command code.
    pub retry_command_code: Option<u32>,
    /// Override return code for `TPM2_SelfTest`.
    pub self_test_rc: Option<u32>,
    /// Inject a malformed response (size < 10) on the next command matching `fault_command_code` (or any if `None`).
    pub malformed_response_once: bool,
    /// Inject an oversized response header (size = 0x10000) on the next command matching `fault_command_code`.
    pub oversized_response_once: bool,
    /// Optional command code filter for malformed/oversized faults.
    pub fault_command_code: Option<u32>,
    /// Number of `TPM_RC_RETRY` responses injected so far.
    pub retries_injected: u32,
}

/// One recorded `TPM2_PCR_Extend` operation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PcrExtendRecord {
    pub pcr_index: u32,
    pub sha256: Option<[u8; 32]>,
    pub sha1: Option<[u8; 20]>,
}

/// Software TPM 2.0 command processor with SHA-256 and SHA-1 PCR banks.
#[derive(Debug, Clone)]
pub struct Tpm2Engine {
    pub config: Tpm2Config,
    pub faults: Tpm2Faults,
    pub started: bool,
    pub pcr_sha256: [[u8; 32]; PCR_COUNT],
    pub pcr_sha1: [[u8; 20]; PCR_COUNT],
    pub pcr_update_counter: u32,
    pub extends: Vec<PcrExtendRecord>,
    pub command_count: u64,
    pub last_command_code: Option<u32>,
    platform: PlatformHierarchy,
    rng_state: u64,
}

impl Tpm2Engine {
    pub fn new(config: Tpm2Config) -> Self {
        let started = config.already_started;
        let rng_state = if config.rng_seed == 0 {
            1
        } else {
            config.rng_seed
        };
        Self {
            config,
            faults: Tpm2Faults::default(),
            started,
            pcr_sha256: [[0u8; 32]; PCR_COUNT],
            pcr_sha1: [[0u8; 20]; PCR_COUNT],
            pcr_update_counter: 0,
            extends: Vec::new(),
            command_count: 0,
            last_command_code: None,
            platform: PlatformHierarchy::Enabled { auth: Vec::new() },
            rng_state,
        }
    }

    /// Returns whether the platform hierarchy (`phEnable`) is currently enabled.
    pub fn ph_enabled(&self) -> bool {
        matches!(self.platform, PlatformHierarchy::Enabled { .. })
    }

    /// Pre-extend a SHA-256 PCR (e.g. to match a pre-populated coreboot CBMEM log).
    pub fn pre_extend_sha256(&mut self, pcr_index: usize, digest: &[u8; 32]) {
        let mut combined = [0u8; 64];
        combined[..32].copy_from_slice(&self.pcr_sha256[pcr_index]);
        combined[32..].copy_from_slice(digest);
        self.pcr_sha256[pcr_index] = sha256(&combined);
        self.pcr_update_counter = self.pcr_update_counter.wrapping_add(1);
    }

    /// Pre-extend a SHA-1 PCR.
    pub fn pre_extend_sha1(&mut self, pcr_index: usize, digest: &[u8; 20]) {
        let mut combined = [0u8; 40];
        combined[..20].copy_from_slice(&self.pcr_sha1[pcr_index]);
        combined[20..].copy_from_slice(digest);
        self.pcr_sha1[pcr_index] = sha1(&combined);
        self.pcr_update_counter = self.pcr_update_counter.wrapping_add(1);
    }

    /// Build a standard 10-byte TPM 2.0 error/status response.
    pub fn error_response(rc: u32) -> Vec<u8> {
        RespHeader {
            tag: U16::new(TPM_ST_NO_SESSIONS),
            size: U32::new(10),
            rc: U32::new(rc),
        }
        .as_bytes()
        .to_vec()
    }

    /// Execute one TPM 2.0 command frame and return the response bytes.
    pub fn execute(&mut self, cmd: &[u8]) -> Vec<u8> {
        self.command_count += 1;
        let mut r = Reader::new(cmd);
        let Ok(hdr) = r.take::<CmdHeader>(TPM_RC_COMMAND_SIZE) else {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        };
        let tag = hdr.tag.get();
        let size = hdr.size.get() as usize;
        let cc = hdr.code.get();
        let body = r.rest;
        self.last_command_code = Some(cc);

        if size != cmd.len() || size > self.config.max_command_size as usize {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }

        // Fault injection: malformed / oversized response.
        let fault_matches = self
            .faults
            .fault_command_code
            .is_none_or(|target| target == cc);
        if fault_matches && self.faults.malformed_response_once {
            self.faults.malformed_response_once = false;
            return RespHeader {
                tag: U16::new(TPM_ST_NO_SESSIONS),
                size: U32::new(4),
                rc: U32::new(TPM_RC_SUCCESS),
            }
            .as_bytes()
            .to_vec();
        }
        if fault_matches && self.faults.oversized_response_once {
            self.faults.oversized_response_once = false;
            return RespHeader {
                tag: U16::new(TPM_ST_NO_SESSIONS),
                size: U32::new(0x0001_0000),
                rc: U32::new(TPM_RC_SUCCESS),
            }
            .as_bytes()
            .to_vec();
        }

        // Fault injection: TPM_RC_RETRY.
        if self.faults.retry_count > 0
            && self
                .faults
                .retry_command_code
                .is_none_or(|target| target == cc)
        {
            self.faults.retry_count -= 1;
            self.faults.retries_injected += 1;
            return Self::error_response(TPM_RC_RETRY);
        }

        if cc == TPM2_CC_STARTUP {
            return self.cmd_startup(cmd);
        }
        if !self.started
            && matches!(
                cc,
                TPM2_CC_HIERARCHY_CONTROL
                    | TPM2_CC_HIERARCHY_CHANGE_AUTH
                    | TPM2_CC_SELF_TEST
                    | TPM2_CC_GET_CAPABILITY
                    | TPM2_CC_PCR_EXTEND
                    | TPM2_CC_PCR_READ
                    | TPM2_CC_GET_RANDOM
            )
        {
            return Self::error_response(TPM_RC_INITIALIZE);
        }

        match cc {
            TPM2_CC_HIERARCHY_CONTROL => match self.cmd_hierarchy_control(tag, body) {
                Ok(()) => Self::session_ok_response(),
                Err(rc) => Self::error_response(rc),
            },
            TPM2_CC_HIERARCHY_CHANGE_AUTH => match self.cmd_hierarchy_change_auth(tag, body) {
                Ok(()) => Self::session_ok_response(),
                Err(rc) => Self::error_response(rc),
            },
            TPM2_CC_SELF_TEST => self.cmd_self_test(cmd),
            TPM2_CC_GET_CAPABILITY => self.cmd_get_capability(cmd),
            TPM2_CC_PCR_EXTEND => self.cmd_pcr_extend(tag, cmd),
            TPM2_CC_PCR_READ => self.cmd_pcr_read(cmd),
            TPM2_CC_GET_RANDOM => self.cmd_get_random(cmd),
            _ => Self::error_response(TPM_RC_COMMAND_CODE),
        }
    }

    fn session_ok_response() -> Vec<u8> {
        SessionOkResponse {
            hdr: RespHeader {
                tag: U16::new(TPM_ST_SESSIONS),
                size: U32::new(size_of::<SessionOkResponse>() as u32),
                rc: U32::new(TPM_RC_SUCCESS),
            },
            param_size: U32::new(0),
            nonce_size: U16::new(0),
            session_attrs: 0,
            hmac_size: U16::new(0),
        }
        .as_bytes()
        .to_vec()
    }

    fn trim_auth(bytes: &[u8]) -> &[u8] {
        let end = bytes.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
        &bytes[..end]
    }

    fn authorize_platform(&self, tag: u16, r: &mut Reader<'_>) -> Result<(), u32> {
        if tag != TPM_ST_SESSIONS {
            return Err(TPM_RC_AUTH_MISSING);
        }
        let prefix = r.take::<AuthPrefix>(TPM_RC_COMMAND_SIZE)?;
        if prefix.handle.get() != TPM2_RH_PLATFORM {
            return Err(TPM_RC_VALUE | TPM_RC_1);
        }
        let auth_area = r.take_slice(prefix.auth_size.get() as usize, TPM_RC_AUTH_SIZE)?;
        let expected_auth = match &self.platform {
            PlatformHierarchy::Enabled { auth } => auth.as_slice(),
            PlatformHierarchy::Disabled => return Err(TPM_RC_HIERARCHY | TPM_RC_1),
        };
        let mut ar = Reader::new(auth_area);
        let session_handle = ar.take::<U32>(TPM_RC_AUTH_SIZE)?.get();
        if session_handle != TPM_RS_PW {
            return Err(TPM_RC_HANDLE | TPM_RC_S | TPM_RC_1);
        }
        let _nonce = ar.take_tpm2b(TPM_RC_AUTH_SIZE)?;
        let _attrs = ar.take::<u8>(TPM_RC_AUTH_SIZE)?;
        let hmac = ar.take_tpm2b(TPM_RC_AUTH_SIZE)?;
        ar.finish(TPM_RC_AUTH_SIZE)?;
        if Self::trim_auth(hmac) != expected_auth {
            return Err(TPM_RC_BAD_AUTH | TPM_RC_S | TPM_RC_1);
        }
        Ok(())
    }

    fn cmd_hierarchy_change_auth(&mut self, tag: u16, body: &[u8]) -> Result<(), u32> {
        let mut r = Reader::new(body);
        self.authorize_platform(tag, &mut r)?;
        let new_auth = r.take_tpm2b(TPM_RC_COMMAND_SIZE)?;
        r.finish(TPM_RC_COMMAND_SIZE)?;
        if new_auth.len() > MAX_AUTH_SIZE {
            return Err(TPM_RC_SIZE | TPM_RC_P | TPM_RC_1);
        }
        self.platform = PlatformHierarchy::Enabled {
            auth: Self::trim_auth(new_auth).to_vec(),
        };
        Ok(())
    }

    fn cmd_hierarchy_control(&mut self, tag: u16, body: &[u8]) -> Result<(), u32> {
        let mut r = Reader::new(body);
        self.authorize_platform(tag, &mut r)?;
        let args = r.take::<HierarchyControlArgs>(TPM_RC_COMMAND_SIZE)?;
        r.finish(TPM_RC_COMMAND_SIZE)?;
        // Only TPM2_RH_PLATFORM is modelled; reject owner, endorsement, platform-NV, and unknown handles.
        if args.enable.get() != TPM2_RH_PLATFORM {
            return Err(TPM_RC_VALUE | TPM_RC_P | TPM_RC_1);
        }
        match args.state {
            0 => self.platform = PlatformHierarchy::Disabled,
            // phEnable is already YES here (authorize_platform rejects Disabled), so state = 1 is a no-op.
            1 => {}
            _ => return Err(TPM_RC_VALUE | TPM_RC_P | TPM_RC_2),
        }
        Ok(())
    }

    fn cmd_startup(&mut self, cmd: &[u8]) -> Vec<u8> {
        if cmd.len() < 12 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let startup_type = u16::from_be_bytes([cmd[10], cmd[11]]);
        if startup_type != 0x0000 && startup_type != 0x0001 {
            return Self::error_response(TPM_RC_VALUE);
        }
        if self.started {
            return Self::error_response(TPM_RC_INITIALIZE);
        }
        self.started = true;
        Self::error_response(TPM_RC_SUCCESS)
    }

    fn cmd_self_test(&mut self, cmd: &[u8]) -> Vec<u8> {
        if cmd.len() < 11 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let rc = self.faults.self_test_rc.unwrap_or(TPM_RC_SUCCESS);
        Self::error_response(rc)
    }

    fn cmd_get_capability(&self, cmd: &[u8]) -> Vec<u8> {
        if cmd.len() < 22 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let cap = u32::from_be_bytes([cmd[10], cmd[11], cmd[12], cmd[13]]);
        let prop = u32::from_be_bytes([cmd[14], cmd[15], cmd[16], cmd[17]]);
        let count = u32::from_be_bytes([cmd[18], cmd[19], cmd[20], cmd[21]]);

        let mut body = Vec::new();
        match cap {
            TPM_CAP_PCRS => {
                body.push(0); // moreData = NO
                body.extend_from_slice(&TPM_CAP_PCRS.to_be_bytes());
                let n = self.config.active_banks.len().min(count as usize);
                body.extend_from_slice(&(n as u32).to_be_bytes());
                for &alg in self.config.active_banks.iter().take(n) {
                    body.extend_from_slice(&alg.to_be_bytes());
                    body.push(3); // sizeOfSelect = 3 (24 PCRs)
                    body.extend_from_slice(&[0xff, 0xff, 0xff]);
                }
            }
            TPM_CAP_TPM_PROPERTIES => {
                let all_props: &[(u32, u32)] = &[
                    (TPM2_PT_FAMILY_INDICATOR, 0x322E_3000), // "2.0\0"
                    (TPM2_PT_LEVEL, 0),
                    (TPM2_PT_REVISION, 138),
                    (TPM2_PT_MANUFACTURER, self.config.manufacturer_id),
                    (TPM2_PT_PCR_COUNT, PCR_COUNT as u32),
                    (TPM2_PT_MAX_COMMAND_SIZE, self.config.max_command_size),
                    (TPM2_PT_MAX_RESPONSE_SIZE, self.config.max_response_size),
                ];
                let matching: Vec<(u32, u32)> = all_props
                    .iter()
                    .copied()
                    .filter(|(p, _)| *p >= prop)
                    .collect();
                let take = matching.len().min(count as usize);
                let more = u8::from(matching.len() > take);
                body.push(more);
                body.extend_from_slice(&TPM_CAP_TPM_PROPERTIES.to_be_bytes());
                body.extend_from_slice(&(take as u32).to_be_bytes());
                for (p, v) in matching.into_iter().take(take) {
                    body.extend_from_slice(&p.to_be_bytes());
                    body.extend_from_slice(&v.to_be_bytes());
                }
            }
            _ => return Self::error_response(TPM_RC_VALUE),
        }

        let total = (10 + body.len()) as u32;
        let mut out = Vec::with_capacity(total as usize);
        out.extend_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        out.extend_from_slice(&total.to_be_bytes());
        out.extend_from_slice(&TPM_RC_SUCCESS.to_be_bytes());
        out.extend_from_slice(&body);
        out
    }

    fn cmd_pcr_extend(&mut self, tag: u16, cmd: &[u8]) -> Vec<u8> {
        if tag != TPM_ST_SESSIONS || cmd.len() < 22 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let pcr_index = u32::from_be_bytes([cmd[10], cmd[11], cmd[12], cmd[13]]);
        if pcr_index as usize >= PCR_COUNT {
            return Self::error_response(TPM_RC_VALUE);
        }
        let auth_size = u32::from_be_bytes([cmd[14], cmd[15], cmd[16], cmd[17]]) as usize;
        let Some(mut off) = 18usize.checked_add(auth_size) else {
            return Self::error_response(TPM_RC_AUTH_SIZE);
        };
        if off > cmd.len() {
            return Self::error_response(TPM_RC_AUTH_SIZE);
        }
        if off + 4 > cmd.len() {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let digest_count =
            u32::from_be_bytes([cmd[off], cmd[off + 1], cmd[off + 2], cmd[off + 3]]) as usize;
        off += 4;

        let mut rec = PcrExtendRecord {
            pcr_index,
            sha256: None,
            sha1: None,
        };
        // Validate every digest before mutating any PCR so failed commands leave state untouched.
        for _ in 0..digest_count {
            if off + 2 > cmd.len() {
                return Self::error_response(TPM_RC_COMMAND_SIZE);
            }
            let alg = u16::from_be_bytes([cmd[off], cmd[off + 1]]);
            off += 2;
            match alg {
                TPM_ALG_SHA256 => {
                    if off + 32 > cmd.len() {
                        return Self::error_response(TPM_RC_COMMAND_SIZE);
                    }
                    let mut d = [0u8; 32];
                    d.copy_from_slice(&cmd[off..off + 32]);
                    off += 32;
                    rec.sha256 = Some(d);
                }
                TPM_ALG_SHA1 => {
                    if off + 20 > cmd.len() {
                        return Self::error_response(TPM_RC_COMMAND_SIZE);
                    }
                    let mut d = [0u8; 20];
                    d.copy_from_slice(&cmd[off..off + 20]);
                    off += 20;
                    rec.sha1 = Some(d);
                }
                _ => return Self::error_response(TPM_RC_VALUE),
            }
        }
        if let Some(d) = rec.sha256
            && self.config.active_banks.contains(&TPM_ALG_SHA256)
        {
            self.pre_extend_sha256(pcr_index as usize, &d);
        }
        if let Some(d) = rec.sha1
            && self.config.active_banks.contains(&TPM_ALG_SHA1)
        {
            self.pre_extend_sha1(pcr_index as usize, &d);
        }
        self.extends.push(rec);

        // Spec-compliant TPM_ST_SESSIONS response:
        // header(10) + paramSize(4, =0) + authSession(nonceSize=0(2) + attrs=0(1) + hmacSize=0(2)) = 19 bytes.
        Self::session_ok_response()
    }

    fn cmd_pcr_read(&self, cmd: &[u8]) -> Vec<u8> {
        if cmd.len() < 14 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let sel_count = u32::from_be_bytes([cmd[10], cmd[11], cmd[12], cmd[13]]) as usize;
        let mut off = 14usize;
        let mut sel_out = Vec::new();
        let mut digests_out = Vec::new();
        let mut num_digests = 0u32;

        sel_out.extend_from_slice(&(sel_count as u32).to_be_bytes());
        for _ in 0..sel_count {
            if off + 3 > cmd.len() {
                return Self::error_response(TPM_RC_COMMAND_SIZE);
            }
            let alg = u16::from_be_bytes([cmd[off], cmd[off + 1]]);
            let size_of_sel = cmd[off + 2] as usize;
            off += 3;
            if off + size_of_sel > cmd.len() {
                return Self::error_response(TPM_RC_COMMAND_SIZE);
            }
            let bitmap = &cmd[off..off + size_of_sel];
            off += size_of_sel;

            sel_out.extend_from_slice(&alg.to_be_bytes());
            sel_out.push(size_of_sel as u8);
            sel_out.extend_from_slice(bitmap);

            for pcr in 0..PCR_COUNT {
                let byte_idx = pcr / 8;
                let bit = 1u8 << (pcr % 8);
                if byte_idx < bitmap.len() && (bitmap[byte_idx] & bit) != 0 {
                    match alg {
                        TPM_ALG_SHA256 if self.config.active_banks.contains(&TPM_ALG_SHA256) => {
                            digests_out.extend_from_slice(&32u16.to_be_bytes());
                            digests_out.extend_from_slice(&self.pcr_sha256[pcr]);
                            num_digests += 1;
                        }
                        TPM_ALG_SHA1 if self.config.active_banks.contains(&TPM_ALG_SHA1) => {
                            digests_out.extend_from_slice(&20u16.to_be_bytes());
                            digests_out.extend_from_slice(&self.pcr_sha1[pcr]);
                            num_digests += 1;
                        }
                        _ => {}
                    }
                }
            }
        }

        let mut body = Vec::new();
        body.extend_from_slice(&self.pcr_update_counter.to_be_bytes());
        body.extend_from_slice(&sel_out);
        body.extend_from_slice(&num_digests.to_be_bytes());
        body.extend_from_slice(&digests_out);

        let total = (10 + body.len()) as u32;
        let mut out = Vec::with_capacity(total as usize);
        out.extend_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        out.extend_from_slice(&total.to_be_bytes());
        out.extend_from_slice(&TPM_RC_SUCCESS.to_be_bytes());
        out.extend_from_slice(&body);
        out
    }

    fn cmd_get_random(&mut self, cmd: &[u8]) -> Vec<u8> {
        if cmd.len() < 12 {
            return Self::error_response(TPM_RC_COMMAND_SIZE);
        }
        let requested = u16::from_be_bytes([cmd[10], cmd[11]]) as usize;
        let count = requested.min(48);
        let mut bytes = Vec::with_capacity(count);
        for _ in 0..count {
            self.rng_state ^= self.rng_state >> 12;
            self.rng_state ^= self.rng_state << 25;
            self.rng_state ^= self.rng_state >> 27;
            let v = self.rng_state.wrapping_mul(0x2545_F491_4F6C_DD1D);
            bytes.push((v >> 56) as u8);
        }

        let total = (12 + count) as u32;
        let mut out = Vec::with_capacity(total as usize);
        out.extend_from_slice(&TPM_ST_NO_SESSIONS.to_be_bytes());
        out.extend_from_slice(&total.to_be_bytes());
        out.extend_from_slice(&TPM_RC_SUCCESS.to_be_bytes());
        out.extend_from_slice(&(count as u16).to_be_bytes());
        out.extend_from_slice(&bytes);
        out
    }
}

/// Computes SHA-256 using the `sha2` crate.
pub fn sha256(data: &[u8]) -> [u8; 32] {
    Sha256::digest(data).into()
}

/// Computes SHA-1 using the `sha1` crate.
pub fn sha1(data: &[u8]) -> [u8; 20] {
    Sha1::digest(data).into()
}
