//! Coreboot-style AML bytecode and ACPI resource descriptor combinators.

/// 3cdff6f7-4267-4555-ad05-b30a3d8938de in ACPI `ToUUID` byte order (HID over I2C).
pub const HID_I2C_DSM_UUID: [u8; 16] = [
    0xf7, 0xf6, 0xdf, 0x3c, 0x67, 0x42, 0x55, 0x45, 0xad, 0x05, 0xb3, 0x0a, 0x3d, 0x89, 0x38, 0xde,
];

/// Encodes an ACPI AML `PkgLength` for a package body of `body_len` bytes.
pub fn pkg_length(body_len: usize) -> Vec<u8> {
    if body_len + 1 < 64 {
        vec![(body_len + 1) as u8]
    } else if body_len + 2 < 4096 {
        let total = body_len + 2;
        vec![0x40 | (total & 0x0f) as u8, ((total >> 4) & 0xff) as u8]
    } else if body_len + 3 < 1_048_576 {
        let total = body_len + 3;
        vec![
            0x80 | (total & 0x0f) as u8,
            ((total >> 4) & 0xff) as u8,
            ((total >> 12) & 0xff) as u8,
        ]
    } else {
        let total = body_len + 4;
        vec![
            0xc0 | (total & 0x0f) as u8,
            ((total >> 4) & 0xff) as u8,
            ((total >> 12) & 0xff) as u8,
            ((total >> 20) & 0xff) as u8,
        ]
    }
}

fn wrap_pkg(opcode: &[u8], body: &[u8]) -> Vec<u8> {
    let len = pkg_length(body.len());
    let mut out = Vec::with_capacity(opcode.len() + len.len() + body.len());
    out.extend_from_slice(opcode);
    out.extend_from_slice(&len);
    out.extend_from_slice(body);
    out
}

fn pad_name_seg(seg: &str) -> [u8; 4] {
    let mut out = [b'_'; 4];
    for (slot, &b) in out.iter_mut().zip(seg.as_bytes()) {
        *slot = b;
    }
    out
}

/// Encodes an AML `NameString` (e.g. `"\\_SB"`, `"PCI0"`, `"\\_SB.I2C0"`).
pub fn name_string(path: &str) -> Vec<u8> {
    let mut out = Vec::new();
    let rest = if let Some(s) = path.strip_prefix('\\') {
        out.push(b'\\');
        s
    } else {
        let mut r = path;
        while let Some(s) = r.strip_prefix('^') {
            out.push(b'^');
            r = s;
        }
        r
    };

    if rest.is_empty() {
        out.push(0x00);
        return out;
    }

    let segs: Vec<[u8; 4]> = rest.split('.').map(pad_name_seg).collect();
    match segs.as_slice() {
        [only] => out.extend_from_slice(only),
        [a, b] => {
            out.push(0x2e); // DualNamePrefix
            out.extend_from_slice(a);
            out.extend_from_slice(b);
        }
        many => {
            out.push(0x2f); // MultiNamePrefix
            out.push(many.len() as u8);
            for seg in many {
                out.extend_from_slice(seg);
            }
        }
    }
    out
}

/// Concatenates AML fragments in order.
pub fn concat(parts: &[&[u8]]) -> Vec<u8> {
    let total: usize = parts.iter().map(|p| p.len()).sum();
    let mut out = Vec::with_capacity(total);
    for p in parts {
        out.extend_from_slice(p);
    }
    out
}

/// `Scope (path) { body... }` (`ScopeOp = 0x10`).
pub fn scope(path: &str, body: &[u8]) -> Vec<u8> {
    let mut inner = name_string(path);
    inner.extend_from_slice(body);
    wrap_pkg(&[0x10], &inner)
}

/// `Device (name) { body... }` (`ExtOpPrefix 0x5B`, `DeviceOp 0x82`).
pub fn device(name: &[u8; 4], body: &[u8]) -> Vec<u8> {
    let mut inner = Vec::with_capacity(4 + body.len());
    inner.extend_from_slice(name);
    inner.extend_from_slice(body);
    wrap_pkg(&[0x5b, 0x82], &inner)
}

/// `Name (name, value)` (`NameOp = 0x08`).
pub fn name(name: &[u8; 4], value: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(5 + value.len());
    out.push(0x08);
    out.extend_from_slice(name);
    out.extend_from_slice(value);
    out
}

/// AML string literal (`StringPrefix = 0x0D`, NUL-terminated).
pub fn string(s: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity(s.len() + 2);
    out.push(0x0d);
    out.extend_from_slice(s.as_bytes());
    out.push(0x00);
    out
}

/// AML integer literal using the smallest canonical encoding.
pub fn integer(val: u64) -> Vec<u8> {
    match val {
        0 => vec![0x00],
        1 => vec![0x01],
        2..=0xff => vec![0x0a, val as u8],
        0x100..=0xffff => {
            let [lo, hi] = (val as u16).to_le_bytes();
            vec![0x0b, lo, hi]
        }
        0x1_0000..=0xffff_ffff => {
            let mut v = Vec::with_capacity(5);
            v.push(0x0c);
            v.extend_from_slice(&(val as u32).to_le_bytes());
            v
        }
        _ => {
            let mut v = Vec::with_capacity(9);
            v.push(0x0e);
            v.extend_from_slice(&val.to_le_bytes());
            v
        }
    }
}

/// AML `Buffer` (`BufferOp = 0x11`).
pub fn buffer(data: &[u8]) -> Vec<u8> {
    let mut body = integer(data.len() as u64);
    body.extend_from_slice(data);
    wrap_pkg(&[0x11], &body)
}

/// AML `Package` (`PackageOp = 0x12`).
pub fn package(elements: &[&[u8]]) -> Vec<u8> {
    let total: usize = 1 + elements.iter().map(|e| e.len()).sum::<usize>();
    let mut body = Vec::with_capacity(total);
    body.push(elements.len() as u8);
    for elem in elements {
        body.extend_from_slice(elem);
    }
    wrap_pkg(&[0x12], &body)
}

/// AML `If (pred) { then_body }` (`IfOp = 0xA0`).
pub fn if_op(pred: &[u8], then_body: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(pred.len() + then_body.len());
    body.extend_from_slice(pred);
    body.extend_from_slice(then_body);
    wrap_pkg(&[0xa0], &body)
}

/// AML `LEqual (lhs, rhs)` (`LEqualOp = 0x93`).
pub fn lequal(lhs: &[u8], rhs: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(1 + lhs.len() + rhs.len());
    out.push(0x93);
    out.extend_from_slice(lhs);
    out.extend_from_slice(rhs);
    out
}

/// AML `Return (expr)` (`ReturnOp = 0xA4`).
pub fn return_op(expr: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(1 + expr.len());
    out.push(0xa4);
    out.extend_from_slice(expr);
    out
}

/// AML `Method (name, arg_count) { body }` (`MethodOp = 0x14`).
pub fn method(name: &[u8; 4], arg_count: u8, body: &[u8]) -> Vec<u8> {
    let mut inner = Vec::with_capacity(5 + body.len());
    inner.extend_from_slice(name);
    inner.push(arg_count & 0x07);
    inner.extend_from_slice(body);
    wrap_pkg(&[0x14], &inner)
}

/// Builds `Method (_DSM, 4)` dispatching `Arg0 == uuid` and `Arg2 == fn_index`
/// to the corresponding return expression, falling back to `Buffer() { 0x00 }`.
pub fn dsm(uuid: &[u8; 16], functions: &[(u64, &[u8])]) -> Vec<u8> {
    let mut uuid_then = Vec::new();
    for &(fn_idx, ret_expr) in functions {
        // Arg2 = 0x6A
        let branch = if_op(&lequal(&[0x6a], &integer(fn_idx)), &return_op(ret_expr));
        uuid_then.extend_from_slice(&branch);
    }
    // Arg0 = 0x68
    let if_uuid = if_op(&lequal(&[0x68], &buffer(uuid)), &uuid_then);
    let fallback = return_op(&buffer(&[0x00]));
    method(b"_DSM", 4, &concat(&[&if_uuid, &fallback]))
}

/// Convenience `_DSM` for HID-over-I2C devices returning `hid_desc_reg` for function 1.
pub fn hid_i2c_dsm(hid_desc_reg: u16) -> Vec<u8> {
    let fn0 = buffer(&[0x03]);
    let fn1 = integer(u64::from(hid_desc_reg));
    dsm(&HID_I2C_DSM_UUID, &[(0, &fn0), (1, &fn1)])
}

/// Wraps ACPI resource descriptors with an EndTag (`0x79, 0x00`) into an AML `Buffer`
/// suitable for `name(b"_CRS", &crs(&[...]))`.
pub fn crs(descriptors: &[&[u8]]) -> Vec<u8> {
    let total: usize = descriptors.iter().map(|d| d.len()).sum::<usize>() + 2;
    let mut raw = Vec::with_capacity(total);
    for desc in descriptors {
        raw.extend_from_slice(desc);
    }
    raw.extend_from_slice(&[0x79, 0x00]); // EndTag
    buffer(&raw)
}

/// ACPI 32-Bit Fixed Memory Range Descriptor (Tag `0x86`, ReadWrite).
pub fn memory32_fixed(base: u32, size: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(12);
    out.push(0x86);
    out.extend_from_slice(&9u16.to_le_bytes());
    out.push(0x01); // ReadWrite
    out.extend_from_slice(&base.to_le_bytes());
    out.extend_from_slice(&size.to_le_bytes());
    out
}

/// ACPI `I2cSerialBusV2` Resource Descriptor (Tag `0x8E`, 7-bit addressing, consumer).
pub fn i2c_serial_bus_v2(address: u16, speed_hz: u32, source: &str) -> Vec<u8> {
    let payload_len = (15 + source.len() + 1) as u16;
    let mut out = Vec::with_capacity(3 + usize::from(payload_len));
    out.push(0x8e); // GenericSerialBusConnection
    out.extend_from_slice(&payload_len.to_le_bytes());
    out.push(2); // RevisionId = 2 (I2cSerialBusV2)
    out.push(0); // ResourceSourceIndex = 0
    out.push(1); // SerialBusType = 1 (I2C)
    out.push(0x02); // GeneralFlags: ResourceConsumer
    out.extend_from_slice(&0u16.to_le_bytes()); // TypeSpecificFlags (7-bit)
    out.push(1); // TypeSpecificRevisionId = 1
    out.extend_from_slice(&6u16.to_le_bytes()); // TypeDataLength = 6
    out.extend_from_slice(&speed_hz.to_le_bytes());
    out.extend_from_slice(&address.to_le_bytes());
    out.extend_from_slice(source.as_bytes());
    out.push(0);
    out
}

/// ACPI `GpioInt` Resource Descriptor (Tag `0x8C`, consumer).
pub fn gpio_int(pin: u16, active_low: bool, edge: bool, source: &str) -> Vec<u8> {
    let payload_len = (20 + 2 + source.len() + 1) as u16;
    let int_flags: u16 = u16::from(edge) | (u16::from(active_low) << 1);
    let mut out = Vec::with_capacity(3 + usize::from(payload_len));
    out.push(0x8c); // GpioConnection
    out.extend_from_slice(&payload_len.to_le_bytes());
    out.push(1); // RevisionId = 1
    out.push(0); // ConnectionType = 0 (Interrupt)
    out.extend_from_slice(&1u16.to_le_bytes()); // GeneralFlags: ResourceConsumer
    out.extend_from_slice(&int_flags.to_le_bytes());
    out.push(0); // PinConfig: PullDefault
    out.extend_from_slice(&0u16.to_le_bytes()); // DriveStrength
    out.extend_from_slice(&0u16.to_le_bytes()); // DebounceTimeout
    out.extend_from_slice(&23u16.to_le_bytes()); // PinTableOffset
    out.push(0); // ResourceSourceIndex
    out.extend_from_slice(&25u16.to_le_bytes()); // ResourceSourceOffset
    out.extend_from_slice(&0u16.to_le_bytes()); // VendorDataOffset
    out.extend_from_slice(&0u16.to_le_bytes()); // VendorDataLength
    out.extend_from_slice(&pin.to_le_bytes());
    out.extend_from_slice(source.as_bytes());
    out.push(0);
    out
}
