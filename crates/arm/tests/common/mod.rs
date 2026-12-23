//! Test code from the real assembler.

use std::process::Command;

struct TempFile(std::path::PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

pub fn assemble(triple: &str, asm: &str) -> Vec<u8> {
    let id = std::process::id();
    static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let obj = TempFile(std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.o")));
    let bin = TempFile(std::env::temp_dir().join(format!("femu-arm-test-{id}-{n}.bin")));

    let out = Command::new("llvm-mc")
        .args(["-triple", triple, "-filetype=obj", "-o"])
        .arg(&obj.0)
        .stdin(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .and_then(|mut child| {
            use std::io::Write;
            child.stdin.as_mut().unwrap().write_all(asm.as_bytes())?;
            child.wait_with_output()
        })
        .expect("llvm-mc must be available");
    assert!(
        out.status.success(),
        "llvm-mc failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let oc = Command::new("llvm-objcopy")
        .args(["-O", "binary"])
        .arg(&obj.0)
        .arg(&bin.0)
        .output()
        .expect("llvm-objcopy must be available");
    assert!(
        oc.status.success(),
        "objcopy failed: {}",
        String::from_utf8_lossy(&oc.stderr)
    );
    std::fs::read(&bin.0).unwrap()
}
