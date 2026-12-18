//! File boundaries for operator-selected configurations, local robot packages
//! and reports. The operator chooses the directory. Package files must be
//! regular siblings inside it. Treat that directory as stable during import.

use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    path::Path,
    sync::atomic::{AtomicU64, Ordering},
};

const CONFIG_BYTES: usize = 256 * 1024;

pub fn sha256(bytes: &[u8]) -> String {
    use std::fmt::Write;
    let mut result = String::with_capacity(64);
    for byte in Sha256::digest(bytes) {
        write!(result, "{byte:02x}").unwrap();
    }
    result
}

/// Avoid including home directories in diagnostics and exported logs.
pub fn label(path: &Path) -> &str {
    path.file_name().and_then(|s| s.to_str()).unwrap_or("file")
}

fn regular(path: &Path) -> io::Result<()> {
    if !fs::symlink_metadata(path)?.is_file() {
        return Err(io::Error::other("expected a regular file without symlinks"));
    }
    Ok(())
}

pub(crate) fn read(path: &Path, limit: usize) -> io::Result<Vec<u8>> {
    regular(path)?;
    let mut options = File::options();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    }
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        options.custom_flags(0x0020_0000); // FILE_FLAG_OPEN_REPARSE_POINT
    }
    let file = options.open(path)?;
    let meta = file.metadata()?;
    if !meta.is_file() {
        return Err(io::Error::other("expected a regular file"));
    }
    let too_large = || io::Error::other(format!("exceeds {limit} byte limit"));
    if meta.len() > limit as u64 {
        return Err(too_large());
    }
    // A file can grow after the metadata check.
    let mut bytes = Vec::with_capacity(meta.len() as usize);
    file.take(limit as u64 + 1).read_to_end(&mut bytes)?;
    if bytes.len() > limit {
        return Err(too_large());
    }
    Ok(bytes)
}

/// Offline case files can include both solver samples from every tick.
/// Keep the smaller configuration limit for all runtime inputs.
pub fn read_report(path: &Path) -> Result<Vec<u8>, String> {
    read(path, 4 * 1024 * 1024).map_err(|e| format!("{}: {e}", label(path)))
}

pub fn read_config(path: impl AsRef<Path>) -> Result<String, String> {
    let path = path.as_ref();
    let bytes = read(path, CONFIG_BYTES).map_err(|e| format!("{}: {e}", label(path)))?;
    String::from_utf8(bytes).map_err(|_| format!("{}: expected UTF-8", label(path)))
}

/// Make replacement opt-in. Replacing a rig or a report writes a sibling
/// first, so a failed write leaves the previous file intact.
pub fn write(path: &Path, data: &[u8], replace: bool) -> io::Result<()> {
    let mut options = OpenOptions::new();
    options.create_new(true).write(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    if !replace {
        return options.open(path)?.write_all(data);
    }
    match regular(path) {
        Ok(()) => (),
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let id = NEXT.fetch_add(1, Ordering::Relaxed);
    let temp = path.with_file_name(format!(".rusty-{}-{id}.tmp", std::process::id()));
    let mut file = options.open(&temp)?;
    let result = file.write_all(data).and_then(|_| file.sync_all());
    drop(file);
    let result = result.and_then(|_| fs::rename(&temp, path));
    if result.is_err() {
        let _ = fs::remove_file(&temp);
    }
    result
}
