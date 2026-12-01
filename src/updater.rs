use flate2::read::GzDecoder;
use serde::Deserialize;
use std::cmp::Ordering;
use std::fs;
use std::io::{Cursor, Read, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc::{self, Receiver};
use std::time::Duration;
use tar::Archive;

pub const GITHUB_REPO: &str = "polychroms/rusted-physics";
pub const CURRENT_VERSION: &str = env!("CARGO_PKG_VERSION");
const USER_AGENT: &str = concat!("RustedPhysics/", env!("CARGO_PKG_VERSION"));

#[derive(Debug, Clone)]
pub struct ReleaseInfo {
    pub tag_name: String,
    pub version: String,
    pub title: String,
    pub notes: String,
    pub html_url: String,
    pub asset_name: String,
    pub download_url: String,
    pub asset_size: u64,
}

#[derive(Debug, Clone)]
pub enum UpdateStatus {
    Idle,
    Checking,
    UpToDate { latest: String },
    Available(ReleaseInfo),
    Downloading { downloaded: u64, total: u64 },
    ReadyToRestart { version: String, path: PathBuf },
    Error(String),
}

pub enum UpdateEvent {
    CheckDone(Result<Option<ReleaseInfo>, String>),
    DownloadProgress { downloaded: u64, total: u64 },
    InstallDone(Result<(String, PathBuf), String>),
}

#[derive(Deserialize)]
struct GithubAsset {
    name: String,
    browser_download_url: String,
    size: u64,
}

#[derive(Deserialize)]
struct GithubRelease {
    tag_name: String,
    #[serde(default)]
    name: String,
    #[serde(default)]
    body: String,
    #[serde(default)]
    html_url: String,
    #[serde(default)]
    assets: Vec<GithubAsset>,
}

pub fn normalize_version(v: &str) -> String {
    v.trim().trim_start_matches(['v', 'V']).to_string()
}

pub fn compare_versions(a: &str, b: &str) -> Ordering {
    let parse = |s: &str| -> Vec<u64> {
        normalize_version(s)
            .split(|c: char| !c.is_ascii_digit())
            .filter(|p| !p.is_empty())
            .map(|p| p.parse::<u64>().unwrap_or(0))
            .collect()
    };
    let va = parse(a);
    let vb = parse(b);
    let n = va.len().max(vb.len());
    for i in 0..n {
        let da = *va.get(i).unwrap_or(&0);
        let db = *vb.get(i).unwrap_or(&0);
        match da.cmp(&db) {
            Ordering::Equal => continue,
            ord => return ord,
        }
    }
    Ordering::Equal
}

pub fn is_running_appimage() -> bool {
    std::env::var_os("APPIMAGE").is_some_and(|v| !v.is_empty())
}

pub fn candidate_assets(version: &str, os: &str, arch: &str, appimage: bool) -> Vec<String> {
    let ver = normalize_version(version);
    match (os, arch) {
        ("linux", "x86_64") => {
            let ai = format!("Rusted_Physics-{ver}-x86_64.AppImage");
            let tar = "rusted-physics-linux-x86_64.tar.gz".to_string();
            if appimage {
                vec![ai, tar]
            } else {
                vec![tar, ai]
            }
        }
        ("linux", "aarch64") => {
            let ai = format!("Rusted_Physics-{ver}-aarch64.AppImage");
            let tar = "rusted-physics-linux-aarch64.tar.gz".to_string();
            if appimage {
                vec![ai, tar]
            } else {
                vec![tar, ai]
            }
        }
        ("windows", "x86_64" | "aarch64") => vec!["rusted-physics.exe".to_string()],
        ("macos", "aarch64") => vec![
            "rusted-physics-macos-arm64.tar.gz".to_string(),
            "rusted-physics-macos-x86_64.tar.gz".to_string(),
        ],
        ("macos", "x86_64") => vec![
            "rusted-physics-macos-x86_64.tar.gz".to_string(),
            "rusted-physics-macos-arm64.tar.gz".to_string(),
        ],
        _ => Vec::new(),
    }
}

fn http_agent(read_secs: u64) -> ureq::Agent {
    ureq::AgentBuilder::new()
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(read_secs))
        .user_agent(USER_AGENT)
        .build()
}

fn fetch_latest_release() -> Result<ReleaseInfo, String> {
    let api_url = format!("https://api.github.com/repos/{GITHUB_REPO}/releases/latest");
    let appimage = is_running_appimage();
    let (os, arch) = (std::env::consts::OS, std::env::consts::ARCH);

    match http_agent(15)
        .get(&api_url)
        .set("Accept", "application/vnd.github+json")
        .call()
    {
        Ok(resp) => {
            let body = resp
                .into_string()
                .map_err(|e| format!("Invalid GitHub response: {e}"))?;
            let rel: GithubRelease =
                serde_json::from_str(&body).map_err(|e| format!("Invalid GitHub JSON: {e}"))?;
            let version = normalize_version(&rel.tag_name);
            let candidates = candidate_assets(&version, os, arch, appimage);
            let asset = candidates
                .iter()
                .find_map(|want| rel.assets.iter().find(|a| a.name.eq_ignore_ascii_case(want)))
                .ok_or_else(|| format!("No {os}/{arch} asset in release {}", rel.tag_name))?;
            let title = if rel.name.trim().is_empty() {
                format!("Rusted Physics {}", rel.tag_name)
            } else {
                rel.name.trim().to_string()
            };
            let html_url = if rel.html_url.is_empty() {
                format!("https://github.com/{GITHUB_REPO}/releases/tag/{}", rel.tag_name)
            } else {
                rel.html_url
            };
            Ok(ReleaseInfo {
                tag_name: rel.tag_name,
                version,
                title,
                notes: rel.body.trim().to_string(),
                html_url,
                asset_name: asset.name.clone(),
                download_url: asset.browser_download_url.clone(),
                asset_size: asset.size,
            })
        }
        Err(_) => fetch_via_redirect(os, arch, appimage),
    }
}

/// Fallback when GitHub REST API is rate-limited (no API quota consumed).
fn fetch_via_redirect(os: &str, arch: &str, appimage: bool) -> Result<ReleaseInfo, String> {
    let latest_url = format!("https://github.com/{GITHUB_REPO}/releases/latest");
    let agent = ureq::AgentBuilder::new()
        .redirects(0)
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(15))
        .user_agent(USER_AGENT)
        .build();
    let resp = agent
        .get(&latest_url)
        .call()
        .map_err(|e| format!("Update check failed: {e}"))?;
    let loc = resp
        .header("Location")
        .ok_or_else(|| "No published release found yet".to_string())?;
    let tag_name = loc
        .rsplit('/')
        .next()
        .filter(|s| !s.is_empty() && *s != "releases")
        .ok_or_else(|| "No published release found yet".to_string())?
        .to_string();
    let version = normalize_version(&tag_name);
    let candidates = candidate_assets(&version, os, arch, appimage);
    let asset_name = candidates
        .into_iter()
        .next()
        .ok_or_else(|| format!("Unsupported platform {os}/{arch}"))?;
    let download_url =
        format!("https://github.com/{GITHUB_REPO}/releases/download/{tag_name}/{asset_name}");
    Ok(ReleaseInfo {
        tag_name: tag_name.clone(),
        version,
        title: format!("Rusted Physics {tag_name}"),
        notes: String::new(),
        html_url: format!("https://github.com/{GITHUB_REPO}/releases/tag/{tag_name}"),
        asset_name,
        download_url,
        asset_size: 0,
    })
}

pub fn spawn_check() -> Receiver<UpdateEvent> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let res = fetch_latest_release().map(|rel| {
            if compare_versions(&rel.version, CURRENT_VERSION) == Ordering::Greater {
                Some(rel)
            } else {
                None
            }
        });
        let _ = tx.send(UpdateEvent::CheckDone(res));
    });
    rx
}

pub fn spawn_install(release: ReleaseInfo) -> Receiver<UpdateEvent> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let res = download_and_install(&release, &tx);
        let _ = tx.send(UpdateEvent::InstallDone(res));
    });
    rx
}

fn target_executable_path() -> Result<PathBuf, String> {
    if let Some(appimage) = std::env::var_os("APPIMAGE").filter(|v| !v.is_empty()) {
        return Ok(PathBuf::from(appimage));
    }
    std::env::current_exe().map_err(|e| format!("Cannot resolve current executable: {e}"))
}

fn download_and_install(
    rel: &ReleaseInfo,
    tx: &mpsc::Sender<UpdateEvent>,
) -> Result<(String, PathBuf), String> {
    let target = target_executable_path()?;
    let target_dir = target
        .parent()
        .ok_or_else(|| "Invalid executable directory".to_string())?;

    let resp = http_agent(120)
        .get(&rel.download_url)
        .call()
        .map_err(|e| format!("Download failed: {e}"))?;

    let total = resp
        .header("Content-Length")
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(rel.asset_size);

    let mut reader = resp.into_reader();
    let mut bytes = Vec::with_capacity(total.min(32 * 1024 * 1024) as usize);
    let mut buf = [0u8; 32 * 1024];
    let mut downloaded = 0u64;
    loop {
        let n = reader
            .read(&mut buf)
            .map_err(|e| format!("Download interrupted: {e}"))?;
        if n == 0 {
            break;
        }
        bytes.extend_from_slice(&buf[..n]);
        downloaded += n as u64;
        let _ = tx.send(UpdateEvent::DownloadProgress { downloaded, total });
    }

    if bytes.len() < 4096 {
        return Err("Downloaded update payload is unexpectedly small".to_string());
    }

    let payload = if rel.asset_name.ends_with(".tar.gz") {
        extract_binary_from_targz(&bytes)?
    } else {
        bytes
    };

    // Basic executable header verification before replacing the binary.
    #[cfg(target_os = "linux")]
    if !payload.starts_with(b"\x7fELF") {
        return Err("Downloaded file is not a valid Linux executable/AppImage".to_string());
    }
    #[cfg(target_os = "windows")]
    if !payload.starts_with(b"MZ") {
        return Err("Downloaded file is not a valid Windows executable".to_string());
    }

    let tmp_path = target_dir.join(format!(".rusted-physics-update-{}.part", std::process::id()));
    {
        let mut f = fs::File::create(&tmp_path)
            .map_err(|e| format!("Cannot write to {} ({e})", target_dir.display()))?;
        f.write_all(&payload)
            .map_err(|e| format!("Failed writing update file: {e}"))?;
        f.sync_all().ok();
    }

    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(&tmp_path, fs::Permissions::from_mode(0o755))
            .map_err(|e| format!("Failed setting executable permission: {e}"))?;
    }

    replace_executable(&tmp_path, &target)?;
    Ok((rel.version.clone(), target))
}

fn extract_binary_from_targz(data: &[u8]) -> Result<Vec<u8>, String> {
    let gz = GzDecoder::new(Cursor::new(data));
    let mut archive = Archive::new(gz);
    for entry in archive
        .entries()
        .map_err(|e| format!("Failed reading tar archive: {e}"))?
    {
        let mut entry = entry.map_err(|e| format!("Invalid tar entry: {e}"))?;
        let path = entry
            .path()
            .map_err(|e| format!("Invalid tar entry path: {e}"))?;
        let file_name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
        if file_name == "rusted-physics" {
            let mut out = Vec::new();
            entry
                .read_to_end(&mut out)
                .map_err(|e| format!("Failed extracting binary: {e}"))?;
            return Ok(out);
        }
    }
    Err("Archive did not contain rusted-physics binary".to_string())
}

fn replace_executable(tmp_path: &Path, target: &Path) -> Result<(), String> {
    #[cfg(windows)]
    {
        let backup = target.with_extension("exe.old");
        let _ = fs::remove_file(&backup);
        fs::rename(target, &backup)
            .map_err(|e| format!("Failed backing up current executable: {e}"))?;
        if let Err(e) = fs::rename(tmp_path, target) {
            let _ = fs::rename(&backup, target);
            return Err(format!("Failed installing updated executable: {e}"));
        }
        Ok(())
    }
    #[cfg(not(windows))]
    {
        fs::rename(tmp_path, target).map_err(|e| {
            let _ = fs::remove_file(tmp_path);
            format!("Failed replacing {}: {e}", target.display())
        })
    }
}

fn spawn_reaped(mut cmd: Command) -> std::io::Result<u32> {
    let mut child = cmd.spawn()?;
    let pid = child.id();
    std::thread::spawn(move || {
        let _ = child.wait();
    });
    Ok(pid)
}

pub fn relaunch(path: &Path) -> Result<(), String> {
    let mut cmd = Command::new(path);
    cmd.stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null());

    #[cfg(unix)]
    cmd.env_remove("APPIMAGE")
        .env_remove("APPDIR")
        .env_remove("ARGV0")
        .env_remove("OWD")
        .env_remove("LD_LIBRARY_PATH");

    spawn_reaped(cmd)
        .map(|_| ())
        .map_err(|e| format!("Failed to relaunch {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn semver_comparison_handles_v_prefix_and_multidigit() {
        assert_eq!(compare_versions("v0.1.0", "0.1.0"), Ordering::Equal);
        assert_eq!(compare_versions("v0.2.0", "0.1.0"), Ordering::Greater);
        assert_eq!(compare_versions("0.10.0", "0.2.0"), Ordering::Greater);
        assert_eq!(compare_versions("0.1.0", "0.1.1"), Ordering::Less);
    }

    #[test]
    fn asset_selection_prefers_appimage_when_running_as_appimage() {
        let ai = candidate_assets("v0.2.0", "linux", "x86_64", true);
        assert_eq!(ai[0], "Rusted_Physics-0.2.0-x86_64.AppImage");
        let bin = candidate_assets("v0.2.0", "linux", "x86_64", false);
        assert_eq!(bin[0], "rusted-physics-linux-x86_64.tar.gz");
        let win = candidate_assets("0.2.0", "windows", "x86_64", false);
        assert_eq!(win[0], "rusted-physics.exe");
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn relaunch_reaps_exited_child_without_zombie() {
        let mut cmd = Command::new("/bin/sh");
        cmd.args(["-c", "exit 0"]);
        let pid = spawn_reaped(cmd).expect("spawn /bin/sh");
        let proc_stat = format!("/proc/{pid}/stat");
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < deadline {
            if fs::read_to_string(&proc_stat).is_err() {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        panic!(
            "relaunched child {pid} remained as zombie: {:?}",
            fs::read_to_string(&proc_stat)
        );
    }
}
