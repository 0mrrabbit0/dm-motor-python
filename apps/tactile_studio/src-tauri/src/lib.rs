use base64::prelude::*;
use serde_json::{json, Value};
use std::{
    env, fs,
    io::{BufRead, BufReader, Write},
    path::{Path, PathBuf},
    process::{Child, ChildStdin, Command, Stdio},
    sync::Mutex,
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tauri::{AppHandle, Emitter, Listener, Manager, State};

struct BackendProcess {
    child: Child,
    stdin: ChildStdin,
}

#[derive(Default)]
struct BackendRuntime {
    process: Option<BackendProcess>,
    initial_options_consumed: bool,
}

#[derive(Default)]
struct BackendState(Mutex<BackendRuntime>);

fn application_root() -> PathBuf {
    if let Some(configured) = env::var_os("DM_TACTILE_STUDIO_ROOT") {
        let root = PathBuf::from(configured);
        return root.canonicalize().unwrap_or(root);
    }
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../..")
        .canonicalize()
        .unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../.."))
}

fn backend_script(root: &Path) -> Result<PathBuf, String> {
    let script = root.join("apps/tactile_studio/launch.py");
    if script.is_file() {
        Ok(script)
    } else {
        Err(format!(
            "Studio 后端不存在：{}。请重新运行交付包 install.sh。",
            script.display()
        ))
    }
}

fn append_python_path(command: &mut Command, root: &Path) {
    let mut paths = vec![root.to_path_buf()];
    let source = root.join("src");
    if source.is_dir() {
        paths.push(source);
    }
    if let Some(existing) = env::var_os("PYTHONPATH") {
        paths.extend(env::split_paths(&existing));
    }
    if let Ok(joined) = env::join_paths(paths) {
        command.env("PYTHONPATH", joined);
    }
}

fn env_backend_options() -> Vec<String> {
    env::var("DM_TACTILE_STUDIO_OPTIONS")
        .ok()
        .and_then(|raw| serde_json::from_str::<Vec<String>>(&raw).ok())
        .unwrap_or_default()
}

fn emit_backend_line(app: &AppHandle, line: String, is_stderr: bool) {
    if !is_stderr {
        if let Ok(event) = serde_json::from_str::<Value>(&line) {
            let _ = app.emit("studio://event", event);
            return;
        }
    }
    let message = line.trim();
    if !message.is_empty() {
        let _ = app.emit(
            "studio://event",
            json!({
                "type": "log",
                "level": if is_stderr { "warning" } else { "info" },
                "message": message,
            }),
        );
    }
}

#[tauri::command]
fn spawn_backend(
    app: AppHandle,
    state: State<'_, BackendState>,
    options: Option<Vec<String>>,
) -> Result<(), String> {
    let mut guard = state.0.lock().map_err(|_| "backend state is poisoned")?;
    if let Some(mut previous) = guard.process.take() {
        let _ = writeln!(previous.stdin, "{{\"action\":\"shutdown\"}}");
        let _ = previous.child.kill();
        let _ = previous.child.wait();
    }

    let root = application_root();
    let script = backend_script(&root)?;
    let python = env::var("DM_TACTILE_STUDIO_PYTHON").unwrap_or_else(|_| "python3".into());
    let configured = if guard.initial_options_consumed {
        Vec::new()
    } else {
        guard.initial_options_consumed = true;
        env_backend_options()
    };
    let selected = if configured.is_empty() {
        options.unwrap_or_default()
    } else {
        configured
    };

    let mut command = Command::new(&python);
    command
        .arg(&script)
        .arg("--backend")
        .args(&selected)
        .current_dir(&root)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    append_python_path(&mut command, &root);
    let mut child = command
        .spawn()
        .map_err(|error| format!("无法启动 Python 硬件引擎 ({python}): {error}"))?;
    let stdin = child.stdin.take().ok_or("无法连接 Python 标准输入")?;
    let stdout = child.stdout.take().ok_or("无法连接 Python 标准输出")?;
    let stderr = child.stderr.take().ok_or("无法连接 Python 错误输出")?;

    let _ = app.emit("studio://event", json!({ "type": "backend_starting" }));
    let output_app = app.clone();
    thread::spawn(move || {
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            emit_backend_line(&output_app, line, false);
        }
        let _ = output_app.emit("studio://event", json!({ "type": "backend_exit" }));
    });
    let error_app = app.clone();
    thread::spawn(move || {
        for line in BufReader::new(stderr).lines().map_while(Result::ok) {
            emit_backend_line(&error_app, line, true);
        }
    });

    guard.process = Some(BackendProcess { child, stdin });
    Ok(())
}

#[tauri::command]
fn send_backend(state: State<'_, BackendState>, command: Value) -> Result<(), String> {
    let mut guard = state.0.lock().map_err(|_| "backend state is poisoned")?;
    let process = guard.process.as_mut().ok_or("Python 硬件引擎尚未运行")?;
    let line = serde_json::to_string(&command).map_err(|error| error.to_string())?;
    writeln!(process.stdin, "{line}").map_err(|error| format!("发送命令失败: {error}"))?;
    process
        .stdin
        .flush()
        .map_err(|error| format!("刷新命令失败: {error}"))
}

#[tauri::command]
fn scan_tactile_sensors() -> Result<Value, String> {
    let root = application_root();
    let script = backend_script(&root)?;
    let python = env::var("DM_TACTILE_STUDIO_PYTHON").unwrap_or_else(|_| "python3".into());
    let mut command = Command::new(&python);
    command
        .arg(&script)
        .arg("--scan-sensors")
        .current_dir(&root)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    append_python_path(&mut command, &root);
    let mut child = command
        .spawn()
        .map_err(|error| format!("无法启动 Xense 扫描 ({python}): {error}"))?;
    let deadline = Instant::now() + Duration::from_secs(8);
    loop {
        match child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(50)),
            Ok(None) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err("Xense 扫描超时，请检查 USB 连接后重试".to_string());
            }
            Err(error) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("等待 Xense 扫描失败：{error}"));
            }
        }
    }
    let output = child
        .wait_with_output()
        .map_err(|error| format!("读取 Xense 扫描结果失败：{error}"))?;
    if !output.status.success() {
        let detail = String::from_utf8_lossy(&output.stderr).trim().to_string();
        return Err(if detail.is_empty() {
            format!("Xense 扫描进程退出：{}", output.status)
        } else {
            detail
        });
    }
    // Some SDK builds print discovery diagnostics to stdout. The Python helper
    // emits the machine-readable device array last, so parse from the tail.
    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .lines()
        .rev()
        .find_map(|line| serde_json::from_str::<Value>(line).ok())
        .filter(Value::is_array)
        .ok_or_else(|| "Xense 扫描没有返回有效的设备列表".to_string())
}

#[tauri::command]
fn shutdown_backend(state: State<'_, BackendState>) -> Result<(), String> {
    let mut guard = state.0.lock().map_err(|_| "backend state is poisoned")?;
    if let Some(mut process) = guard.process.take() {
        let _ = writeln!(process.stdin, "{{\"action\":\"shutdown\"}}");
        let _ = process.stdin.flush();
        thread::sleep(Duration::from_millis(120));
        if process.child.try_wait().ok().flatten().is_none() {
            let _ = process.child.kill();
        }
        let _ = process.child.wait();
    }
    Ok(())
}

#[tauri::command]
fn save_snapshot(data_url: String) -> Result<String, String> {
    let encoded = data_url
        .split_once(',')
        .map(|(_, body)| body)
        .ok_or("截图数据格式无效")?;
    let bytes = BASE64_STANDARD
        .decode(encoded)
        .map_err(|error| error.to_string())?;
    let directory = env::var_os("DM_TACTILE_STUDIO_DATA_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| application_root().join("diag_data"))
        .join("tactile_screenshots");
    fs::create_dir_all(&directory).map_err(|error| error.to_string())?;
    let epoch_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|error| error.to_string())?
        .as_millis();
    let path = directory.join(format!("studio-{epoch_ms}.png"));
    fs::write(&path, bytes).map_err(|error| error.to_string())?;
    Ok(path.display().to_string())
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    tauri::Builder::default()
        .manage(BackendState::default())
        .invoke_handler(tauri::generate_handler![
            spawn_backend,
            send_backend,
            scan_tactile_sensors,
            shutdown_backend,
            save_snapshot
        ])
        .setup(|app| {
            let handle = app.handle().clone();
            app.listen("tauri://close-requested", move |_| {
                if let Some(state) = handle.try_state::<BackendState>() {
                    let _ = shutdown_backend(state);
                }
            });
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("error while running DM Tactile Studio");
}
