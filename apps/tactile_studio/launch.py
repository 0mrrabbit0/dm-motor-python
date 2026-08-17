#!/usr/bin/env python3
"""Application launcher for DM Tactile Studio.

The default command launches the React/Tauri product interface. ``--headless``
keeps the OpenCV renderer available for automated captures and CI; ``--backend``
is the private JSON-lines transport used by the desktop shell.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path

WINDOW_NAME = "DM Tactile Studio"
DEFAULT_ADAPTER_SN = "14AA044B241402B10DDBDAFE448040BB"
REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
LEGACY_CALIBRATION = REPOSITORY_ROOT / "gripper_calibration.json"
LEGACY_TACTILE_CONTROL = REPOSITORY_ROOT / "tactile_control.json"
DEFAULT_CALIBRATION_DIRECTORY = Path(
    os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")
) / "dm-gripper" / "calibrations" / "mechanical"
DEFAULT_TACTILE_CALIBRATION_DIRECTORY = Path(
    os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")
) / "dm-gripper" / "calibrations" / "tactile"
if (REPOSITORY_ROOT / "apps" / "tactile_studio").is_dir():
    sys.path.insert(0, str(REPOSITORY_ROOT))


def _load_runtime_dependencies() -> None:
    """Import ABI-bound hardware packages only inside the selected backend."""
    global cv2, np
    global SimulatedTactileSensor, TactileOutput, TactileRecorder, TactileReplay, XenseSensor
    global FrameRateMeter, ResultantHistory, render_dashboard
    global INFERENCE_OUTPUTS, FORCE_CURVE_OUTPUTS

    import cv2 as cv2_module
    import numpy as numpy_module
    from apps.tactile_studio.backend.dm_gripper_studio.simulation import (
        SimulatedTactileSensor as SimulatedSensor,
    )
    from dm_gripper import (
        TactileOutput as Output,
        TactileRecorder as Recorder,
        TactileReplay as Replay,
        XenseSensor as Sensor,
    )
    from dm_gripper.presentation.visualization import (
        FrameRateMeter as RateMeter,
        ResultantHistory as History,
        render_dashboard as render,
    )

    cv2 = cv2_module
    np = numpy_module
    SimulatedTactileSensor = SimulatedSensor
    TactileOutput = Output
    TactileRecorder = Recorder
    TactileReplay = Replay
    XenseSensor = Sensor
    FrameRateMeter = RateMeter
    ResultantHistory = History
    render_dashboard = render
    INFERENCE_OUTPUTS = (
        Output.RECTIFY,
        Output.DEPTH,
        Output.MARKER_2D,
        Output.FORCE,
        Output.FORCE_RESULTANT,
    )
    FORCE_CURVE_OUTPUTS = (
        Output.RECTIFY,
        Output.FORCE_RESULTANT,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--serial",
        action="append",
        metavar="SERIAL",
        help="sensor serial number; repeat once for a second sensor",
    )
    parser.add_argument(
        "--replay",
        action="append",
        type=Path,
        metavar="DIRECTORY",
        help="recording directory; repeat once for a second recording",
    )
    parser.add_argument("--mock", action="store_true", help="show deterministic synthetic data")
    ownership = parser.add_mutually_exclusive_group()
    ownership.add_argument(
        "--observe",
        action="store_true",
        help="subscribe to another tactile program without opening Xense devices",
    )
    ownership.add_argument(
        "--direct",
        action="store_true",
        help="open Xense devices directly (exclusive hardware ownership)",
    )
    parser.add_argument(
        "--mock-sensors",
        type=int,
        choices=(1, 2),
        default=1,
        help="number of synthetic tactile channels used with --mock (default: 1)",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--inference",
        action="store_true",
        help="also display Depth, Marker2D, and force-field images",
    )
    mode.add_argument(
        "--raw",
        action="store_true",
        help="disable inference and show only the tactile camera image",
    )
    parser.add_argument("--frames", type=int, default=0, help="stop after N updates; 0 runs until Q")
    parser.add_argument(
        "--history-seconds",
        type=float,
        default=10.0,
        help="rolling ForceResultant curve duration (default: 10 seconds)",
    )
    parser.add_argument("--headless", action="store_true", help="render without opening a GUI window")
    parser.add_argument("--backend", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--scan-sensors", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--snapshot", type=Path, help="write the final dashboard image on exit")
    parser.add_argument(
        "--record",
        type=Path,
        metavar="DIRECTORY",
        help="record displayed samples; dual streams use one subdirectory per serial",
    )
    parser.add_argument(
        "--screenshot-dir",
        type=Path,
        default=Path("diag_data/tactile_screenshots"),
        help="directory used by the S key",
    )
    parser.add_argument(
        "--adapter-sn",
        default=DEFAULT_ADAPTER_SN,
        help="DM CAN-FD adapter serial number; use an empty value for auto-detection",
    )
    parser.add_argument(
        "--can-id",
        type=lambda value: int(value, 0),
        default=0x01,
        help="DM4310 CAN ID (default: 0x01)",
    )
    parser.add_argument(
        "--master-id",
        type=lambda value: int(value, 0),
        default=0x11,
        help="motor feedback/master ID (default: 0x11)",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        help="explicit calibration JSON to load before the next Studio calibration",
    )
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        default=DEFAULT_CALIBRATION_DIRECTORY,
        help="directory for immutable Studio mechanical-calibration records",
    )
    parser.add_argument(
        "--tactile-control",
        type=Path,
        help="explicit tactile control JSON used as the next calibration template",
    )
    parser.add_argument(
        "--tactile-calibration-dir",
        type=Path,
        default=DEFAULT_TACTILE_CALIBRATION_DIRECTORY,
        help="directory for immutable Studio tactile-calibration records",
    )
    parser.add_argument(
        "--friction-model",
        type=Path,
        help="optional mechanism-bound LuGre model JSON",
    )
    return parser.parse_args()


def _mock_rectify(offset: int):
    def factory(frame_seq: int, _: float) -> np.ndarray:
        height, width = 400, 700
        x = np.linspace(0, 1, width, dtype=np.float32)
        y = np.linspace(0, 1, height, dtype=np.float32)[:, None]
        image = np.empty((height, width, 3), dtype=np.uint8)
        image[..., 0] = np.clip(50 + 80 * x, 0, 255).astype(np.uint8)
        image[..., 1] = np.clip(45 + 100 * y, 0, 255).astype(np.uint8)
        image[..., 2] = 58
        center = (width // 2 + int(70 * np.sin(frame_seq * 0.04 + offset)), height // 2)
        cv2.circle(image, center, 78, (95, 145, 220), -1, cv2.LINE_AA)
        cv2.circle(image, center, 42, (75, 105, 170), -1, cv2.LINE_AA)
        return image

    return factory


def _mock_depth(offset: int):
    def factory(frame_seq: int, _: float) -> np.ndarray:
        y, x = np.mgrid[-1:1:80j, -1:1:140j]
        center = 0.25 * np.sin(frame_seq * 0.04 + offset)
        return (2.4 * np.exp(-((x - center) ** 2 + y**2) / 0.16)).astype(np.float32)

    return factory


def _mock_force(offset: int):
    def factory(frame_seq: int, _: float) -> np.ndarray:
        y, x = np.mgrid[-1:1:16j, -1:1:28j]
        phase = frame_seq * 0.04 + offset
        weight = np.exp(-((x - 0.25 * np.sin(phase)) ** 2 + y**2) / 0.2)
        return np.stack((0.15 * weight, 0.1 * np.cos(phase) * weight, weight), axis=-1).astype(np.float32)

    return factory


def _mock_markers(frame_seq: int, _: float) -> np.ndarray:
    y, x = np.mgrid[30:370:16j, 30:670:28j]
    x = x + 3.0 * np.sin(frame_seq * 0.04)
    return np.stack((x, y), axis=-1).astype(np.float32)


def _mock_resultant(frame_seq: int, _: float) -> np.ndarray:
    phase = frame_seq * 0.04
    return np.asarray((0.1, 0.2 * np.sin(phase), 2.5, 0.01, 0.02, 0.03), dtype=np.float32)


def _create_mock(sensor_id: str, offset: int, *, raw: bool, inferred: bool) -> SimulatedTactileSensor:
    factories = {TactileOutput.RECTIFY: _mock_rectify(offset)}
    if not raw:
        factories[TactileOutput.FORCE_RESULTANT] = _mock_resultant
    if inferred:
        factories.update(
            {
                TactileOutput.DEPTH: _mock_depth(offset),
                TactileOutput.MARKER_2D: _mock_markers,
                TactileOutput.FORCE: _mock_force(offset),
            }
        )
    return SimulatedTactileSensor(sensor_id, output_factories=factories)


def _build_sources(args: argparse.Namespace):
    selected_modes = sum((bool(args.serial or args.direct), bool(args.replay), args.mock))
    if selected_modes > 1:
        raise SystemExit("choose only one source type: --serial, --replay, or --mock")
    if args.observe:
        raise SystemExit("--observe does not create direct tactile sources")
    if args.frames < 0:
        raise SystemExit("--frames must be non-negative")
    if args.history_seconds <= 0:
        raise SystemExit("--history-seconds must be positive")
    if args.headless and args.frames == 0:
        raise SystemExit("--headless requires --frames N")
    if args.replay and args.record:
        raise SystemExit("--record cannot be combined with --replay")
    if not args.mock and args.mock_sensors != 1:
        raise SystemExit("--mock-sensors requires --mock")

    if args.mock:
        return [
            _create_mock(sensor_id, offset, raw=args.raw, inferred=args.inference)
            for sensor_id, offset in (("MOCK_LEFT", 0), ("MOCK_RIGHT", 2))[
                : args.mock_sensors
            ]
        ]
    if args.replay:
        if len(args.replay) > 2:
            raise SystemExit("at most two --replay directories are supported")
        return [TactileReplay(path, loop=args.frames == 0) for path in args.replay]

    serials = args.serial
    if serials is None:
        devices = XenseSensor.enumerate()
        if not devices:
            raise SystemExit("no Xense sensors found; connect a sensor or use --mock")
        serials = [device.serial_number for device in devices[:2]]
        print("Auto-selected sensor(s): " + ", ".join(serials))
    if not 1 <= len(serials) <= 2:
        raise SystemExit("provide one or two --serial values")
    if len(set(serials)) != len(serials):
        raise SystemExit("sensor serial numbers must be different")

    return [
        XenseSensor(
            serial,
            outputs=(
                INFERENCE_OUTPUTS
                if args.inference
                else (TactileOutput.RECTIFY,)
                if args.raw
                else FORCE_CURVE_OUTPUTS
            ),
            disable_infer=args.raw,
        )
        for serial in serials
    ]


def _save_image(path: Path, dashboard: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), dashboard):
        raise RuntimeError(f"failed to write image: {path}")
    print(f"Saved {path}")


def _run_headless(args: argparse.Namespace, sources) -> int:
    """Run the dependency-light renderer used by scripted captures."""
    dashboard = None
    updates = 0

    with ExitStack() as stack:
        for source in sources:
            stack.enter_context(source)
        meters = {source.sensor_id: FrameRateMeter() for source in sources}
        histories = {
            source.sensor_id: ResultantHistory(duration_s=args.history_seconds)
            for source in sources
        }
        recorders = []
        if args.record is not None:
            for source in sources:
                directory = args.record if len(sources) == 1 else args.record / source.sensor_id
                recorder = TactileRecorder(
                    directory,
                    sensor_id=source.sensor_id,
                    metadata={
                        "producer": "dm_tactile_studio",
                        "mode": "full" if args.inference else "raw" if args.raw else "force_curves",
                    },
                )
                stack.enter_context(recorder)
                recorders.append(recorder)

        while args.frames == 0 or updates < args.frames:
            samples = [source.read() for source in sources]
            if recorders:
                for recorder, sample in zip(recorders, samples, strict=True):
                    recorder.record(sample)
            for sample in samples:
                meters[sample.sensor_id].update()
                histories[sample.sensor_id].update(sample)
            dashboard = render_dashboard(
                samples,
                fps_by_sensor={sensor_id: meter.fps for sensor_id, meter in meters.items()},
                histories_by_sensor=histories,
            )
            updates += 1
            if args.mock:
                time.sleep(1.0 / 30.0)

    if dashboard is not None and args.snapshot is not None:
        _save_image(args.snapshot, dashboard)
    print(f"Rendered {updates} dashboard update(s).")
    return 0


def _backend_config(args: argparse.Namespace):
    from apps.tactile_studio.backend.dm_gripper_studio.server import (
        StudioBackendConfig,
    )

    from dm_gripper.runtime.maintenance import (
        MechanicalCalibrationArchive,
        TactileCalibrationArchive,
    )

    calibration_directory = args.calibration_dir.expanduser().resolve()
    if args.calibration is not None:
        calibration_path = args.calibration.expanduser().resolve()
    else:
        calibration_path = MechanicalCalibrationArchive(
            calibration_directory
        ).resolve_active()
        if calibration_path is None and LEGACY_CALIBRATION.is_file():
            # Import the last pre-archive source-checkout calibration once.
            # Every new Studio result is still written to the archive.
            calibration_path = LEGACY_CALIBRATION.resolve()

    tactile_calibration_directory = args.tactile_calibration_dir.expanduser().resolve()
    if args.tactile_control is not None:
        tactile_config_path = args.tactile_control.expanduser().resolve()
    else:
        tactile_config_path = TactileCalibrationArchive(
            tactile_calibration_directory
        ).resolve_active()
        if tactile_config_path is None and LEGACY_TACTILE_CONTROL.is_file():
            tactile_config_path = LEGACY_TACTILE_CONTROL.resolve()

    return StudioBackendConfig(
        history_seconds=args.history_seconds,
        record_directory=None if args.record is None else args.record.expanduser(),
        max_frames=args.frames,
        paced_source=bool(args.mock or args.replay),
        adapter_serial=args.adapter_sn or None,
        can_id=args.can_id,
        master_id=args.master_id,
        calibration_path=calibration_path,
        calibration_directory=calibration_directory,
        tactile_config_path=tactile_config_path,
        tactile_calibration_directory=tactile_calibration_directory,
        friction_path=(
            None
            if args.friction_model is None
            else args.friction_model.expanduser().resolve()
        ),
    )


def _run_backend(args: argparse.Namespace, sources) -> int:
    from apps.tactile_studio.backend.dm_gripper_studio.server import run_server

    return run_server(sources, _backend_config(args))


def _run_observer_backend(args: argparse.Namespace) -> int:
    from apps.tactile_studio.backend.dm_gripper_studio.server import (
        run_observer_server,
    )
    from dm_gripper.presentation.live_stream import default_tactile_stream_path

    return run_observer_server(default_tactile_stream_path(), _backend_config(args))


def _scan_sensors() -> int:
    devices = XenseSensor.enumerate()
    print(
        json.dumps(
            [
                {
                    "serial_number": device.serial_number,
                    "camera_id": str(device.camera_id),
                }
                for device in devices
            ],
            ensure_ascii=False,
            separators=(",", ":"),
        )
    )
    return 0


def _desktop_backend_options(args: argparse.Namespace) -> list[str]:
    options: list[str] = []
    observer_mode = bool(
        args.observe
        or not (args.direct or args.serial or args.replay or args.mock)
    )
    for serial in args.serial or ():
        options.extend(("--serial", serial))
    for replay in args.replay or ():
        options.extend(("--replay", str(replay)))
    if args.mock:
        options.extend(("--mock", "--mock-sensors", str(args.mock_sensors)))
    elif not args.replay:
        # Desktop live mode is read-only by default. Direct acquisition remains
        # available explicitly for standalone diagnostics.
        options.append("--observe" if observer_mode else "--direct")
    if not observer_mode and args.raw:
        options.append("--raw")
    elif not observer_mode:
        # The desktop surface exposes Depth, Force and Marker2D views, so a
        # normal GUI launch must request their data. Headless mode keeps its
        # historical lightweight default in _build_sources().
        options.append("--inference")
    if args.frames:
        options.extend(("--frames", str(args.frames)))
    options.extend(("--history-seconds", str(args.history_seconds)))
    if args.record is not None:
        options.extend(("--record", str(args.record.expanduser())))
    options.extend(
        (
            "--adapter-sn",
            args.adapter_sn,
            "--can-id",
            hex(args.can_id),
            "--master-id",
            hex(args.master_id),
            "--calibration-dir",
            str(args.calibration_dir.expanduser().resolve()),
            "--tactile-calibration-dir",
            str(args.tactile_calibration_dir.expanduser().resolve()),
        )
    )
    if args.calibration is not None:
        options.extend(
            (
                "--calibration",
                str(args.calibration.expanduser().resolve()),
            )
        )
    if args.tactile_control is not None:
        options.extend(
            (
                "--tactile-control",
                str(args.tactile_control.expanduser().resolve()),
            )
        )
    if args.friction_model is not None:
        options.extend(
            ("--friction-model", str(args.friction_model.expanduser().resolve()))
        )
    return options


def _backend_python_candidates(repository: Path) -> list[Path]:
    candidates: list[Path] = []
    explicit = os.environ.get("DM_TACTILE_STUDIO_PYTHON")
    if explicit:
        candidates.append(Path(explicit).expanduser())
    candidates.extend(
        (
            Path(sys.executable),
            repository / ".venv/bin/python",
        )
    )
    for command in ("python3.10", "python3", "python"):
        resolved = shutil.which(command)
        if resolved:
            candidates.append(Path(resolved))
    home = Path.home()
    for root in (
        home / "miniconda3/envs",
        home / "miniforge3/envs",
        home / "anaconda3/envs",
    ):
        if root.is_dir():
            candidates.extend(sorted(root.glob("*/bin/python")))
    unique: list[Path] = []
    seen: set[Path] = set()
    for candidate in candidates:
        resolved = candidate.resolve()
        if resolved not in seen and resolved.is_file() and os.access(resolved, os.X_OK):
            seen.add(resolved)
            unique.append(resolved)
    return unique


def _select_backend_python(repository: Path, *, require_xense: bool) -> Path:
    probe_imports = "import cv2, numpy, dm_gripper"
    if require_xense:
        probe_imports += ", xensesdk"
    probe = (
        "import sys; "
        "assert sys.version_info[:2] == (3, 10), "
        "f'CPython 3.10 required, got {sys.version.split()[0]}'; "
        + probe_imports
    )
    environment = os.environ.copy()
    source_path = str(repository / "src")
    existing_pythonpath = environment.get("PYTHONPATH")
    environment["PYTHONPATH"] = (
        source_path
        if not existing_pythonpath
        else os.pathsep.join((source_path, existing_pythonpath))
    )
    failures: list[str] = []
    candidates = _backend_python_candidates(repository)
    explicit = os.environ.get("DM_TACTILE_STUDIO_PYTHON")
    for candidate in candidates:
        candidate_environment = environment.copy()
        _configure_backend_environment(candidate_environment, candidate)
        try:
            result = subprocess.run(
                (str(candidate), "-c", probe),
                cwd=repository,
                env=candidate_environment,
                capture_output=True,
                text=True,
                timeout=12,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            failures.append(f"{candidate}: {exc}")
            continue
        if result.returncode == 0:
            return candidate
        detail = (result.stderr or result.stdout).strip().splitlines()
        failures.append(f"{candidate}: {detail[-1] if detail else 'probe failed'}")
        if explicit and candidate == Path(explicit).expanduser().resolve():
            break
    requirement = "XenseSDK、DM usb_class、OpenCV" if require_xense else "DM usb_class、OpenCV"
    checked = "\n  ".join(failures) if failures else "未发现可执行的 Python"
    raise SystemExit(
        "DM Tactile Studio 找不到兼容的 CPython 3.10 硬件环境。\n"
        f"需要同时导入：{requirement}。\n"
        "请使用项目的 Python 3.10 环境启动，或设置 "
        "DM_TACTILE_STUDIO_PYTHON=/path/to/python。\n"
        f"已检查：\n  {checked}"
    )


def _configure_backend_environment(environment: dict[str, str], python: Path) -> None:
    prefix = python.parent.parent
    environment["DM_TACTILE_STUDIO_PYTHON"] = str(python)
    environment["PATH"] = os.pathsep.join(
        (str(python.parent), environment.get("PATH", ""))
    )
    native_lib = prefix / "lib"
    if native_lib.is_dir():
        existing = environment.get("LD_LIBRARY_PATH")
        environment["LD_LIBRARY_PATH"] = (
            str(native_lib)
            if not existing
            else os.pathsep.join((str(native_lib), existing))
        )
    if (prefix / "conda-meta").is_dir():
        environment["CONDA_PREFIX"] = str(prefix)
        environment["CONDA_DEFAULT_ENV"] = prefix.name


def _run_desktop(args: argparse.Namespace) -> int:
    repository = REPOSITORY_ROOT
    studio = repository / "apps" / "tactile_studio"
    environment = os.environ.copy()
    environment["DM_TACTILE_STUDIO_OPTIONS"] = json.dumps(_desktop_backend_options(args))
    backend_python = _select_backend_python(
        repository,
        # The desktop can switch from shared observation to direct acquisition
        # without restarting the shell, so its backend interpreter must always
        # be capable of loading XenseSDK.
        require_xense=True,
    )
    _configure_backend_environment(environment, backend_python)
    print(f"DM Tactile Studio backend: {backend_python}", file=sys.stderr)
    release_binary = studio / "src-tauri/target/release/dm-tactile-studio"
    if release_binary.is_file() and os.access(release_binary, os.X_OK):
        return subprocess.call((str(release_binary),), cwd=repository, env=environment)
    if not (studio / "node_modules/.bin/tauri").is_file():
        raise SystemExit(
            "DM Tactile Studio frontend dependencies are not installed. Run:\n"
            "  cd apps/tactile_studio && npm install\n"
            "Then launch this command again. Headless mode remains available with --headless."
        )
    return subprocess.call(("npm", "run", "tauri", "--", "dev"), cwd=studio, env=environment)


def main() -> int:
    args = parse_args()
    if args.observe and (args.serial or args.replay or args.mock):
        raise SystemExit("--observe cannot be combined with a direct, replay, or mock source")
    if args.direct and (args.replay or args.mock):
        raise SystemExit("--direct cannot be combined with a replay or mock source")
    if args.scan_sensors:
        _load_runtime_dependencies()
        return _scan_sensors()
    if not args.headless and not args.backend:
        return _run_desktop(args)
    _load_runtime_dependencies()
    if args.observe:
        if args.headless:
            raise SystemExit("--observe is available in the desktop or --backend Studio process")
        return _run_observer_backend(args)
    sources = _build_sources(args)
    return _run_headless(args, sources) if args.headless else _run_backend(args, sources)


if __name__ == "__main__":
    raise SystemExit(main())
