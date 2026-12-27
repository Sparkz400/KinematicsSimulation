"""An MCP server on top of kinematics_sim, for LLM clients (Claude Desktop and Code, Cursor, any MCP client); docs/mcp.md.

Run it with `kinematics-sim-mcp` (stdio) after `pip install "kinematics-sim[mcp]"`, or without installing:
`uvx --from "kinematics-sim[mcp]" kinematics-sim-mcp`.

Configs live in named sessions in this process's memory, so a conversation can keep and compare variants. Every result
is compact JSON with the units in the keys, tables capped to their top rows, and a "notes" field with what the numbers
cannot claim.
"""

from __future__ import annotations

import difflib
import inspect
import json
import math
import os
import shutil
import sys
import warnings
from functools import partial, wraps
from pathlib import Path
from typing import Any

import anyio
import anyio.to_thread
import numpy as np
from mcp.server.mcpserver import Context, MCPServer
from mcp.server.mcpserver.exceptions import ToolError

import kinematics_sim as ks

# A call that runs longer is given up and its job cancelled: no new run starts, the thread ends once the runs under way do.
TIMEOUT_S = float(os.environ.get("KINEMATICS_SIM_MCP_TIMEOUT_S", "900"))
HEARTBEAT_S = 5.0  # between progress notices
MAX_ROWS = 25
# Bounds that keep one call (or a client's retries) from using the machine for hours, and the sessions, which live in
# this process, from growing without end. The counts multiply the runs of a tool; all are far above the defaults.
MAX_SESSIONS = 32  # a 33rd drops the least recently used (there is no tool to delete one)
MAX_RUNS = 200  # optimise_cycle `runs` (default 40)
MAX_POINTS = 20  # positioning_accuracy `points` (default 5)
MAX_BANDS = 200  # runs over what is uncertain, for low and high
MAX_REPEATS = 20  # positioning_accuracy `repeats` (default 5)
MAX_NODES = 41  # workspace_map `points` a side (default 21): 1681 nodes, as text
MAX_SAMPLES = 200  # samples of one signal or curve in a result
MAX_SIGNALS = 10  # signals of one signals_of_run

ESTIMATES = (
    "Only one machine (a ball screw bench) was measured; friction, damping, stiffness and similar values of the other "
    "configs are estimates (bounds in [bounds]), so comparisons are sounder than absolute numbers; resource "
    "kinematics-sim://limits has the rest."
)

mcp = MCPServer(
    "kinematics-sim",
    instructions=(
        "A physics simulator of motion machines (gantries, parallel pickers, arms, parallel kinematics on cylinders "
        "and cables, cranes, presses, web handling) with servo drive models: cycle loads, sizing verdicts, catalogue "
        "motor search, loop margins, accuracy. Start with "
        "list_machines and describe_machine, keep configs in sessions (create_session, set_config_values), then "
        "check_sizing / analyze_cycle / find_motor. Every result has 'notes': pass them on, do not overclaim. "
        + ESTIMATES
    ),
    version=ks.__version__,
)

_sessions: dict[str, ks.Config] = {}


def _tool(function: Any) -> Any:
    """`mcp.tool()` for a function whose result also says what it was made with: the program's version and commit, the
    catalogue's hash, and of a session's config its hash and how many of its values are assumed (tool made_with)."""

    def traced(out: Any, arguments: dict[str, Any]) -> Any:
        if not isinstance(out, dict) or "made_with" in out:
            return out
        made = ks.build()
        if arguments.get("session") is not None:
            of = _config(arguments["session"]).made_with()
            made["config_sha256"] = of["config_sha256"]
            made["assumed_values"] = len(of["assumed"])
        return {**out, "made_with": made}

    signature = inspect.signature(function)

    if inspect.iscoroutinefunction(function):

        @wraps(function)
        async def call(*args: Any, **kwargs: Any) -> Any:
            return traced(await function(*args, **kwargs), signature.bind(*args, **kwargs).arguments)

    else:

        @wraps(function)
        def call(*args: Any, **kwargs: Any) -> Any:
            return traced(function(*args, **kwargs), signature.bind(*args, **kwargs).arguments)

    mcp.tool()(call)
    return call


# --- plain JSON ------------------------------------------------------------------------------------------------------


def _plain(v: Any) -> Any:
    """NumPy and floats to compact JSON: 4 significant digits, NaN and infinity as None."""
    if isinstance(v, np.ndarray):
        return [_plain(x) for x in v.tolist()]
    if isinstance(v, (np.bool_, bool)):
        return bool(v)
    if isinstance(v, (np.integer, int)):
        return int(v)
    if isinstance(v, (np.floating, float)):
        f = float(v)
        return None if not math.isfinite(f) else float(f"{f:.4g}")
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    return v


def _rows(table: dict[str, Any], columns: list[str] | None = None) -> list[dict[str, Any]]:
    """A dict of equal-length columns as rows, only the columns named (those the table has)."""
    cols = [c for c in (columns or list(table)) if c in table and not isinstance(table[c], dict)]
    n = len(table[cols[0]]) if cols else 0
    return [{c: _plain(table[c][i]) for c in cols} for i in range(n)]


def _capped(rows: list[dict[str, Any]], top: int = MAX_ROWS) -> dict[str, Any]:
    top = max(1, min(top, 200))
    out: dict[str, Any] = {"rows": rows[:top], "row_count": len(rows)}
    if len(rows) > top:
        out["rows_left_out"] = len(rows) - top
    return out


# --- sessions --------------------------------------------------------------------------------------------------------


def _machine_ids() -> list[str]:
    return [m["id"] for m in ks.machines()]


def _um(x: float) -> float | None:
    """m as micrometres (rad as microradians), None for a figure that is not there."""
    return None if x != x else round(1e6 * float(x), 4)



def _at_most(name: str, value: int, limit: int) -> None:
    if value > limit:
        raise ToolError(f"{name} is {value}, more than the limit of {limit} this server allows; give {limit} or fewer")


def _store(name: str, cfg: ks.Config) -> str | None:
    """Keeps `cfg` as session `name`, the most recently used; the session dropped to stay within MAX_SESSIONS, or None.
    Whatever way the config came about, the files it names are checked: every result of the session reads them. A config
    the simulator refuses is not kept: no tool could work with it, and the call would fail on `made_with` after it."""
    _check_files(cfg.named_files(), cfg.machine)
    try:
        cfg.made_with()
    except ValueError as e:
        raise ToolError(f"nothing was changed. {e}") from None
    _sessions.pop(name, None)
    dropped = next(iter(_sessions)) if len(_sessions) >= MAX_SESSIONS else None
    if dropped is not None:
        del _sessions[dropped]
    _sessions[name] = cfg
    return dropped


def _config(session: str) -> ks.Config:
    """A session's config, or a machine id's default config (not stored)."""
    if session in _sessions:
        _sessions[session] = _sessions.pop(session)  # now the most recently used
        return _sessions[session]
    if session in _machine_ids():
        return ks.Config(session)
    known = list(_sessions) + _machine_ids()
    near = difflib.get_close_matches(session, known, n=3)
    raise ToolError(
        f"no session or machine named {session!r}"
        + (f"; did you mean {', '.join(near)}?" if near else "")
        + f" Sessions: {', '.join(_sessions) or 'none'}. Machines: call list_machines."
    )


def _default_leaves(cfg: ks.Config) -> dict[str, Any] | None:
    try:
        return ks.Config(cfg.machine).leaves()
    except (KeyError, ValueError):  # a machine file's machine has no registered default
        return None


def _key_error(cfg: ks.Config, key: str, err: Exception) -> str:
    leaves = cfg.leaves()
    msg = f"{key}: " + str(err).strip("'\"")
    if key in leaves:
        return msg + f" (it is now {leaves[key]!r}, a {type(leaves[key]).__name__})"
    near = difflib.get_close_matches(key, list(leaves), n=3, cutoff=0.6)
    return msg + (f" (did you mean {', '.join(near)}?)" if near else "")


def _param_label(cfg: ks.Config, key: str) -> str | None:
    text = ks.label(cfg, f"param-{key.rsplit('.', 1)[-1]}")
    return None if text.startswith("param-") else text


# --- long calls ------------------------------------------------------------------------------------------------------


async def _call(ctx: Context | None, what: str, fn: Any, *args: Any, **kwargs: Any) -> Any:
    """`fn` in a worker thread (the simulator releases the GIL) as a `ks.Job`, with progress every 5 s and the timeout;
    where the call is given up or cancelled by the client, the job is cancelled and the thread ends soon."""
    result: Any = None
    error: BaseException | None = None
    job = ks.Job()

    async def heartbeat() -> None:
        # MCP progress must increase with every notice, and the job's runs may stand still or grow a new batch: the
        # progress is the time used of the timeout, the runs (done of planned so far) are in the message.
        elapsed = 0.0
        while True:
            await anyio.sleep(HEARTBEAT_S)
            elapsed += HEARTBEAT_S
            if ctx is not None:
                runs = f", {job.done} of {job.total} runs" if job.total else ""
                await ctx.report_progress(elapsed, TIMEOUT_S, f"{what}: running for {elapsed:.0f} s{runs}")

    try:
        with anyio.fail_after(TIMEOUT_S):
            async with anyio.create_task_group() as tg:
                tg.start_soon(heartbeat)
                try:
                    result = await anyio.to_thread.run_sync(
                        partial(job.run, partial(fn, *args, **kwargs)), abandon_on_cancel=True
                    )
                except Exception as e:  # kept out of the task group, which would wrap it
                    error = e
                except BaseException as e:
                    # A panic of the core arrives as pyo3_runtime.PanicException, a BaseException that is not
                    # importable by name. The server and its sessions stay.
                    if type(e).__name__ != "PanicException":
                        raise
                    error = ToolError(
                        f"{what}: the model failed internally (a bug in the simulator, not in the input); the "
                        "sessions are kept. Report it with the config (get_config as_toml)."
                    )
                finally:
                    job.cancel()  # a no-op once the call has returned
                    tg.cancel_scope.cancel()
    except TimeoutError:
        raise ToolError(
            f"{what} did not finish within {TIMEOUT_S:.0f} s and was given up (set KINEMATICS_SIM_MCP_TIMEOUT_S to "
            "allow longer). Narrow it: fewer runs or samples, a motor series, no bands."
        ) from None
    if isinstance(error, ToolError):
        raise error
    if error is not None:
        raise ToolError(f"{what}: {str(error).strip(chr(39))}") from None
    return result


# Files are written only where the operator says, never where a (possibly prompt-injected) model asks.
def _output_dir() -> Path:
    out = Path(os.environ.get("KINEMATICS_SIM_MCP_OUT_DIR") or Path.cwd() / "kinematics-sim-output")
    out.mkdir(parents=True, exist_ok=True)
    return out.resolve()


def _output_file(name: str, extensions: tuple[str, ...]) -> Path:
    """`name` (a file name or a relative path) inside the output folder, refused if it leads outside it (.., an
    absolute path or drive, a link or junction), has another extension, or exists (unless the operator allows)."""
    out = _output_dir()
    given = Path(name)
    # A colon also names a stream hidden in a file on Windows.
    if not name or given.anchor or ".." in given.parts or ":" in name or "\0" in name:
        raise ToolError(f"give a file name inside the output folder {out}, not a path out of it: {name!r}")
    if given.suffix.lower() not in extensions:
        raise ToolError(f"the file name must end in {' or '.join(extensions)}: {name!r}")
    target = (out / given).resolve()  # follows links and junctions, so one pointing out of the folder is caught
    if not target.is_relative_to(out) or target == out:
        raise ToolError(f"{name!r} leads outside the output folder {out}")
    target.parent.mkdir(parents=True, exist_ok=True)
    if (out / given).resolve() != target:  # a link that appeared meanwhile
        raise ToolError(f"{name!r} leads outside the output folder {out}")
    if target.exists() and os.environ.get("KINEMATICS_SIM_MCP_OVERWRITE") != "1":
        raise ToolError(f"{target} exists; give another name (the operator can allow overwriting with "
                        "KINEMATICS_SIM_MCP_OVERWRITE=1)")
    return target


# Files are read only where the operator says, too. The Rust core opens a file named by a config value when a machine is
# built: `arm.urdf_file` (the arm machine's `arm.rs` `chain`: a built-in name, else the path) and `<prefix>.table_file`
# (sim-components/src/cam.rs `Cam::from_config`: a CSV path). Both end in `_file`, and no other config key is opened
# (the CLI, app, FMI and OPC UA front ends read files of their own, not through a config key), so a key whose last
# segment ends in `_file` is a file setting. A model's value for one is refused unless it is empty, the machine's own
# default (the built-in names), or a file inside KINEMATICS_SIM_MCP_IN_DIR: else the error text would tell whether any
# path exists, and a huge file or a device would be read without bound.
MAX_INPUT_BYTES = 5_000_000
MACHINE_FILES = (".toml", ".json", ".urdf")  # as `sim-cli --machine-file` tells them apart
FILE_REFUSED = (
    "a file setting (a key ending in _file) may be empty, keep the machine's built-in value, or name a file of at most "
    f"{MAX_INPUT_BYTES // 1_000_000} MB inside the folder the operator set in KINEMATICS_SIM_MCP_IN_DIR; this value was "
    "refused"
)


def _file_allowed(value: str, folder: str | Path | None = None) -> bool:
    folder = folder or os.environ.get("KINEMATICS_SIM_MCP_IN_DIR")
    if not folder:
        return False
    try:
        # A share or another drive is refused by its name: resolving it makes Windows sign in to the computer it names.
        drive = lambda p: os.path.splitdrive(os.path.abspath(p))[0].casefold()  # noqa: E731
        if drive(value) not in (drive(folder), drive(Path(folder).resolve())):
            return False
        # A relative path is the server's working directory's, as the core opens it.
        target = Path(value).resolve()  # follows links, so one pointing out of the folder is caught
        inside = target.is_relative_to(Path(folder).resolve())
        return inside and target.is_file() and target.stat().st_size <= MAX_INPUT_BYTES
    except (OSError, ValueError):
        return False


def _check_files(files: list[tuple[str, str]], machine: str) -> None:
    """Refuses (one fixed message) any file setting of `files` (key, value) that is not allowed."""
    try:
        default = ks.Config(machine).named_files()
    except (KeyError, ValueError):  # a machine file's machine has no registered default
        default = []
    if any(value and (key, value) not in default and not _file_allowed(value) for key, value in files):
        raise ToolError(FILE_REFUSED)


def _value_file_settings(value: Any, key: str = "") -> list[tuple[str, str]]:
    """The file settings in a value for `key`, through tables and lists of any depth, as the core's `named_files` finds
    them in the finished config: this runs before the value is assigned, which opens what it names."""
    if isinstance(value, dict):
        return [f for k, v in value.items() for f in _value_file_settings(v, f"{key}.{k}" if key else k)]
    if isinstance(value, (list, tuple)):
        return [f for item in value for f in _value_file_settings(item, key)]
    named = isinstance(value, str) and key.endswith("_file") and not value.startswith("builtin:")
    return [(key, value)] if named else []


def _toml_file_settings(text: str) -> list[tuple[str, str]]:
    """The file settings of TOML text (a config, a task), also those its `set` lines write, as the core's own parser reads
    them: taken before the core opens them while it reads the text."""
    try:
        return ks.named_files(text)
    except ValueError as e:
        raise ToolError(f"the TOML text could not be read: {e}") from None


def _input_file(name: str) -> Path:
    """A recording `name` inside the folder the operator set in KINEMATICS_SIM_MCP_IN_DIR. One message for every refusal, so
    that it does not tell whether a path outside exists."""
    folder = os.environ.get("KINEMATICS_SIM_MCP_IN_DIR")
    path = str(Path(folder or ".") / name)
    if not folder or not name or not _file_allowed(path):
        raise ToolError(
            f"a recording has to be a file of at most {MAX_INPUT_BYTES // 1_000_000} MB inside the folder the operator set "
            f"in KINEMATICS_SIM_MCP_IN_DIR, named relative to it; {name!r} was refused"
        )
    return Path(path).resolve()


def _machine_file(name: str) -> Path:
    """A machine file `name` inside the input folder, or without one inside the server's working directory: the user's own
    machines lie there, and nothing but a machine file (by its extension) is read from it. One message for every refusal."""
    folder = Path(os.environ.get("KINEMATICS_SIM_MCP_IN_DIR") or Path.cwd())
    path = str(folder / name)
    if Path(name).suffix.lower() not in MACHINE_FILES or not _file_allowed(path, folder):
        raise ToolError(
            f"a machine file has to be a {', '.join(MACHINE_FILES)} file of at most {MAX_INPUT_BYTES // 1_000_000} MB inside "
            f"the folder {folder} (the operator sets another in KINEMATICS_SIM_MCP_IN_DIR), named relative to it; {name!r} was "
            "refused. Its text can be given in `machine_toml` instead"
        )
    return Path(path).resolve()


def _fmi_binaries() -> list[str]:
    """The sim-fmi libraries an FMU carries: those the operator names in KINEMATICS_SIM_FMI_BINARIES (separated by
    the path separator), or else, as sim-cli does, this platform's library beside a sim-cli on PATH."""
    named = [b for b in os.environ.get("KINEMATICS_SIM_FMI_BINARIES", "").split(os.pathsep) if b]
    if named:
        return named
    lib = {"win32": "sim_fmi.dll", "darwin": "libsim_fmi.dylib"}.get(sys.platform, "libsim_fmi.so")
    cli = shutil.which("sim-cli")
    if cli and (Path(cli).with_name(lib)).is_file():
        return [str(Path(cli).with_name(lib))]
    raise ToolError(
        f"no sim-fmi library found: the operator sets KINEMATICS_SIM_FMI_BINARIES to {lib} (a release ships it beside "
        "sim-cli; `cargo build -p sim-fmi --release` builds it), or puts a sim-cli with it beside on PATH"
    )


# --- tools: machines and configs ------------------------------------------------------------------------------------


@_tool
def list_machines() -> dict[str, Any]:
    """Every machine the simulator has: id and name. Use the id in create_session or as `session` directly."""
    return {"machines": ks.machines(), "notes": ESTIMATES}


def _bounds(cfg: ks.Config) -> dict[str, list[float]]:
    """The [bounds] table (not among the leaves) as {dotted path: [low, high]}."""
    try:
        table = cfg["bounds"]
    except KeyError:
        return {}

    def flat(prefix: str, t: dict[str, Any]) -> dict[str, list[float]]:
        out: dict[str, list[float]] = {}
        for k, v in t.items():
            out.update(flat(f"{prefix}{k}.", v) if isinstance(v, dict) else {f"{prefix}{k}": v})
        return out

    return flat("", table)


@_tool
def describe_machine(session: str) -> dict[str, Any]:
    """What a machine (id) or a session's config is: name, motors, axes, parts, the settings that matter with units,
    and which values are estimates with their low and high bounds. Call it before changing a config."""
    cfg = _config(session)
    leaves = cfg.leaves()
    sig = ks.signals(cfg)["id"]
    motors = sorted({s.split(".")[1] for s in sig if s.startswith("motor.") and s.count(".") >= 2})
    axes = sorted({s.split(".")[1] for s in sig if s.startswith("axis.") and s.count(".") >= 2})
    name = next((m["name"] for m in ks.machines() if m["id"] == cfg.machine), cfg.machine)
    main = ("parts.", "mass.", "profile.", "geometry.", "start.")
    settings = {
        k: {"value": _plain(v), **({"label": lb} if (lb := _param_label(cfg, k)) else {})}
        for k, v in leaves.items()
        if k.startswith(main) and not isinstance(v, (list, dict))
    }
    estimates = {
        k: {"value": _plain(leaves.get(k)), "low_high": _plain(v)} for k, v in _bounds(cfg).items()
    }
    effects = {k.removeprefix("effects."): v for k, v in leaves.items() if k.startswith("effects.") and isinstance(v, bool)}
    return {
        "machine": cfg.machine,
        "name": name,
        "motors": [{"id": m, "label": ks.label(cfg, f"motor-{m}")} for m in motors],
        "axes": [{"id": a, "label": ks.label(cfg, f"axis-{a}")} for a in axes],
        "settings": settings,
        "estimates_with_bounds": estimates,
        "effects_on": sorted(k for k, v in effects.items() if v),
        "effects_off": sorted(k for k, v in effects.items() if not v),
        "config_key_count": len(leaves),
        "notes": (
            "Units are in the key names (_kg, _m, _s, _nm, _rad_s...). The settings listed are a selection; get_config "
            "with a prefix reads any other section (motor., drive., ratings., friction_x., belt....). Values under "
            "estimates_with_bounds are estimates: check_sizing with bands=true shows what they do. " + ESTIMATES
        ),
    }


@_tool
def create_session(
    name: str,
    machine: str | None = None,
    toml: str | None = None,
    copy_of: str | None = None,
    machine_file: str | None = None,
    machine_toml: str | None = None,
) -> dict[str, Any]:
    """A named config kept in memory for this conversation: a machine's default (`machine`), TOML text of a config
    for `machine`, or a copy of another session (`copy_of`). The user's own machine: `machine_file`, a machine file (.toml,
    .json or .urdf) in the input folder, or `machine_toml`, the text of one; it is checked as sim-cli --machine-file does.
    An existing session of that name is replaced. At most 32 sessions are kept: one more drops the least recently used."""
    notes: list[str] = []
    if sum(x is not None for x in (machine, copy_of, machine_file, machine_toml)) != 1:
        raise ToolError("give one of `machine`, `machine_file`, `machine_toml` (each with optional `toml`) and `copy_of`")
    if copy_of is not None:
        cfg = _config(copy_of).copy()
    else:
        if machine is not None and machine not in _machine_ids():
            raise ToolError(f"unknown machine {machine!r}; call list_machines")
        own: dict[str, Any] = {}
        # The texts are looked through before the core reads them, which opens the files they name (a URDF's names none).
        texts = [t for t in (toml, machine_toml) if t]
        if machine_file is not None:
            path = own["machine_file"] = _machine_file(machine_file)
            text = path.read_text(encoding="utf-8", errors="replace")
            if path.suffix.lower() == ".toml":
                texts.append(text)
            elif path.suffix.lower() == ".json":
                try:
                    _check_files(_value_file_settings(json.loads(text)), "")
                except (ValueError, RecursionError) as e:
                    raise ToolError(f"the machine file was refused: {path}: {e}") from None
        elif machine_toml is not None:
            own["machine_text"] = machine_toml
        for text in texts:
            _check_files(_toml_file_settings(text), machine or "")
        try:
            with warnings.catch_warnings(record=True) as upgraded:  # what an older file was changed in
                warnings.simplefilter("always")
                cfg = ks.Config(machine, text=toml or None, **own)
        except (ValueError, KeyError) as e:
            raise ToolError(f"the {'TOML' if machine else 'machine file'} was refused: {e}") from None
        notes += [str(w.message) for w in upgraded]
    dropped = _store(name, cfg)
    out: dict[str, Any] = {"session": name, "machine": cfg.machine, "sessions": list(_sessions)}
    if dropped:
        out["dropped_session"] = dropped
        notes.append(f"At most {MAX_SESSIONS} sessions are kept: {dropped!r}, the least recently used, is gone.")
    if notes:
        out["notes"] = " ".join(notes)
    return out


@_tool
def made_with(session: str) -> dict[str, Any]:
    """What a result of this session is made with, to trace and repeat it: the program's version and commit, the SHA-256
    of the config's values, of the catalogue and of the files the config names, every assumed value (estimates and
    placeholders), the values without a stated source, and the effects switched off."""
    return {"made_with": _config(session).made_with(), "notes": ESTIMATES}


@_tool
def list_sessions() -> dict[str, Any]:
    """The sessions of this conversation, each with its machine and how many values differ from its default."""
    out = []
    for name, cfg in _sessions.items():
        d = _diff(cfg, _default_leaves(cfg))
        out.append({"session": name, "machine": cfg.machine, "values_changed": None if d is None else len(d)})
    return {"sessions": out}


@_tool
def get_config(
    session: str, keys: list[str] | None = None, prefix: str | None = None, as_toml: bool = False
) -> dict[str, Any]:
    """Values of a config by dotted path (`keys`, e.g. ["mass.payload_kg"]) or every value under a `prefix`
    (e.g. "motor."); `as_toml` gives the whole config as TOML text to save or edit."""
    cfg = _config(session)
    if as_toml:
        return {"toml": cfg.to_toml()}
    leaves = cfg.leaves()
    values: dict[str, Any] = {}
    errors = []
    for k in keys or []:
        try:
            values[k] = _plain(cfg[k])
        except KeyError as e:
            errors.append(_key_error(cfg, k, e))
    if prefix is not None:
        values.update({k: _plain(v) for k, v in leaves.items() if k.startswith(prefix)})
    if not keys and prefix is None:
        sections = sorted({k.split(".")[0] for k in leaves})
        return {"sections": sections, "notes": "give keys or a prefix (a section name and a dot) to read values"}
    if len(values) > 400:
        values = dict(list(values.items())[:400])
        errors.append("more than 400 values: give a longer prefix")
    return {"values": values, **({"errors": errors} if errors else {})}


@_tool
def set_config_values(session: str, values: dict[str, Any]) -> dict[str, Any]:
    """Set values in a session by dotted path, e.g. {"mass.payload_kg": 3.5, "parts.motor": "1FK2104-5AK"}. All or
    nothing: if any key or value is refused, nothing changes and each refusal is listed with a suggestion."""
    if session not in _sessions:
        raise ToolError(f"no session {session!r}: create_session first (sessions: {', '.join(_sessions) or 'none'})")
    trial = _sessions[session].copy()
    _check_files(_value_file_settings(values), trial.machine)  # assigning a *_file value reads the file
    errors = []
    for k, v in values.items():
        try:
            trial[k] = v
        except (KeyError, ValueError, OverflowError, TypeError) as e:
            errors.append(_key_error(trial, k, e))
    if errors:
        raise ToolError("nothing was changed. " + "; ".join(errors))
    _store(session, trial)
    return {"session": session, "set": {k: _plain(trial[k]) for k in values}}


def _diff(cfg: ks.Config, base: dict[str, Any] | None) -> dict[str, Any] | None:
    if base is None:
        return None
    now = cfg.leaves()
    return {
        k: {"base": _plain(base.get(k)), "now": _plain(now.get(k))}
        for k in sorted(set(now) | set(base))
        if now.get(k) != base.get(k)
    }


@_tool
def config_diff(session: str, against: str | None = None) -> dict[str, Any]:
    """What differs in a session from its machine's default config, or from another session (`against`)."""
    cfg = _config(session)
    base = _config(against).leaves() if against else _default_leaves(cfg)
    d = _diff(cfg, base)
    if d is None:
        raise ToolError("this config's machine has no default to compare with; give `against`")
    return {"session": session, "against": against or "default", "differences": d}


# --- tools: faults ---------------------------------------------------------------------------------------------------


@_tool
def list_faults(session: str, top: int = 500) -> dict[str, Any]:
    """Every fault the machine takes: part and kind, whether this config takes it (`ok`), and if not why (an effect to
    switch on, config values it lacks, or a failure that is not modelled). Inject one with inject_fault."""
    t = ks.faults(_config(session))
    rows = [
        {"part": p, "kind": k, "ok": ok, "reason": r} for p, k, ok, r in zip(t["part"], t["kind"], t["ok"], t["reason"])
    ]
    return _capped(rows, top)


def _faults_of(cfg: ks.Config) -> list[dict[str, Any]]:
    try:
        return [dict(f) for f in cfg["fault"]]
    except KeyError:
        return []


@_tool
def inject_fault(
    session: str, part: str, kind: str, severity: float = 1.0, start_s: float = 0.0, ramp_s: float = 0.0
) -> dict[str, Any]:
    """Add a fault to a session's config list: `part` and `kind` as list_faults gives them, `severity` 0 to 1, from
    `start_s` seconds into the run, reaching its severity over `ramp_s`. Faults in the list layer: the same fault again
    compounds and severity 0 does not clear one (clear_faults does), unlike Sim.inject_fault, which replaces. It is
    refused in words if the machine cannot take it (nothing is changed). run_with_faults shows what it did."""
    if session not in _sessions:
        raise ToolError(f"no session {session!r}: create_session first (sessions: {', '.join(_sessions) or 'none'})")
    trial = _sessions[session].copy()
    fault: dict[str, Any] = {"part": part, "kind": kind, "severity": severity, "start_s": start_s}
    if ramp_s:
        fault["ramp_s"] = ramp_s
    try:
        trial["fault"] = [*_faults_of(trial), fault]
        ks.Sim(trial)  # builds the machine: a fault it cannot take is refused here
    except (KeyError, ValueError, OverflowError, TypeError) as e:
        raise ToolError(f"nothing was changed. {e}") from e
    _store(session, trial)
    return {"session": session, "faults": _plain(_faults_of(trial))}


@_tool
def clear_faults(session: str) -> dict[str, Any]:
    """Take every fault out of a session, leaving the rest of its config as it is."""
    if session not in _sessions:
        raise ToolError(f"no session {session!r}: create_session first (sessions: {', '.join(_sessions) or 'none'})")
    trial = _sessions[session].copy()
    try:
        trial["fault"] = []
    except (KeyError, ValueError) as e:
        raise ToolError(f"nothing was changed. {e}") from e
    _store(session, trial)
    return {"session": session, "faults": []}


@_tool
async def run_with_faults(
    session: str, seconds: float = 2.0, path: str | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """Run the session's cycle (or a `path`) for `seconds` and say what its faults did: the severity each has now, whether
    the run reached its start, and whether a drive's monitoring (effects.drive_monitoring, which set_config_values can
    switch on) tripped after it began: which monitor, which motor, how long after."""
    if not 0 < seconds <= 60:
        raise ToolError("seconds: more than 0 and at most 60")
    cfg = _config(session)
    r = await _call(ctx, "faults", ks.fault_run, cfg, cycle=path is None, path=path, time=seconds)
    return {"faults": _rows(r), "run_s": seconds}


@_tool
async def diagnose_faults(session: str, top: int = 10, ctx: Context | None = None) -> dict[str, Any]:
    """Which signal shows the session's faults best and where in it to look: the cycle is run with the faults and without
    them. place: turning with a motor (order and hz), at a place along an axis, everywhere or unclear; expected: what the
    fault's geometry says. The signals with the largest share (difference over the healthy range) first. Needs a fault
    (inject_fault). It compares two simulated runs; it does not read a recording of the real machine."""
    r = await _call(ctx, "diagnose", ks.diagnose, _config(session))
    return {
        "place": _plain(r["place"]), "expected": _plain(r["expected"]), "sentences": r["sentences"],
        **{k: _plain(r[k]) for k in ("tripped_s", "parted_s", "compared_s")}, **_capped(_rows(r["signals"]), top),
        "notes": "What the simulated drives would show of a simulated fault. " + ESTIMATES,
    }


# --- tools: results --------------------------------------------------------------------------------------------------


def _margin(value: Any, limit: Any, ok: Any) -> float | None:
    """The share of the limit left (positive) or exceeded (negative), whichever way the check points."""
    v, lim = _plain(value), _plain(limit)
    if v is None or lim is None or lim == 0:
        return None
    return _plain(abs(lim - v) / abs(lim) * (1 if ok else -1))


@_tool
async def check_sizing(
    session: str,
    bands: bool = False,
    path: str | None = None,
    top: int = MAX_ROWS,
    numerics: bool = False,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Pass or fail of the configured cycle (or a `path`, text of a path file) against every rating: per check and
    motor the value, the limit, the margin, a one-line meaning, the unit, where the limit comes from (source) and notes;
    tightest first. not_judged lists the checks asked for that were not judged, and why; left_out the effects of the real
    machine the config has off, with their size where it is known without a run (full_physics runs them). `bands` adds each
    check's range with each estimate alone at its bounds and whether that worst case passes (slower). `numerics` adds how
    far the numerics may have each value wrong, from runs at half and a quarter of the step (slower). passed: no check
    failed, none that could be judged was left unjudged (gap), with `bands` none failed in its worst case either, and with
    `numerics` none passes by less than its numerical error (undecided)."""
    cfg = _config(session)
    r = await _call(ctx, "verdicts", ks.verdicts, cfg, bands=bands, path=path, numerics=numerics)
    rows = []
    for i, check in enumerate(r["check"]):
        row = {"check": check, "motor": r["motor"][i], "meaning": ks.label(cfg, f"check-{check}")}
        row.update({c: _plain(r[c][i]) for c in r if c not in ("check", "motor")})
        row["margin_share"] = _margin(r["value"][i], r["limit"][i], r["ok"][i])
        rows.append(row)
    rows.sort(key=lambda x: (x["ok"], x.get("worst_ok", True), x["margin_share"] if x["margin_share"] is not None else 9))
    # A row only a bound brought up (nominal false) is no result of the config as it is.
    nominal = [x for x in rows if x.get("nominal", True)]
    failed = [f"{x['check']}" + (f" ({x['motor']})" if x["motor"] else "") for x in nominal if not x["ok"]]
    undecided = [x["check"] for x in nominal if x["ok"] and x.get("undecided")]
    unjudged = ks.not_judged(cfg, r)
    not_judged = [
        {"check": c, "motor": m, "reason": why, "gap": gap}
        for c, m, why, gap in zip(unjudged["check"], unjudged["motor"], unjudged["reason"], unjudged["gap"])
    ]
    worst_case_failed = [x["check"] for x in rows if x.get("worst_ok") is False]
    out = {
        "passed": not failed
        and not undecided
        and not any(n["gap"] for n in not_judged)
        and not (bands and worst_case_failed),
        "failed": failed,
        "undecided": undecided if numerics else "numerical error not checked: run with numerics",
        "not_judged": not_judged,
        "left_out": ks.left_out(cfg)["text"],
        # As `sim-cli verdicts` names them: a value no tag names is no better than an estimate.
        "on_estimates": sorted(
            {x["check"] for x in nominal if x["source"] in ("not-stated", "estimate", "placeholder")}
        ),
        **_capped(rows, top),
        "notes": "margin_share: share of the limit left (negative: exceeded by). value and limit are in unit. source: "
        "where the limit comes from; a pass on an estimate, a placeholder or a value no tag names (on_estimates) is no "
        "pass on catalogue data. passed is false while a check fails, could be judged and is not (not_judged with gap true: a rating missing, or judged by the stop study alone) or, with bands, fails in "
        "its worst case (worst_case_failed). A life above 1e6 h (note life-above-1e6-h) only says the part does not wear "
        "out on this cycle. "
        + (
            "worst_ok judges each estimate alone at its bounds, one at a time (not the worst corner of all at once). "
            if bands
            else "Without bands: at the nominal values only; run with bands to test the checks in on_estimates. "
        )
        + ESTIMATES,
    }
    if bands:
        out["worst_case_failed"] = worst_case_failed
    return out


ANALYZE_COLUMNS = [
    "motor", "cycle_s", "peak_torque_nm", "rms_torque_nm", "peak_speed_rad_s", "utilisation", "thermal_utilisation",
    "winding_rise_k", "rms_current_a", "energy_in_j", "energy_regenerated_j", "mains_energy_j",
]
PATH_COLUMNS = ["path_error_peak_m", "path_error_rms_m", "tracking_error_peak_m", "dwell_error_peak_m"]


@_tool
async def analyze_cycle(
    session: str, path: str | None = None, extra_columns: list[str] | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """The load per motor over one pass of the cycle (or a `path`): peak and RMS torque, peak speed, utilisation of
    the torque-speed curve, thermal utilisation, winding temperature rise, RMS current, energy in and regenerated.
    `extra_columns` adds any other column of the analysis (their names are listed in the result)."""
    cfg = _config(session)
    r = await _call(ctx, "analyze", ks.analyze, cfg, path=path)
    cols = ANALYZE_COLUMNS + (PATH_COLUMNS if path else []) + list(extra_columns or [])
    return {
        "motors": _rows(r, cols),
        "other_columns": [c for c in r if c not in cols],
        "notes": "utilisation and thermal_utilisation above 1 fail. winding_rise_k is the settled rise. " + ESTIMATES,
    }


@_tool
async def run_path(
    session: str, path: str, time_optimal: bool = False, path_file: str | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """Run a path given inline and give the path error. One piece per line, positions in m per axis, from where the
    machine stands: `line,a,b`; `arc,a,b,ca,cb,cw|ccw` (end, centre); `spline,a,b` (via point); three numbers per
    point on a 3-axis machine. `time_optimal` runs it as fast as the limits judged at a point allow. `path_file`: a
    file name whose ending says what `path` is instead: G-code (.nc), KRL (.src), RAPID (.mod) or the text of a DXF drawing
    (.dxf). The config's program.frame_origin_m and program.frame_turn_rad say where the workpiece lies."""
    cfg = _config(session)
    r = await _call(ctx, "path", ks.analyze, cfg, path=path, path_file=path_file, time_optimal=time_optimal)
    rows = _rows(r, ["motor", "peak_torque_nm", "rms_torque_nm", "peak_speed_rad_s", "utilisation"])
    first = _rows(r, ["cycle_s", *PATH_COLUMNS])[0] if rows else {}
    return {
        "duration_s": first.get("cycle_s"),
        **{k: v for k, v in first.items() if k != "cycle_s"},
        "motors": rows,
        "of_the_program": await _call(ctx, "path notes", ks.path_notes, cfg, path, path_file=path_file),
        "notes": "path_error is the tool's distance from the line its setpoint drew (contour error); tracking_error "
        "is the lag along it. Frame and belt compliance are in; their stiffness values are estimates. " + ESTIMATES,
    }


def _thinned(values: Any, points: int) -> list[Any]:
    """At most `points` of the values, evenly, the first and the last among them."""
    n = len(values)
    return _plain(np.asarray(values)[np.unique(np.linspace(0, n - 1, min(n, points)).astype(int))])


@_tool
async def signals_of_run(
    session: str,
    signals: list[str] | None = None,
    seconds: float = 2.0,
    path: str | None = None,
    move_to: list[float] | None = None,
    samples: int = 50,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """The course of up to 10 `signals` over a run of the cycle (or a `path`, or a move to `move_to`): time, each signal's
    values thinned to `samples` (at most 200), and its least, greatest and RMS value over every millisecond. Without
    `signals`: the names and units of all there are."""
    cfg = _config(session)
    known = ks.signals(cfg)
    if not signals:
        return {"signals": dict(zip(known["id"], known["unit"])), "notes": "Name up to 10 of them in `signals`."}
    _at_most("the count of signals", len(signals), MAX_SIGNALS)
    _at_most("samples", samples, MAX_SAMPLES)
    if not 0 < seconds <= 60:
        raise ToolError("seconds: more than 0 and at most 60")
    if samples < 2:
        raise ToolError("samples: at least 2")
    for name in signals:
        if name not in known["id"]:
            near = difflib.get_close_matches(name, known["id"], n=3)
            raise ToolError(f"no signal {name!r}" + (f"; did you mean {', '.join(near)}?" if near else ""))
    every = max(1, round(0.001 / cfg["sim.dt_s"]))
    r = await _call(
        ctx, "run", ks.run, cfg, cycle=path is None and move_to is None, path=path, move_to=move_to, time=seconds, every=every
    )
    units = dict(zip(known["id"], known["unit"]))
    rms = lambda v: float(np.sqrt(np.mean(np.square(v))))  # noqa: E731
    return {
        "time_s": _thinned(r["time"], samples),
        "signals": {
            n: {"unit": units[n], "min": _plain(r[n].min()), "max": _plain(r[n].max()), "rms": _plain(rms(r[n])),
                "values": _thinned(r[n], samples)}
            for n in signals
        },
        "notes": "values are samples; a peak between two of them shows in min and max only. " + ESTIMATES,
    }


@_tool
async def effect_on_and_off(session: str, effect: str, top: int = 15, ctx: Context | None = None) -> dict[str, Any]:
    """What one physical effect (a name under effects. in the config, e.g. "belt_stretch") does to the cycle: it is run with the
    effect on and off, and each signal's peak and RMS difference given, those with the largest share of the signal's own
    peak first."""
    r = await _call(ctx, "compare", ks.compare, _config(session), effect=effect)
    rows = _rows(r["differences"])
    for row in rows:
        peak = float(np.max(np.abs(r[f"{row['signal']}.on"])))
        row["share_of_peak"] = _plain(row["peak_difference"] / peak) if peak and row["peak_difference"] is not None else None
    rows.sort(key=lambda x: -(x["share_of_peak"] or 0.0))
    return {"effect": effect, **_capped(rows, top), "notes": "Differences are with the effect less without it. " + ESTIMATES}


@_tool
async def parts_list(session: str, prices: str | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """The catalogue parts the session names, with count, maker and mass (of all pieces) and what of each is estimated because
    the maker does not print it; with `prices` (CSV text: a first line `part_number,price`, then one part a line) also what
    they cost. The total has no price while one is missing. Do not invent prices or masses: ask the user."""
    r = await _call(ctx, "parts", ks.parts, _config(session), prices=prices)
    return {
        **_capped(_rows(r), 200), "total": _plain(r["total"]),
        "notes": "Only what [parts] names by article; frames, arms and other made parts are not in it. mass_kg null: the "
        "catalogue has none. " + ESTIMATES,
    }


@_tool
async def workspace_map(
    session: str, z: float | None = None, points: int = 21, ctx: Context | None = None
) -> dict[str, Any]:
    """Where a parallel machine reaches and how well it moves there, on a slice at `z` of its third axis (default: the middle of
    its range) with `points` nodes a side (at most 41): the share of the travel range reached, the worst condition number (1
    moves equally well every way, a high one is near a singularity) and the least acceleration at the motors' peak torque;
    condition and acceleration per node, rows along y, null where it does not reach. Only machines of three axes with
    a condition number."""
    _at_most("points", points, MAX_NODES)
    r = await _call(ctx, "workspace", ks.workspace, _config(session), z=z, points=points)
    # Kept to three digits: the map is for its shape, the figures above it for the numbers.
    grid = lambda k: [[float(f"{v:.3g}") if ok else None for v, ok in zip(a, b)] for a, b in zip(r[k].tolist(), r["goes"])]  # noqa: E731
    return {
        **{k: _plain(r[k]) for k in ("z", "axes", "units", "rated_condition", "reached_share", "worst_condition",
                                     "above_rated_share", "least_acceleration_m_s2", "most_acceleration_m_s2")},
        "x": _plain(r["x"]), "y": _plain(r["y"]), "condition": grid("condition"),
        "acceleration_m_s2": grid("acceleration_m_s2"),
        "notes": "The figures come from the nodes: a finer grid finds a worse place between them. The acceleration holds the "
        "weight and has no belt, gearbox or time limit. " + ESTIMATES,
    }


STANDING = ["cycle_s", "energy_j", "passes", "tightest_check", "tightest_utilisation", "failing"]


@_tool
async def explain_checks(session: str, check: str | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """How each check's value and limit are worked out: the formula, the numbers put in and what each of them is (a config
    key or a figure of the simulated cycle). `check` keeps one (e.g. motor-s1); without it all of them, short."""
    r = await _call(ctx, "explain", ks.explain, _config(session))
    if check is not None and check not in {x["check"] for x in r}:
        raise ToolError(f"no check {check} here; there are: {', '.join(sorted({x['check'] for x in r}))}")
    rows = [
        {"check": x["check"], "motor": x["motor"], "lines": x["lines"] if check else x["lines"][:1],
         "section": f"docs/model-reference.md#{x['section']}"}
        for x in r if check in (None, x["check"])
    ]
    return {**_capped(rows, MAX_ROWS), "notes": ESTIMATES}


@_tool
async def why_this_cycle_time(
    session: str, apply: int | None = None, save_as: str | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """Where the cycle's time goes (speed, acceleration, jerk or torque limit, dwell, gripper, settling) and which single
    change helps most. `apply` (a lever's number, from 1) keeps the config with that change as session `save_as` (without
    it, the session itself)."""
    cfg = _config(session)
    r = await _call(ctx, "why", ks.why, cfg)
    levers = [
        {"lever": i + 1, "what": lv["what"], "path": lv["path"], "from": _plain(lv["from"]), "to": _plain(lv["to"]),
         **{k: _plain(lv[k]) for k in STANDING}}
        for i, lv in enumerate(r["levers"])
    ]
    out: dict[str, Any] = {
        "sentences": r["sentences"], "now": _plain(r["base"]), **_capped(levers, 10),
        "notes": "Each lever is one change alone; two together do not add up. Shares come from the planned motion and the "
        "simulated waits. " + ESTIMATES,
    }
    if apply is not None:
        if not 1 <= apply <= len(r["levers"]):
            raise ToolError(f"apply is {apply}; there are {len(r['levers'])} levers")
        name = save_as or session
        out["saved_as"] = name
        out["session_dropped"] = _store(name, r["levers"][apply - 1]["config"])
    return out


@_tool
async def best_order_and_place(
    session: str, what: str = "place", goal: str = "cycle", save_as: str | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """`what` "order": the cycle's pick and place jobs in the order with the shortest ways between them. "place": where in
    the working range the whole task runs best for `goal` ("cycle", "energy", "reserve"). `save_as` keeps the config with
    it as a session."""
    cfg = _config(session)
    if what == "order":
        r = await _call(ctx, "order", ks.best_order, cfg)
        out: dict[str, Any] = {k: _plain(r[k]) for k in ("order", "ways_before_s", "ways_after_s", "proven")}
        out["notes"] = "order numbers the jobs as they were. Ways come from the planned motion. " + ESTIMATES
    elif what == "place":
        r = await _call(ctx, "place", ks.best_place, cfg, goal=goal)
        rows = _rows(r["places"])
        out = {
            "best": rows[r["best"]], "as_configured": rows[0], "places_tried": len(rows),
            "places_not_reached": sum(1 for x in rows if x["refused"]),
            "notes": "Best of the places tried on a grid; only the most promising were simulated. " + ESTIMATES,
        }
    else:
        raise ToolError(f"what is {what!r}; give order or place")
    if save_as:
        out["saved_as"] = save_as
        out["session_dropped"] = _store(save_as, r["config"])
    return out


@_tool
async def stand_and_profiles(
    session: str,
    table_m: list[float] | None = None,
    profile: str | None = None,
    choose: str | None = None,
    save_as: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """The aluminium or steel stand under the machine: weight, lowest frequencies, stress. `table_m` [length, width, height]
    with a `profile` such as "8 80x80" puts the machine on a table; `save_as` keeps it as a session. `choose` "stand" or
    "beam" tries every catalogue profile there, lightest first."""
    cfg = _config(session)
    if table_m is not None and len(table_m) != 3:
        raise ToolError("table_m is length, width and height in m")
    if choose and not table_m:
        r = await _call(ctx, "profiles", ks.profile_choices, cfg, what=choose)
        return {
            **_capped(_rows(r), 20),
            "notes": "ok judges only the limits [ratings] gives (stand_min_frequency_hz, stand_max_stress_pa, "
            "beam_max_deflection_m, beam_max_stress_pa). " + ESTIMATES,
        }
    r = await _call(ctx, "stand", ks.stand, cfg, table=table_m, profile=profile)
    out: dict[str, Any] = {
        "weight_kg": _plain(r["weight_kg"]), "first_modes_hz": _plain(r["first_modes_hz"]), **_capped(_rows(r["members"]), 20),
        "notes": "Corners count as perfectly stiff unless stand.joint_stiffness_nm_rad says how stiff they are: a real "
        "stand is softer. " + ESTIMATES,
    }
    if choose:
        found = await _call(ctx, "profiles", ks.profile_choices, r["config"], what=choose)
        out["profiles"] = _capped(_rows(found), 20)
    if save_as:
        out["saved_as"] = save_as
        out["session_dropped"] = _store(save_as, r["config"])
    return out


@_tool
async def error_budget(session: str, ctx: Context | None = None) -> dict[str, Any]:
    """What the tool's error is made of at the cycle's worst stop and in the worst moment of a move: each cause's share
    (play, belt, friction, following error, heat ...) in micrometres with its sign, the same worked out without the run
    where possible, and what changing one config value would bring. `geometry_um`, only with a [tolerances] table: what
    manufacturing and assembly leave the tool off by there (95 %), beside the sum."""
    moments = []
    for m in await _call(ctx, "error_budget", ks.error_budget, _config(session)):
        bars = m["bars"]
        rows = [
            {"cause": c, "kind": "random" if bars["random"][i] else "signed", "um": _um(bars["value"][i]),
             "calculated_um": _um(bars["calculated"][i]), "lever": bars["lever"][i][:2],
             "factor": _plain(bars["factor"][i]), "change_um": _um(bars["change"][i])}
            for i, c in enumerate(bars["cause"])
        ]
        moments.append({"moment": m["moment"], "time_s": m["time"], "total_um": _um(m["total"]),
                        "rest_um": _um(m["rest"]), "scatter_um": _um(m["scatter"]), "bars": rows})
        if m["geometry"] is not None:
            moments[-1]["geometry_um"] = _um(m["geometry"])
    return {"moments": moments, "notes": "'rest' is what the causes do to each other; it is not shared out. " + ESTIMATES}


@_tool
async def learn_cycle(
    session: str, source: str = "encoder", gain: float = 0.7, cutoff_hz: float = 100.0, passes: int = 10,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Iterative learning control: a repeated cycle's error corrected pass by pass (at most 30). `source` is what it learns
    from: "encoder" (the motors; does not see the belt stretch), "scale" (a scale on the load) or "tool" (no machine can;
    for comparison). The checks are judged with the correction."""
    _at_most("passes", passes, 30)
    r = await _call(ctx, "learn", ks.learn, _config(session), source=source, gain=gain, cutoff_hz=cutoff_hz, passes=passes)
    p, v = r["passes"], r["verdicts"]
    return {
        "sentences": r["sentences"], "best_pass": r["best"], "floor_um": _um(r["floor"]), "cutoff_hz": r["cutoff_hz"],
        "source_rms_um": [_um(x) for x in p[f"{source}_rms"]], "tool_rms_um": [_um(x) for x in p["tool_rms"]],
        "failed_checks": sorted({c for c, ok in zip(v["check"], v["ok"]) if not ok}), "notes": ESTIMATES,
    }


@_tool
async def linear_model(
    session: str, file_name: str, friction: str = "none", pose: list[float] | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """Writes the machine's mechanics as a linear model (A, B, C, D around a pose at rest) for controller design into the
    server's output folder, .m for MATLAB or .py for Python. `friction`: "none" for a machine that moves, "stuck" for
    micrometres about rest. The control loops are not in it; their gains and cycles are."""
    path = str(_output_file(file_name, (".m", ".py")))
    r = await _call(ctx, "linearise", ks.linearise, _config(session), pose=pose, friction=friction, path=path)
    return {"written": path, "states": r["states"], "inputs": r["inputs"], "outputs": r["outputs"], "pose": r["pose"],
            "notes": "The mechanics alone, linear around rest." }


@_tool
async def export_cad(
    session: str, file_name: str, pose: list[float] | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """Writes the machine as a STEP (.step), GLB (.glb) or 3MF (.3mf) file into the server's output folder, at a pose or at the start:
    boxes and cylinders by name and in place, for planning the room it takes."""
    path = str(_output_file(file_name, (".step", ".stp", ".glb", ".3mf")))
    await _call(ctx, "cad", ks.cad, _config(session), path, pose=pose)
    return {"written": path, "notes": "Envelope bodies, not a manufacturing drawing."}


@_tool
async def export_for(
    session: str, file_name: str, path: str | None = None, path_file: str | None = None, time_optimal: bool = False,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Writes the machine, its cycle or its results for another program into the server's output folder, by the ending:
    .xlsx (load, checks, parts and time series), .xml (MuJoCo model), .urdf, .zip (ROS 2 package), .yaml (ROS 2
    JointTrajectory), .src (KUKA KRL), .mod (ABB RAPID), .nc, .ngc or .gcode. `path`: the text of a path or program in place
    of the cycle, `path_file` its name. What a format cannot hold is refused with the reason."""
    endings = (".xlsx", ".3mf", ".xml", ".urdf", ".zip", ".yaml", ".yml", ".src", ".mod", ".nc", ".ngc", ".gcode")
    out = str(_output_file(file_name, endings))
    await _call(ctx, "export", ks.export, _config(session), out, path=path, path_file=path_file, time_optimal=time_optimal)
    robot = out.lower().endswith((".src", ".mod", ".nc", ".ngc", ".gcode"))
    return {"written": out, "notes": "Test the program at low speed on the real cell before it is used."
            if robot else "The file's own notes say what the format leaves out."}


@_tool
async def tool_capability(session: str, pose: list[float] | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """What the motors can do at the tool in a pose (default the start pose, axis units): the highest speed, acceleration
    and force and the drives' stiffness along x, y and z, and the least and most in any direction. Low along one way means
    a weak direction or a pose near a singularity."""
    r = await _call(ctx, "capability", ks.capability, _config(session), pose=pose)
    sentences = r.pop("sentences")
    return {
        **_capped(_rows(r), 4), "sentences": sentences,
        "notes": "At the motors' peak torque and highest speed, each held load taken off; no belt, gearbox or time limit, so a "
        "bound and not what a cycle reaches. No acceleration or force for a robot on cables. " + ESTIMATES,
    }


@_tool
async def line_of_machines(line_toml: str, size: bool = False, full_s: float | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """Several machines at the same belts: how many parts nobody takes, picks a minute and how busy each machine is, over
    hours of parts at random. `line_toml` is a line file's text, e.g.
    `rule = "first"\n[[belt]]\nname = "in"\nlength_m = 3.0\nspeed_m_s = 0.3\nparts_per_min = 90\narrival = "random"\nmin_spacing_m = 0.08\n[[machine]]\nname = "a"\nmachine = "SESSION"\nbelt = "in"\nat_m = 0.5`;
    `machine` is a session or a machine id, whose config needs a [conveyor]. Also lateral_m, turn_rad, camera_error_m and kinds of the belt, turned and
    places of a machine, [[zone]] (centre_m, size_m, machines). A machine may break down (mtbf_s, mttr_s), place into a
    buffer (`into = "b"`) or take from one (`from = "b"` in place of belt and at_m): [[buffer]] with name, capacity,
    start_parts and at_m = [x, y, z]; the answer then has each machine's share of time under repair, blocked and starved,
    its availability and OEE without rejects. loss and picks_per_min are [mean, low, high] of a 95 % interval. `size` finds how many machines are needed, from
    [size] (machines = [1, 4], spacing_m, speed_m_s, max_loss). `full_s` (at most 30) also simulates every machine in
    full: the clearance between them and the motors' torques."""
    if full_s is not None and full_s > 30:
        raise ToolError("full_s: at most 30")
    # Without a folder the line opens no file: its machines are the sessions, whose files were checked.
    r = await _call(ctx, "line", ks.line, line_toml, configs=dict(_sessions), folder=None, size=size, full_s=full_s)
    return {**_plain(r), "notes": ESTIMATES}


@_tool
async def cell_of_robots(cell_toml: str, time_s: float | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """Several robots in one space: the smallest distance between any two over their cycles, with the bodies and the time, and
    how long each waits for the zones only one may be in at a time. `cell_toml` is a cell file's text, e.g.
    `time_s = 30\nmin_clearance_m = 0.05\n[[robot]]\nname = "left"\nmachine = "SESSION"\nbase_m = [0, 0, 0]\n[[robot]]\nname = "right"\nmachine = "SESSION"\nbase_m = [1.2, 0, 0]\nturn_deg = 180\nstart_s = 0.4\n[[zone]]\nname = "middle"\ncentre_m = [0.6, 0, 0]\nsize_m = [0.3, 1, 1]\nrobots = ["left", "right"]`;
    `machine` is a session or a machine id; its cycle is the one it repeats. A robot needs a stop outside the zones to wait
    at. The distance holds for these cycle and starting times; only a zone keeps two robots apart whatever their timing."""
    if time_s is not None and time_s > 600:
        raise ToolError("time_s: at most 600")
    r = await _call(ctx, "cell", ks.cell, cell_toml, configs=dict(_sessions), folder=None, time_s=time_s)
    return _findings(r)


@_tool
async def check_project(
    project_toml: str,
    offer: str | None = None,
    file_name: str | None = None,
    lang: str = "en",
    ctx: Context | None = None,
) -> dict[str, Any]:
    """A customer's project: every variant held to every requirement, and with `offer` (a variant's name) and `file_name`
    (.html or .pdf) its offer in the server's output folder. `project_toml` is a project file's text, e.g.
    `[project]\nname = "Cell 7"\ncustomer = "..."\n[[requirement]]\nname = "Cycle"\nof = "cycle_time_s"\nmax = 0.8\n[[variant]]\nname = "A"\nmachine = "SESSION"`;
    `machine` is a session or a machine id. `of`: cycle_time_s, energy_j, power_w, path_error_m, tracking_error_m,
    dwell_error_m, parts_mass_kg, price, checks, a check's name ("motor-thermal", alone or with a limit of its own) or a config
    value ("mass.payload_kg"); `min` and/or `max`. [offer]: number, company (lines), valid_until, markup, notes and
    [[offer.position]] (text, count, price). Do not invent prices: one that is missing stays open in the offer."""
    if (offer is None) != (file_name is None):
        raise ToolError("offer and file_name go together")
    path = str(_output_file(file_name, (".html", ".htm", ".pdf"))) if file_name else None
    # Without a folder no file is opened, as for a line.
    r = await _call(
        ctx, "project", ks.project_check, project_toml, configs=dict(_sessions), folder=None, offer=offer, path=path, lang=lang
    )
    return {**_plain(r), **({"written": path} if path else {}), "notes": ESTIMATES}


def _findings(r: dict[str, Any]) -> dict[str, Any]:
    return {"rows": _plain(r["rows"]), "passed": r["passed"], "notes": " ".join([*r["notes"], ESTIMATES])}


@_tool
async def tolerances(
    session: str, poses: int = 20, samples: int = 2000, ctx: Context | None = None
) -> dict[str, Any]:
    """How far the tool stands off by manufacturing and assembly tolerances: mean, 95 % and 99.7 % per pose and over the
    workspace, and which tolerance has the largest share. Settings in [tolerances]: class ("f", "m", "c", "v", ISO 2768-1
    lengths), distribution ("normal", "uniform"), angle_rad, joint_place_m, zero_m, zero_rad, pitch_m_per_m, squareness_rad,
    straightness_m_per_m. What is not set is assumed; the notes name it: tell the user."""
    _at_most("poses", poses, 200)
    _at_most("samples", samples, 20_000)
    r = await _call(ctx, "tolerances", ks.tolerances, _config(session), poses=poses, samples=samples)
    return _findings(r)


@_tool
async def safety_distance(session: str, stops: int = 20, bands: int = 0, ctx: Context | None = None) -> dict[str, Any]:
    """How far a light curtain, scanner, two-hand control or guard has to stand from the machine (ISO 13855), from its own
    longest stop in the cycle, at the worst payload, friction and brakes within their bounds. Set the device with [safety]:
    device ("light-curtain", "scanner", "two-hand", "guard"), edition ("2010", "2024"), detection_capability_m,
    field_height_m, guard_reach_m, curtain_top_m and hazard_height_m (reaching over), the response times and stop_category,
    and distance_m to check a distance as mounted. With `bands` runs each row gets low and high. The notes name every
    setting that was not given: ask the user for those."""
    _at_most("stops", stops, 200)
    _at_most("bands", bands, MAX_BANDS)
    return _findings(await _call(ctx, "safety", ks.safety, _config(session), stops=stops, bands=bands))


@_tool
async def stopping_time(
    session: str, category: int | None = None, stops: int = 20, bands: int = 0, ctx: Context | None = None
) -> dict[str, Any]:
    """Time and way until the machine stands after a stop of `category` 0, 1 or 2 (without it safety.stop_category), as
    configured and at the worst within the bounds: payload from none to full, friction, brake torque and delay. With `bands`
    runs each row gets low and high."""
    _at_most("stops", stops, 200)
    _at_most("bands", bands, MAX_BANDS)
    r = await _call(ctx, "stopping", ks.stopping, _config(session), category=category, stops=stops, bands=bands)
    return _findings(r)


@_tool
async def performance_level(session: str) -> dict[str, Any]:
    """The performance level the risk asks of the stop function and the one its parts reach (ISO 13849-1:2023), levels as
    numbers 1 (a) to 5 (e). Settings: [stop_function] (severity "S1"/"S2", exposure "F1"/"F2", avoidance "P1"/"P2",
    operations_per_hour, hours_per_day, days_per_year) and per part [stop_input], [stop_logic], [stop_output] (category "B",
    "1" to "4", mttfd_years or b10d_cycles, dc_avg, ccf_points, in category 2 test_channel_mttfd_years and tests_per_demand;
    or fault_exclusion; or the maker's pfh_per_h). No safety proof. The notes name
    every setting that was not given: ask the user for those, do not invent them."""
    return _findings(ks.performance_level(_config(session)))


@_tool
async def contact_limits(session: str, bands: int = 0, ctx: Context | None = None) -> dict[str, Any]:
    """How fast the tool may hit each region of a person's body along the cycle (ISO/TS 15066, transient contact), where the
    cycle is faster, and how long it takes held to it (contact_held_time). Settings: [body_contact] (area_m2, 0: the pressure is
    not judged; mass "inertia" or "half" with moving_mass_kg and tool_mass_kg). contact_part_speed judges the links and
    elbows, by the force alone. An estimate that replaces no measurement of force and pressure; say so. Ask the user for the
    contact area, do not invent it."""
    _at_most("bands", bands, MAX_BANDS)
    r = await _call(ctx, "contact_limits", ks.contact_limits, _config(session), bands=bands)
    return _findings(r)


@_tool
async def cables_and_cabinet(session: str, bands: int = 0, ctx: Context | None = None) -> dict[str, Any]:
    """Motor cable cross-sections, lengths and voltage drop, supply current, inrush, breaker, supply cable, short circuit and
    disconnecting time, line harmonics and how warm the cabinet gets, from the cycle's currents. Settings: [wiring]
    (motor_cable_length_m, method, ambient_c, motor_ambient_c, altitude_m, line_voltage_v, phases, line_choke,
    supply_cable_length_m, supply_short_circuit_ka, other_power_w) and [cabinet] (width_m, height_m, depth_m, placement,
    ambient_c, max_inside_c, other_heat_w, resistor_inside). With `bands` runs each row gets low and high. The notes name
    every setting that was not given."""
    _at_most("bands", bands, MAX_BANDS)
    return _findings(await _call(ctx, "electrics", ks.electrics, _config(session), bands=bands))


@_tool
async def supply_networks(session: str, bands: int = 0, ctx: Context | None = None) -> dict[str, Any]:
    """The mains and the 24 V network over time, on the cycle. Mains: the DC links' lowest voltage in the cycle, with all axes
    accelerating at once and through a dip; how long the drives run on without mains; how far the axes travel in an outage and
    how fast they are as the holding brakes close. 24 V: the smallest supply that suffices, per branch the fuse, the cable's
    cross-section and the voltage at its end, how long a short circuit there lasts and what it leaves the controller, and per
    brake its voltage and when it opens. Settings: [mains] (dip_share, dip_s, interruption_s, outage_detection_s, outage_stop,
    undervoltage_share), [supply_24v] (rated_current_a, buffer_s, protection, controller_a, brake_opening_a, ...), [wiring]
    (motor_cable_length_m, line_voltage_v, phases, supply_cable_length_m, supply_short_circuit_ka) and
    ratings.dc_link_undervoltage_v. With `bands` runs each row gets low and high. The notes name every setting that was not
    given."""
    _at_most("bands", bands, MAX_BANDS)
    return _findings(await _call(ctx, "supply_networks", ks.supply_networks, _config(session), bands=bands))


@_tool
async def stability_of_all_loops(session: str, ctx: Context | None = None) -> dict[str, Any]:
    """Whether the machine is stable with all control loops closed, and by how much every loop's gain and phase may change at
    once (disk margin), at each pose of the cycle. One loop at a time can look good where the motors are coupled and the
    machine is not. ratings.min_disk_margin sets the least that passes."""
    return _findings(await _call(ctx, "coupled_margins", ks.coupled_margins, _config(session)))


@_tool
async def strength_of_parts(session: str, ctx: Context | None = None) -> dict[str, Any]:
    """Buckling of struts, fatigue of welds, bolted joints and the stand's members on the cycle's forces, each as the share of
    what the part bears (at most 1). The parts are [[strength.strut]], [[strength.weld]] and [[strength.bolt]] of the config;
    their dimensions are for the user to give, do not invent them."""
    return _findings(await _call(ctx, "strength", ks.strength, _config(session)))


@_tool
async def full_physics(session: str, ctx: Context | None = None) -> dict[str, Any]:
    """Switches on every physical effect the config has values for and compares the cycle with the config as it is: each
    verdict before and after, which change, and what each effect does alone, the strongest first. The notes say which could
    not be switched on and why, and which rest on estimates."""
    return _findings(await _call(ctx, "full_physics", ks.full_physics, _config(session)))


@_tool
async def calibrate_geometry(
    session: str,
    table: str | None = None,
    poses: int = 40,
    known_frame: bool = False,
    save_as: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """The real leg lengths, joint places and motor zeros of a machine from measured tool poses. Without `table`: the CSV
    table of `poses` to measure; with it filled in, the dimensions found with their standard errors. `save_as` keeps the
    config found as a session. Do not invent measured values."""
    _at_most("poses", poses, 500)
    config = _config(session)
    if table is None:
        text = await _call(ctx, "poses", ks.calibration_poses, config, poses=poses)
        return {"table": text, "notes": "The measured columns are for the user to fill in."}
    r = await _call(ctx, "calibrate", ks.calibrate, config, table, known_frame=known_frame)
    out = {"rows": _plain(r["rows"]), "passed": r["passed"], "notes": " ".join(r["notes"])}
    if save_as:
        out["saved_as"] = save_as
        out["session_dropped"] = _store(save_as, r["config"])
    return out


@_tool
async def design_machine(
    task_toml: str,
    machines: list[str] | None = None,
    series: str = "",
    supply: str = "400v",
    thorough: bool = False,
    save_as: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """A machine for a task: sizes, place, pace and motors searched together, three proposals (lightest, fastest, most
    economical). `task_toml` is a task file's text, positions in m, z up, e.g.
    `pick = [-0.15, 0, 0]\nplace = [0.15, 0, 0]\nlift_m = 0.025\ndwell_s = 0.035\npayload_kg = 1.0\nrate_per_min = 90\nmount = "free"`;
    also pick_deg and place_deg (how the part lies about z, turned on the way; needs a machine with a turning axis),
    payload_inertia_kgm2, accuracy_m, life_h, max_power_w, [[job]], [space] and [[forbidden]] (centre_m, size_m), [sizes]. `machines` are
    ids (default: every one that can be sized); a `series` such as "1FK2" makes it faster. `save_as` keeps the proposals as
    sessions NAME-lightest, NAME-fastest and NAME-economical."""
    _check_files(_toml_file_settings(task_toml), "")  # `set` is written into every machine's config, which reads the file
    r = await _call(
        ctx, "design", ks.design, task_toml, machines=machines, series=series, supply=supply, quick=not thorough
    )
    keep = ["machine", "sizes", "origin", "turn_deg", "motor", "gearbox", "drive", "parts", "weight_kg", *STANDING]
    of = lambda p: {k: _plain(p[k]) for k in keep}  # noqa: E731
    out: dict[str, Any] = {
        "proposals": {k: of(p) for k, p in r["proposals"].items()} if r["proposals"] else None,
        "nearest": [of(p) for p in r["near"]],
        "ruled_out": r["ruled_out"], "failed": r["failed"], "sets_weighed": r["sets"], "simulated": r["simulated"],
        "notes": "The best found, not proven to be the best there is. weight_kg is without the frame. " + ESTIMATES,
    }
    if save_as and r["proposals"]:
        out["saved_as"] = [f"{save_as}-{k}" for k in r["proposals"]]
        for k, p in r["proposals"].items():
            _store(f"{save_as}-{k}", p["config"])
    return out


@_tool
async def find_motor(
    session: str,
    top: int = 5,
    series: str = "",
    vendor: str | None = None,
    supply: str | None = None,
    rank_by: str = "cost",
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Catalogue sizing: every catalogue motor (with drive and gearbox) on the session's cycle, the passing ones first,
    cheapest (or `rank_by`, e.g. "energy") first; the top N. `series` (e.g. "1FK2") narrows and speeds it up."""
    cfg = _config(session)
    r = await _call(ctx, "sizing", ks.sizing, cfg, series=series, vendor=vendor, supply=supply, rank_by=rank_by)
    rows = _rows(r, [c for c in r if not c.startswith("u_")])
    passing = sum(1 for x in rows if not x.get("failing"))
    return {
        "candidates_searched": len(rows),
        "candidates_passing": passing,
        **_capped(rows, top),
        "notes": "Ranked by installed weight standing in for price (no prices in the catalogue). failing lists the "
        "checks a candidate fails; estimated the values that are estimates for it. Apply one with set_config_values "
        "on parts.motor (and parts.gearbox, parts.drive). " + ESTIMATES,
    }


@_tool
async def find_part(session: str, kind: str, top: int = 5, ctx: Context | None = None) -> dict[str, Any]:
    """Every catalogue part of a `kind` (coupling, brake, pinion, rack, valve, cup, ejector, bearing, chain, scale,
    cable_chain, buffer, screw_bearing, rope, pulley, safety_device, safety_relay) in place of the
    session's on its cycle, motor and all else as they are;
    the passing ones first, the lightest at the top; the top N."""
    r = await _call(ctx, "search_parts", ks.search_parts, _config(session), kind)
    rows = _rows(r)
    return {
        "candidates_searched": len(rows),
        "candidates_passing": sum(1 for x in rows if x["passes"]),
        **_capped(rows, top),
        "notes": "refused: why the machine does not take the part. estimated: what the maker does not print and the run "
        f"estimates or keeps from the config. Apply one with set_config_values on parts.{kind} (part_number). " + ESTIMATES,
    }


@_tool
async def gear_ratio(
    session: str,
    key: str = "gearbox.ratio",
    low: float | None = None,
    high: float | None = None,
    count: int = 9,
    gearboxes: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Which gear ratio (or pulley radius: `key` "geometry.pulley_radius_m") suits the cycle: `count` values (at most 50) from
    `low` to `high` (default half to twice the config's), each run with its gain retuned; classic: the least torque per
    acceleration. `gearboxes` (a series) also tries the catalogue's around the best, where parts.motor names a motor."""
    _at_most("count", count, 50)
    r = await _call(
        ctx, "transmission", ks.transmission, _config(session), key=key, low=low, high=high, count=count, gearboxes=gearboxes
    )
    single = {k: _plain(r.pop(k)) for k in ("best", "classic", "torque_unit")}
    return {
        **single, **_capped(_rows(r), 100),
        "notes": f"best: the value whose tightest check has the most left. Not applied: set_config_values on {key}. " + ESTIMATES,
    }


@_tool
async def compare_machines(
    task_toml: str,
    machines: list[str],
    series: str = "",
    supply: str | None = None,
    vendor: str | None = None,
    rank_by: str = "cost",
    ctx: Context | None = None,
) -> dict[str, Any]:
    """One task on several machines (sessions or machine ids, at most 10) as they are, the catalogue's motors searched on
    each: whether it can do the task (else why not), its best motor, gearbox and drive, cycle time, energy and the tightest
    check. `task_toml` as for design_machine, which also changes the machines' sizes. A `series` such as "1FK2" is faster."""
    _at_most("the count of machines", len(machines), 10)
    _check_files(_toml_file_settings(task_toml), "")
    r = await _call(
        ctx, "compare_kinematics", ks.compare_kinematics, task_toml, [_config(m) for m in machines], series=series,
        supply=supply, vendor=vendor, rank_by=rank_by,
    )
    rows = [{"session": m, **row} for m, row in zip(machines, _rows(r))]
    return {"rows": rows, "notes": "cost_kg: installed weight, which stands in for price. " + ESTIMATES}


def _toml_value(text: Any) -> Any:
    """A TOML number, bool or string as its value (their TOML and JSON spellings agree; tomllib needs 3.11)."""
    try:
        return json.loads(text)
    except (ValueError, TypeError):
        return text


@_tool
async def optimise_cycle(
    session: str, runs: int = 40, robust: bool = False, ctx: Context | None = None
) -> dict[str, Any]:
    """A shorter cycle that still passes every check (higher limits, blending, shaping, lower lifts): the cycle time
    before and after and the settings changed. `robust` keeps it passing within the error bands (slower). At most 200 `runs`."""
    _at_most("runs", runs, MAX_RUNS)
    cfg = _config(session)
    r = await _call(ctx, "optimise", ks.optimise, cfg, runs=runs, worst=robust)
    out = {k: _plain(v) for k, v in r.items() if k not in ("changes", "pareto", "robust")}
    # The settings come as TOML text ("0.8", "true"): as JSON values, ready for set_config_values.
    out["changes"] = [
        {k: (_toml_value(v) if k in ("before", "after") else v) for k, v in row.items()}
        for row in (_rows(r["changes"]) if r.get("changes") else [])
    ]
    out["robust"] = _plain(r.get("robust"))
    out["notes"] = "Not applied: set_config_values with the 'after' values applies them to a session. " + ESTIMATES
    return out


@_tool
async def loop_margins(
    session: str, bands: bool = False, top: int = MAX_ROWS, ctx: Context | None = None
) -> dict[str, Any]:
    """Per motor the velocity loop's crossover, phase margin, gain margin and peak sensitivity, and whether they pass,
    at the config as it is and at each other pose the cycle stops at; `bands` adds runs at the estimates' bounds. Rows
    that fail (`ok` false) come first, then by the smallest phase margin; a row whose phase margin is not measurable
    (null: no gain crossover) follows the measured ones of its group. `top` rows are given, the rest counted."""
    cfg = _config(session)
    r = await _call(ctx, "margins", ks.margins, cfg, bands=bands)
    rows = _rows(r)
    rows.sort(key=lambda x: (x["ok"], x["phase_margin_deg"] is None, x["phase_margin_deg"] or 0.0))
    return {
        **_capped(rows, top),
        "notes": "Linearised about the operating point; the drive's filters and delays as configured. " + ESTIMATES,
    }


@_tool
async def tune_loops(
    session: str,
    phase_margin_deg: float | None = None,
    gain_margin_db: float | None = None,
    notch: bool = True,
    save_as: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """The largest velocity gain per motor that keeps the phase and gain margin (default 35 degrees and 6 dB) at every pose of
    the cycle, with a notch filter where it brings something (`notch` false: none). settings: what changed, as path=value.
    `save_as` keeps the tuned config as a session."""
    r = await _call(
        ctx, "tune", ks.tune, _config(session), phase_margin_deg=phase_margin_deg, gain_margin_db=gain_margin_db, notch=notch
    )
    notches = _rows(r.pop("notches"))
    out = {
        "motors": _rows({k: v for k, v in r.items() if k not in ("all_met", "settings", "config")}),
        "all_met": r["all_met"], "notches": notches, "settings": r["settings"],
        "notes": "Linearised at the cycle's poses; try it on the real drive with care, from below. " + ESTIMATES,
    }
    if save_as:
        out["saved_as"] = save_as
        out["session_dropped"] = _store(save_as, r["config"])
    return out


@_tool
async def loop_response(
    session: str,
    what: str = "tuning",
    index: int = 0,
    from_hz: float | None = None,
    to_hz: float | None = None,
    points: int = 40,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """How the control answers. `what` "tuning": every axis's rise time, overshoot, settling time and bandwidth. "step": the course
    of axis `index` (from 0) after a setpoint step of 1 mm (or 1 mrad). "bode": its position loop's gain and phase over frequency.
    "sweep": motor `index`'s mechanics, torque to speed, whose peaks are the resonances. `points` at most 200."""
    _at_most("points", points, MAX_SAMPLES)
    cfg = _config(session)
    band = {k: v for k, v in (("from_hz", from_hz), ("to_hz", to_hz)) if v is not None}
    if what == "tuning":
        out: dict[str, Any] = {"rows": _rows(await _call(ctx, what, ks.tuning, cfg))}
    elif what == "step":
        r = await _call(ctx, what, ks.step, cfg, axis_index=index)
        out = {k: _thinned(v, points) if isinstance(v, np.ndarray) else _plain(v) for k, v in r.items()}
    elif what == "bode":
        out = _plain(await _call(ctx, what, ks.bode, cfg, axis_index=index, count=points, **band))
    elif what == "sweep":
        out = _plain(await _call(ctx, what, ks.sweep, cfg, motor=index, count=points, **band))
    else:
        raise ToolError('what: "tuning", "step", "bode" or "sweep"')
    return {"what": what, **out, "notes": "At the start pose. " + ESTIMATES}


@_tool
async def resonances(session: str, axis: int = 0, points: int = 11, ctx: Context | None = None) -> dict[str, Any]:
    """The machine's natural frequencies and dampings over the stroke of `axis` (from 0), the other axes at the start pose, at
    `points` places (at most 101): per place mode1_hz (the lowest), mode1_damping and so on."""
    _at_most("points", points, 101)
    r = await _call(ctx, "modes", ks.modes, _config(session), axis_index=axis, points=points)
    return {"rows": _rows(r), "notes": "They stand and fall with the stiffnesses, which are mostly estimates. " + ESTIMATES}


@_tool
async def drive_parameters(session: str, family: str | None = None, ctx: Context | None = None) -> dict[str, Any]:
    """The drive settings of the session with the SINAMICS parameter that takes each (number, name, value in its unit), for
    commissioning. The family follows from parts.drive; else `family` "s120" or "s210"."""
    r = await _call(ctx, "parameters", ks.parameters, _config(session), family=family)
    return {
        "rows": _rows(r),
        "notes": "An aid for commissioning: check each number against the drive's own firmware version. " + ESTIMATES,
    }


# --- tools: recordings of the real machine ----------------------------------------------------------------------------


def _recording(trace_file: str | None, map_file: str | None, **more: str | None) -> dict[str, Path]:
    named = {"trace_file": trace_file, "map_file": map_file, **more}
    return {k: _input_file(v) for k, v in named.items() if v is not None}


@_tool
async def replay_recording(
    session: str, trace_file: str, map_file: str | None = None, ctx: Context | None = None
) -> dict[str, Any]:
    """How far the model is from the real machine: a drive trace's position setpoints run through the simulator, per motor the
    RMS and peak difference in torque and following error. `trace_file` is a CSV file in the operator's input folder; for a
    vendor's export `map_file` says which column is which."""
    r = await _call(ctx, "replay", ks.replay, _config(session), **_recording(trace_file, map_file))
    return {"rows": _rows({k: v for k, v in r.items() if k != "overlay"}), "notes": ESTIMATES}


@_tool
async def fit_recording(
    session: str,
    trace_file: str | None = None,
    map_file: str | None = None,
    sweep_file: str | None = None,
    sweep_motor: int = 0,
    stiffness: bool = False,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """What a recording of the real machine says the config should be: inertia and friction per axis from a `trace_file`, with
    `stiffness` also the belts' stiffness, the load's resonance from a `sweep_file` (a measured frequency response). Files
    lie in the operator's input folder. Each row with its standard error; errors: the fits that found nothing."""
    files = _recording(trace_file, map_file, sweep_file=sweep_file)
    if not files:
        raise ToolError("give a trace_file or a sweep_file")
    r = await _call(ctx, "fit", ks.fit, _config(session), stiffness=stiffness, sweep_motor=sweep_motor, **files)
    rows = _rows({k: v for k, v in r.items() if k not in ("advice", "errors")})
    return {"rows": rows, "advice": r["advice"], "errors": r["errors"], "notes": "Not applied: set_config_values does. " + ESTIMATES}


@_tool
async def identify_drive_train(
    trace_file: str,
    session: str | None = None,
    map_file: str | None = None,
    motor: int = 0,
    from_hz: float | None = None,
    to_hz: float | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """One motor's inertia, friction and, with `from_hz` and `to_hz`, two-mass resonance from its own recorded trace, without a
    model of the machine; each with its standard error and 95 % interval. The trace is in the simulator's columns of
    `session`'s machine, or `map_file` says which column is which. Files lie in the operator's input folder."""
    if session is None and map_file is None:
        raise ToolError("give the session whose machine the trace belongs to, or a map_file")
    r = await _call(
        ctx, "identify", ks.identify, config=_config(session) if session else None, motor=motor, from_hz=from_hz, to_hz=to_hz,
        **_recording(trace_file, map_file),
    )
    rows = _rows({k: v for k, v in r.items() if k not in ("notes", "errors", "overlay")})
    return {"rows": rows, "errors": r["errors"], "notes": " ".join(r["notes"])}


@_tool
async def measure_machine(
    session: str,
    trace_file: str | None = None,
    check_files: list[str] | None = None,
    map_file: str | None = None,
    runs_into: str | None = None,
    save_as: str | None = None,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """How exact the model of a real machine is. First `runs_into` (a new folder's name in the server's output folder): writes
    the runs to drive on the machine and the instructions. Then with the recordings: masses and friction are matched to
    `trace_file` and the model compared with `check_files` before and after. Recordings lie in the operator's input folder.
    `save_as` keeps the matched config as a session."""
    cfg = _config(session)
    if (runs_into is None) == (trace_file is None):
        raise ToolError("give either runs_into (to write the runs to drive) or trace_file (to evaluate them)")
    if runs_into is not None:
        # Checked as a file of the folder is: no path out of the output folder, and nothing overwritten.
        folder = _output_file(f"{runs_into}/runs.txt", (".txt",)).parent
        if folder == _output_dir() or any(folder.iterdir()):
            raise ToolError(f"runs_into has to be a new folder: {runs_into!r}")
        names = await _call(ctx, "measuring_runs", ks.measuring_runs, cfg, folder)
        return {"written": [str(folder / n) for n in names], "notes": "For the user to drive on the machine; mind its safety."}
    _at_most("the count of check_files", len(check_files or []), 20)
    checks = [_input_file(f) for f in check_files or []]
    r = await _call(ctx, "measure", ks.measure, cfg, checks=checks, **_recording(trace_file, map_file))
    out = _findings(r)
    if save_as:
        out["saved_as"] = save_as
        out["session_dropped"] = _store(save_as, r["config"])
    return out


@_tool
async def positioning_accuracy(
    session: str, points: int = 5, repeats: int = 5, bands: int = 0, ctx: Context | None = None
) -> dict[str, Any]:
    """Static positioning accuracy and repeatability per axis (ISO 230-2: reversal, repeatability, systematic error,
    accuracy) and at the tool (ISO 9283), with their verdicts where the config rates them. At most 20 `points` and
    20 `repeats` (the runs multiply). With `bands` runs over what is uncertain also "findings", each row with low and high."""
    _at_most("bands", bands, MAX_BANDS)
    _at_most("points", points, MAX_POINTS)
    _at_most("repeats", repeats, MAX_REPEATS)
    cfg = _config(session)
    r = await _call(ctx, "accuracy", ks.accuracy, cfg, points=points, repeats=repeats, bands=bands)
    out = {k: _plain(v) for k, v in r.items() if not isinstance(v, (dict, np.ndarray, list))}
    for k in ("summary", "verdicts"):
        if isinstance(r.get(k), dict):
            out[k] = _rows(r[k])
    if "findings" in r:
        out["findings"] = {"rows": _plain(r["findings"]["rows"]), "notes": " ".join(r["findings"]["notes"])}
    out["notes"] = (
        "Lengths in m (angles in rad on a rotary axis). Simulated: backlash, friction, compliance, and thermal growth "
        "and lead error where switched on; encoder "
        "quantisation as configured. Not compared with a measured axis. " + ESTIMATES
    )
    return out


@_tool
async def sensitivity(
    session: str, top: int = 10, method: str = "one-at-a-time", ctx: Context | None = None
) -> dict[str, Any]:
    """Which values move the results most, so you know what to measure first. "one-at-a-time" (every parameter at
    its bounds, or +-20 % where it has none, design values too) or "morris" / "sobol" (all [bounds] at once, ranked per result)."""
    cfg = _config(session)
    if method == "one-at-a-time":
        r = await _call(ctx, "sensitivity", ks.sensitivity, cfg)
    elif method in ("morris", "sobol"):
        r = await _call(ctx, "global sensitivity", ks.global_sensitivity, cfg, method=method)
    else:
        raise ToolError('method: "one-at-a-time", "morris" or "sobol"')
    rows = _rows(r)
    bounded = _bounds(cfg)
    for row in rows:
        row["is_estimate"] = row.get("parameter") in bounded
    return {
        "method": method,
        **_capped(rows, top),
        "notes": "Strongest first. *_low and *_high: the result's relative change (0.2 = +20 %) with the parameter at "
        "its low or high value (one-at-a-time; *_n columns are absolute, in N). Design values (a gear ratio, a "
        "pulley radius) rank too: what to measure first are the top rows with is_estimate true "
        "(docs/measurement-procedure.md). " + ESTIMATES,
    }


@_tool
async def write_report(
    session: str,
    file_name: str,
    bands: bool = False,
    lang: str = "en",
    numerics: bool = False,
    ctx: Context | None = None,
) -> dict[str, Any]:
    """Write the sizing report into the server's output folder: `file_name` ending in .html (or .pdf), e.g.
    "gantry-3kg.html". The result gives the full path to show the user. no_check_failed: no check failed (with `bands`,
    in its worst case either; with `numerics`, which adds the numerical error of every figure and check, none passes by
    less than that either); a check not judged is no failure, so it does not say every check passed: check_sizing's
    not_judged and the report list those."""
    cfg = _config(session)
    p = _output_file(file_name, (".html", ".htm", ".pdf"))
    passed = await _call(ctx, "report", ks.report, cfg, p, bands=bands, lang=lang, numerics=numerics)
    return {"written": str(p), "no_check_failed": passed, "notes": ESTIMATES}


@_tool
async def export_fmu(session: str, file_name: str, fmi: int = 2, ctx: Context | None = None) -> dict[str, Any]:
    """Export the session's machine as an FMI 2.0 or 3.0 Co-Simulation FMU into the server's output folder:
    `file_name` ending in .fmu. The result gives the full path to show the user."""
    cfg = _config(session)
    p = _output_file(file_name, (".fmu",))
    await _call(ctx, "fmu", ks.fmu, cfg, p, binaries=_fmi_binaries(), fmi=fmi)
    return {
        "written": str(p),
        "notes": "Checked with fmpy and OpenModelica/OMSimulator; not with Simulink or Dymola. " + ESTIMATES,
    }


@_tool
async def export_shell(
    session: str, shell_toml: str, file_name: str, fmi: int = 2, ctx: Context | None = None
) -> dict[str, Any]:
    """Writes the machine as an Asset Administration Shell (`file_name` ending in .aasx) into the server's output folder:
    nameplate, technical data, parts and the FMU, after the IDTA's templates. `shell_toml` says who makes it:
    `[shell]\nid = "https://..."\nmanufacturer = ""\nproduct = ""\nversion = ""\narticle_number = ""\norder_code = ""\npostal_code = ""\ncity = ""\ncountry = "DE"`;
    also street, street_number, serial_number, date_of_manufacture, author, licence. Ask the user for these; invent none."""
    cfg = _config(session)
    p = _output_file(file_name, (".aasx",))
    await _call(ctx, "shell", ks.aas, cfg, shell_toml, p, binaries=_fmi_binaries(), fmi=fmi)
    return {"written": str(p), "notes": "The values come from a simulation. " + ESTIMATES}


# --- resources and prompts -------------------------------------------------------------------------------------------


# shortcut: a summary of docs/overview.md's section kept by hand (the wheel cannot carry docs/, and files under
# crates/sim-py may not name machines, which that section does); update it with that section.
LIMITS = """\
# What the simulator can and cannot tell you

Full text: https://sparkz400.github.io/KinematicsSimulation/docs/overview.html#what-it-can-and-cannot-tell-you

It can tell you, for a machine described in a config: peak, RMS and cubic-mean torque, speed, current, winding
temperature rise and energy per motor over a cycle or a path; pass or fail against the ratings in the config (torque-
speed curve, S1, winding temperature, gearbox, belt, DC link and braking resistor, guide and shaft loads, settling, and
the machine's own checks); bearing, guide and gearbox lives from the makers' formulas; how results move with the
uncertain values at their bounds; path error; how fast a path can be run within the limits judged at a point; the
resonances over the working range; which catalogue motor with drive and gearbox is the cheapest that passes (installed
weight stands in for price); a shorter cycle that still passes; what to measure first.

What stands behind the numbers: every component and analysis figure has a test against a hand calculation; some
machines' dynamics were checked against independent implementations (SciPy, MuJoCo, SymPy Lagrangians); catalogue data
against vendor formulas. These show the equations are solved as documented, not that the parameters describe a real
machine.

Limits that matter:
- One machine has been measured, by others: a ball screw bench (ISW Stuttgart). Replayed with fitted friction the motor
  torque is off by 4.6 % of the peak in RMS on the fit recording, 6 to 13 % on the checks; the first mode 137 Hz in the
  model against 123 to 134 Hz measured.
- For every other config friction, damping, guide and frame stiffness, belt pretension, winding resistance and
  inductance, DC link and braking resistor data are estimates. Each config has a [bounds] table with a low and a high
  value for its estimates: judge with bands (check_sizing bands=true). Trends and comparisons are sound; absolute
  numbers are as good as the estimates.
- The belt machines' default configs are made-up placeholder machines, not products; the other machines are sized
  examples whose mechanics are estimates of a typical part of that size. Steppers, induction motors, vacuum cups and
  valves have no catalogue data.
- A servo motor is one equivalent winding (with a d-q model when field weakening is on); no three-phase model, no PWM.
- The time-optimal plan keeps the limits judged at a point of the path, not those over the whole cycle (warming, S1,
  RMS current, lives): a time-optimal cycle can overheat a motor.
- Life figures are the makers' formulas with partly estimated ratings; not validated.
- The FMU was checked with fmpy and OpenModelica/OMSimulator, not in Simulink or Dymola.
- Trace import and fitting were tested on simulated traces and the one bench's recordings; no drive's own export.
"""


@mcp.resource("kinematics-sim://limits", name="model-limits", mime_type="text/markdown")
def model_limits() -> str:
    """What the simulator can and cannot tell you: read it before stating results as facts about a real machine."""
    return LIMITS


@mcp.prompt(name="size_a_motor")
def size_a_motor(machine_description: str) -> str:
    """Size a motor for my machine: from a description to a checked motor choice."""
    return (
        f"Size the motors for this machine: {machine_description}\n\n"
        "1. list_machines, pick the closest machine and describe_machine it. Say which parts of my machine it does "
        "not model.\n"
        "2. create_session from it and set_config_values for what I told you (payload, strokes, cycle, motor...). "
        "Ask me for the values that matter and that I did not give; say which ones you assumed.\n"
        "3. analyze_cycle and check_sizing; if a check fails, find_motor (top 5) and apply the best candidate in a "
        "copy of the session; compare with config_diff.\n"
        "4. check_sizing with bands=true on the choice: report the worst case, not only the nominal one.\n"
        "5. sensitivity: name the two or three values I should measure first.\n"
        "Pass on every result's notes; the numbers are estimates unless the config was measured."
    )


def main() -> None:
    """The console script `kinematics-sim-mcp`: the server on stdio. KINEMATICS_SIM_MCP_CATALOG and
    KINEMATICS_SIM_MCP_CATALOG_EXTRA name folders for
    `ks.use_catalog`: another catalogue, and the company's own parts over it."""
    catalog, extra = os.environ.get("KINEMATICS_SIM_MCP_CATALOG"), os.environ.get("KINEMATICS_SIM_MCP_CATALOG_EXTRA")
    if catalog or extra:
        ks.use_catalog(catalog or None, extra=extra or None)
    mcp.run("stdio")


if __name__ == "__main__":
    main()
