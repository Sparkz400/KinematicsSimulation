"""The MCP server (kinematics_sim.mcp) through the SDK's own client: in process for every tool, and once over stdio."""

import json
import os
import re
import sys
import time
from pathlib import Path

import anyio
import numpy as np
import pytest

mcp_sdk = pytest.importorskip("mcp", reason="the MCP tests need the extra: pip install 'kinematics-sim[mcp]'")

import kinematics_sim as ks  # noqa: E402
import kinematics_sim.mcp as server  # noqa: E402

# The tests name no machine (a rule of the architecture test): the first two of the registry, the two-axis belt
# gantry and the single belt axis.
GANTRY, AXIS = ks.machines()[0]["id"], ks.machines()[1]["id"]
ROOT = Path(__file__).resolve().parents[3]
CORNER = "line,0.5,0.35\narc,0.6,0.25,0.5,0.25,cw\nline,0.6,0.05"


def calls(*steps):
    """Each (tool, arguments) through one client session; the results as (is_error, JSON or the error text)."""

    async def go():
        out = []
        async with mcp_sdk.Client(server.mcp) as client:
            for name, args in steps:
                r = await client.call_tool(name, args)
                out.append((r.is_error, r.content[0].text if r.is_error else r.structured_content))
        return out

    return anyio.run(go)


def call(tool, **args):
    error, result = calls((tool, args))[0]
    assert not error, result
    return result


@pytest.fixture(autouse=True)
def no_sessions():
    server._sessions.clear()


def test_the_tools_are_listed_with_descriptions():
    async def go():
        async with mcp_sdk.Client(server.mcp) as client:
            return await client.list_tools()

    tools = {t.name: t.description for t in anyio.run(go).tools}
    assert set(tools) == {
        "list_machines", "describe_machine", "create_session", "list_sessions", "get_config", "set_config_values",
        "config_diff", "check_sizing", "analyze_cycle", "run_path", "find_motor", "find_part", "optimise_cycle", "loop_margins",
        "positioning_accuracy", "sensitivity", "write_report", "export_fmu", "list_faults", "inject_fault", "clear_faults",
        "explain_checks", "why_this_cycle_time", "best_order_and_place", "design_machine", "line_of_machines", "cell_of_robots", "check_project", "export_cad", "export_for", "linear_model", "error_budget", "learn_cycle", "export_shell",
        "tolerances", "safety_distance", "stopping_time", "performance_level", "contact_limits", "cables_and_cabinet", "supply_networks", "made_with", "stability_of_all_loops", "strength_of_parts", "full_physics", "calibrate_geometry",
        "tool_capability", "stand_and_profiles",
        "run_with_faults", "diagnose_faults", "signals_of_run", "effect_on_and_off", "parts_list", "workspace_map",
        "gear_ratio", "compare_machines", "tune_loops", "loop_response", "resonances", "drive_parameters",
        "replay_recording", "fit_recording", "identify_drive_train", "measure_machine",
    }
    assert all(len(d) > 40 for d in tools.values())


def test_sessions_config_and_a_misspelt_key():
    toml = ks.Config(GANTRY).to_toml().replace("payload_kg = 2.0", "payload_kg = 2.5")
    (create, set_ok, misspelt, wrong_type, diff, read, toml_made, copied, listed, diff_between, unknown) = calls(
        ("create_session", {"name": "base", "machine": GANTRY}),
        ("set_config_values", {"session": "base", "values": {"mass.payload_kg": 3.5}}),
        ("set_config_values", {"session": "base", "values": {"mass.paylod_kg": 4.0, "mass.carriage_kg": 9.0}}),
        ("set_config_values", {"session": "base", "values": {"sim.dt_s": "fast"}}),
        ("config_diff", {"session": "base"}),
        ("get_config", {"session": "base", "keys": ["mass.payload_kg", "mass.carriage_kg"], "prefix": "mass."}),
        ("create_session", {"name": "from-toml", "machine": GANTRY, "toml": toml}),
        ("create_session", {"name": "copy", "copy_of": "base"}),
        ("list_sessions", {}),
        ("config_diff", {"session": "from-toml", "against": "base"}),
        ("get_config", {"session": "no-such-session", "prefix": "mass."}),
    )
    assert not create[0] and create[1]["machine"] == GANTRY
    assert not set_ok[0] and set_ok[1].pop("made_with")
    assert set_ok[1] == {"session": "base", "set": {"mass.payload_kg": 3.5}}
    # A misspelt key: refused by name with the key meant, and all or nothing (the carriage mass stays).
    assert misspelt[0]
    assert "mass.paylod_kg" in misspelt[1] and "did you mean mass.payload_kg" in misspelt[1]
    assert "nothing was changed" in misspelt[1]
    assert wrong_type[0] and "sim.dt_s" in wrong_type[1] and "a float" in wrong_type[1]
    assert diff[1]["differences"] == {"mass.payload_kg": {"base": 2.0, "now": 3.5}}
    assert read[1]["values"]["mass.payload_kg"] == 3.5 and read[1]["values"]["mass.carriage_kg"] == 4.0
    assert not toml_made[0] and not copied[0]
    assert {s["session"]: s["values_changed"] for s in listed[1]["sessions"]} == {"base": 1, "from-toml": 1, "copy": 1}
    assert diff_between[1]["differences"] == {"mass.payload_kg": {"base": 3.5, "now": 2.5}}
    assert unknown[0] and "no session or machine named 'no-such-session'" in unknown[1]
    # The whole config as TOML reads back as the same config.
    text = call("get_config", session=GANTRY, as_toml=True)["toml"]
    assert ks.Config(GANTRY, text=text).leaves() == ks.Config(GANTRY).leaves()


def test_the_users_own_machine_file_by_path_and_as_text(tmp_path, monkeypatch):
    """A shipped machine file from the input folder (the working directory where none is set) and as text: the same machine
    as `Config(machine_file=...)`, with `toml` as its config. An error in it names its line; nothing outside is read."""
    shipped = ROOT / "machines" / "h-bot.toml"
    text = shipped.read_text(encoding="utf-8")
    inside, outside = tmp_path / "in", tmp_path / "out"
    (inside / "mine").mkdir(parents=True)
    outside.mkdir()
    (inside / "mine" / "portal.toml").write_text(text, encoding="utf-8")
    (outside / "portal.toml").write_text(text, encoding="utf-8")
    (inside / "notes.txt").write_text(text, encoding="utf-8")
    # A key misspelt: the line that reads it is named, by path and as text.
    lines = text.splitlines()
    at = next(i for i, line in enumerate(lines) if line.startswith("payload_kg"))
    wrong = "\n".join([*lines[:at], lines[at].replace("payload_kg", "paylod_kg", 1), *lines[at + 1:]])
    reads = 1 + next(i for i, line in enumerate(lines) if '"mass.payload_kg"' in line)
    (inside / "wrong.toml").write_text(wrong, encoding="utf-8")
    leak = {"machine": {"id": "x"}, "arm": {"urdf_file": str(outside / "secret.urdf")}}
    (inside / "leak.json").write_text(json.dumps(leak), encoding="utf-8")

    monkeypatch.delenv("KINEMATICS_SIM_MCP_IN_DIR", raising=False)
    monkeypatch.chdir(inside)  # the default folder
    want = ks.Config(machine_file=shipped).leaves()
    call("create_session", name="path", machine_file="mine/portal.toml")
    monkeypatch.chdir(outside)
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(inside))
    call("create_session", name="folder", machine_file="mine/portal.toml")
    call("create_session", name="text", machine_toml=text)
    for session in ("path", "folder", "text"):
        assert server._sessions[session].leaves() == want
    assert call("analyze_cycle", session="text")["motors"]
    assert call("create_session", name="copy", copy_of="text")["machine"] == ks.Config(machine_file=shipped).machine

    for args in ({"machine_file": "wrong.toml"}, {"machine_toml": wrong}):
        error, said = calls(("create_session", {"name": "bad", **args}))[0]
        assert error and f"toml:{reads}:" in said and "mass.payload_kg" in said, said
    for name in ("../out/portal.toml", str(outside / "portal.toml"), "portal.toml", "notes.txt", ""):
        error, said = calls(("create_session", {"name": "bad", "machine_file": name}))[0]
        assert error and "a machine file has to be a .toml, .json, .urdf file" in said, said
    named = f'[arm]\nurdf_file = {json.dumps(str(outside / "secret.urdf"))}\n'
    for args in ({"machine_file": "leak.json"}, {"machine_toml": named}):
        assert calls(("create_session", {"name": "bad", **args}))[0] == (True, f"Error executing tool create_session: {server.FILE_REFUSED}")
    error, said = calls(("create_session", {"name": "bad", "machine": GANTRY, "machine_toml": text}))[0]
    assert error and "give one of" in said
    assert "bad" not in server._sessions
    assert (inside / "mine" / "portal.toml").read_text(encoding="utf-8") == text


def test_a_config_the_simulator_refuses_leaves_the_session_as_it_was():
    """Values of the right type the machine cannot have, a part there is not, and a table put in the place of a whole one."""
    call("create_session", name="s", machine=AXIS)
    before = call("get_config", session="s", as_toml=True)["toml"]
    for values, named in [
        ({"mass.payload_kg": -1.0}, "mass.payload_kg"),
        ({"parts.motor": "no-such-motor"}, "no-such-motor"),
        ({"mass": {"payload_kg": 2.0}}, "mass."),
    ]:
        (error, text), = calls(("set_config_values", {"session": "s", "values": values}))
        assert error and "nothing was changed" in text and named in text, text
        assert call("get_config", session="s", as_toml=True)["toml"] == before
    refused = before.replace("payload_kg = ", "payload_kg = -", 1)
    (error, text), = calls(("create_session", {"name": "t", "machine": AXIS, "toml": refused}))
    assert error and "mass.payload_kg" in text


@pytest.mark.parametrize("machine", [pytest.param(GANTRY, marks=pytest.mark.slow), AXIS])
def test_describe_check_analyze_margins_accuracy(machine):
    cfg = ks.Config(machine)
    about = call("describe_machine", session=machine)
    signals = ks.signals(cfg)["id"]
    assert [m["id"] for m in about["motors"]] and all(f"motor.{m['id']}.torque" in signals for m in about["motors"])
    assert about["axes"] and all(f"axis.{a['id']}.position" in signals for a in about["axes"])
    assert about["settings"]["mass.payload_kg"]["value"] == cfg["mass.payload_kg"]
    # Every estimate with bounds is listed with its value and its [low, high].
    bounds = {f"{table}.{key}": v for table, keys in cfg["bounds"].items() for key, v in keys.items()}
    assert bounds and set(about["estimates_with_bounds"]) == set(bounds)
    for key, e in about["estimates_with_bounds"].items():
        assert e["low_high"] == pytest.approx(bounds[key], rel=1e-3) and e["value"] == pytest.approx(cfg[key], rel=1e-3)
    assert "estimates" in about["notes"]

    # The verdicts as ks.verdicts gives them, tightest first, with a meaning and a margin.
    sizing = call("check_sizing", session=machine, top=500)
    v = ks.verdicts(cfg)
    # A check that could be judged and is not is no pass: "passed" said true with such checks before 14 December 2026.
    # One the machine has nothing to judge for (gap false: no two own parts, no axis of the kind) is listed only.
    unjudged = ks.not_judged(cfg, v)
    assert sizing["row_count"] == len(v["check"])
    assert sizing["passed"] == (bool(np.all(v["ok"])) and not any(unjudged["gap"]))
    assert [n["gap"] for n in sizing["not_judged"]] == list(unjudged["gap"])
    rows = sizing["rows"]
    assert all(r["meaning"] and not r["meaning"].startswith("check-") for r in rows)
    margins = [r["margin_share"] for r in rows if r["ok"] and r["margin_share"] is not None]
    assert margins == sorted(margins)
    # Each row says where its limit comes from; what was not judged is listed, not counted as a pass.
    sources = ("catalogue", "cad", "derived", "fixed", "chosen", "set", "not-stated", "estimate", "placeholder")
    assert all(r["source"] in sources for r in rows)
    assert [n["check"] for n in sizing["not_judged"]] == list(unjudged["check"])
    for r in rows:
        if r["margin_share"] is not None and r["limit"]:
            # The share of the limit left: |limit - value| / |limit|, to the 4 digits given.
            assert abs(r["margin_share"]) == pytest.approx(abs(r["limit"] - r["value"]) / abs(r["limit"]), rel=2e-3)
    # A pass by less than what the numerics may have wrong is none; without `numerics` the answer says nobody looked.
    assert "not checked" in sizing["undecided"]
    studied = call("check_sizing", session=machine, top=500, numerics=True)
    assert studied["undecided"] == [] and studied["passed"] == sizing["passed"]
    assert all(r["numerical_error"] >= 0 for r in studied["rows"])
    top = call("check_sizing", session=machine, top=3)
    assert len(top["rows"]) == 3 and top["rows_left_out"] == sizing["row_count"] - 3

    load = call("analyze_cycle", session=machine)
    a = ks.analyze(cfg)
    assert [m["motor"] for m in load["motors"]] == list(a["motor"])
    for m, peak, rms in zip(load["motors"], a["peak_torque_nm"], a["rms_torque_nm"]):
        assert m["peak_torque_nm"] == pytest.approx(peak, rel=1e-3) and m["rms_torque_nm"] == pytest.approx(rms, rel=1e-3)
        assert {"winding_rise_k", "energy_in_j", "peak_speed_rad_s", "thermal_utilisation"} <= set(m)

    loop = call("loop_margins", session=machine)
    # One row per motor at each run: the config as it is ("") and each other pose the cycle stops at.
    runs: dict[str, list[str]] = {}
    for r in loop["rows"]:
        runs.setdefault(r["run"], []).append(r["motor"])
    motors = sorted(m["id"] for m in about["motors"])
    assert "" in runs and all(sorted(m) == motors for m in runs.values())
    assert loop["row_count"] == len(runs) * len(motors) and all("phase_margin_deg" in r for r in loop["rows"])

    acc = call("positioning_accuracy", session=machine, points=3, repeats=2)
    assert [s["axis"] for s in acc["summary"]] == [x["id"] for x in about["axes"]]
    assert acc["tool_accuracy"] > 0


def test_a_fault_is_listed_injected_run_and_cleared_and_a_refusal_is_in_words():
    listed = call("list_faults", session=AXIS)
    rows = {(r["part"], r["kind"]): r for r in listed["rows"]}
    cooling = rows[("cooling", "fouling")]
    assert cooling["ok"] is False and "part_heating" in cooling["reason"]
    call("create_session", name="f", machine=AXIS)
    (error, text), = calls(("inject_fault", {"session": "f", "part": "cooling", "kind": "fouling"}))
    assert error and "nothing was changed" in text
    assert "fault" not in server._sessions["f"].leaves() or not server._sessions["f"]["fault"]  # the refusal changed nothing
    ok = next(r for r in listed["rows"] if r["ok"] and r["part"].startswith("motor."))
    out = call("inject_fault", session="f", part=ok["part"], kind=ok["kind"], severity=0.5, start_s=0.1)
    assert out["faults"][-1]["part"] == ok["part"] and out["faults"][-1]["severity"] == 0.5
    ran = call("run_with_faults", session="f", seconds=0.3)
    line = ran["faults"][0]
    assert ran["run_s"] == 0.3 and line["part"] == ok["part"] and line["begun"] is True
    assert line["severity"] == pytest.approx(0.5)
    assert call("clear_faults", session="f")["faults"] == []
    assert ks.fault_run(ks.Config(AXIS), time=0.1)["part"] == []


def test_run_path_gives_the_path_error_and_a_refusal_in_words():
    out = call("run_path", session=GANTRY, path=CORNER)
    a = ks.analyze(ks.Config(GANTRY), path=CORNER)
    assert out["path_error_peak_m"] == pytest.approx(a["path_error_peak_m"][0], rel=1e-3)
    assert out["duration_s"] == pytest.approx(a["cycle_s"][0], rel=1e-3)
    (error, text), = calls(("run_path", {"session": GANTRY, "path": "line,9,9"}))
    assert error and "travel range" in text


def test_find_part_names_a_brake_the_session_takes():
    found = call("find_part", session=AXIS, kind="brake", top=3)
    assert found["candidates_searched"] == 22 and len(found["rows"]) == 3
    (error, text), = calls(("find_part", {"session": AXIS, "kind": "wheel"}))
    assert error and "wheel" in text


@pytest.mark.slow
def test_sizing_search_optimiser_and_sensitivity_on_the_axis():
    found = call("find_motor", session=AXIS, series="1FK2", top=2)
    s = ks.sizing(ks.Config(AXIS), series="1FK2")
    assert found["candidates_searched"] == len(s["motor"]) and found["rows_left_out"] == len(s["motor"]) - 2
    assert [r["motor"] for r in found["rows"]] == list(s["motor"][:2])

    opt = call("optimise_cycle", session=AXIS, runs=4)
    before, after = opt["cycle_s"]
    assert after < before
    # The changes come as values that set_config_values takes as they are.
    call("create_session", name="fast", machine=AXIS)
    call("set_config_values", session="fast", values={c["setting"]: c["after"] for c in opt["changes"]})

    sens = call("sensitivity", session=AXIS, top=3)
    assert len(sens["rows"]) == 3 and sens["row_count"] > 3 and "parameter" in sens["rows"][0]
    bounded = {f"{t}.{k}" for t, keys in ks.Config(AXIS)["bounds"].items() for k in keys}
    assert all(r["is_estimate"] == (r["parameter"] in bounded) for r in sens["rows"])
    (error, text), = calls(("sensitivity", {"session": AXIS, "method": "guess"}))
    assert error and "morris" in text


def test_report_and_fmu_only_inside_the_output_folder(tmp_path, monkeypatch):
    out_dir = tmp_path / "out"
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OUT_DIR", str(out_dir))
    monkeypatch.delenv("KINEMATICS_SIM_MCP_OVERWRITE", raising=False)
    out = call("write_report", session=AXIS, file_name="axis.html")
    assert Path(out["written"]) == (out_dir / "axis.html").resolve() and Path(out["written"]).stat().st_size > 1000
    assert "every_check_passed" not in out and isinstance(out["no_check_failed"], bool)
    assert call("write_report", session=AXIS, file_name="variants/axis.html")["written"].endswith("axis.html")
    refused = calls(
        ("write_report", {"session": AXIS, "file_name": "../escape.html"}),
        ("write_report", {"session": AXIS, "file_name": "variants/../../escape.html"}),
        ("write_report", {"session": AXIS, "file_name": str(tmp_path / "absolute.html")}),
        ("write_report", {"session": AXIS, "file_name": "axis.txt:hidden.html"}),
        ("write_report", {"session": AXIS, "file_name": "axis.exe"}),
        ("write_report", {"session": AXIS, "file_name": "axis.html"}),
        ("export_fmu", {"session": AXIS, "file_name": "axis.html"}),
    )
    assert all(error for error, _ in refused), refused
    assert all("output folder" in t for _, t in refused[:4])
    assert "must end in .html" in refused[4][1] and "exists" in refused[5][1] and "must end in .fmu" in refused[6][1]
    assert not (tmp_path / "escape.html").exists() and not (tmp_path / "absolute.html").exists()
    # The operator may allow overwriting.
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OVERWRITE", "1")
    call("write_report", session=AXIS, file_name="axis.html")
    # A link inside the folder that points out of it is refused (where this system lets a test make one).
    outside = tmp_path / "elsewhere"
    outside.mkdir()
    try:
        os.symlink(outside, out_dir / "link", target_is_directory=True)
    except OSError:
        pass
    else:
        (error, text), = calls(("write_report", {"session": AXIS, "file_name": "link/x.html"}))
        assert error and "outside the output folder" in text and not list(outside.iterdir())
    # Without the variable: kinematics-sim-output in the working directory.
    monkeypatch.delenv("KINEMATICS_SIM_MCP_OUT_DIR")
    monkeypatch.chdir(tmp_path)
    assert Path(call("write_report", session=AXIS, file_name="d.html")["written"]).parent.name == "kinematics-sim-output"

    # The FMU's binaries come from the operator, not from the call.
    monkeypatch.setenv("PATH", "")
    monkeypatch.delenv("KINEMATICS_SIM_FMI_BINARIES", raising=False)
    (error, text), = calls(("export_fmu", {"session": AXIS, "file_name": "axis.fmu"}))
    assert error and "KINEMATICS_SIM_FMI_BINARIES" in text
    name = "sim_fmi.dll" if os.name == "nt" else "libsim_fmi.dylib" if sys.platform == "darwin" else "libsim_fmi.so"
    binary = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release" / name
    if not binary.exists():
        pytest.skip("build the FMU binary first: cargo build -p sim-fmi --release")
    monkeypatch.setenv("KINEMATICS_SIM_FMI_BINARIES", str(binary))
    out = call("export_fmu", session=AXIS, file_name="axis.fmu")
    assert Path(out["written"]).stat().st_size > 1000


def test_a_call_past_the_timeout_is_given_up(monkeypatch):
    monkeypatch.setattr(server, "TIMEOUT_S", 0.2)
    start = time.monotonic()
    with pytest.raises(server.ToolError, match="did not finish within"):
        anyio.run(server._call, None, "sleep", time.sleep, 2.0)
    assert time.monotonic() - start < 1.5


def test_resource_and_prompt():
    async def go():
        async with mcp_sdk.Client(server.mcp) as client:
            res = await client.read_resource("kinematics-sim://limits")
            prompt = await client.get_prompt("size_a_motor", {"machine_description": "a 2 kg pick and place"})
            return res, prompt

    res, prompt = anyio.run(go)
    assert "estimates" in res.contents[0].text and "[bounds]" in res.contents[0].text
    assert "2 kg pick and place" in prompt.messages[0].content.text and "check_sizing" in prompt.messages[0].content.text


def test_every_result_says_what_it_was_made_with():
    session = call("create_session", name="made", machine=AXIS)["session"]
    listed, made = call("list_machines")["made_with"], call("made_with", session=session)["made_with"]
    checked = call("check_sizing", session=session)["made_with"]
    assert listed["version"] == ks.__version__ and "config_sha256" not in listed
    assert checked["config_sha256"] == made["config_sha256"] and checked["assumed_values"] == len(made["assumed"]) > 0


def test_all_loops_together_over_mcp():
    session = call("create_session", name="made", machine=AXIS)["session"]
    r = call("stability_of_all_loops", session=session)
    assert {"mimo_disk_margin", "mimo_stable"} <= {row["quantity"] for row in r["rows"]} and r["passed"] in (True, False)
    error, said = calls(("create_session", {"machine": AXIS, "name": "b"}), ("strength_of_parts", {"session": "b"}))[1]
    assert error and "strength" in said


def test_over_stdio_as_a_client_starts_it():
    params = mcp_sdk.StdioServerParameters(command=sys.executable, args=["-m", "kinematics_sim.mcp"])

    async def go():
        async with mcp_sdk.Client(params) as client:
            tools = await client.list_tools()
            r = await client.call_tool("list_machines", {})
            return tools, r

    tools, r = anyio.run(go)
    assert {t.name for t in tools.tools} == {t.name for t in anyio.run(server.mcp.list_tools)}
    assert [m["id"] for m in r.structured_content["machines"]] == [m["id"] for m in ks.machines()]
    json.dumps(r.structured_content)


# --- file settings: read only inside the operator's input folder ------------------------------------------------------


def _machine_with(key):
    """A machine whose default config has `key` (no machine is named in the tests)."""
    return next(m["id"] for m in ks.machines() if key in ks.Config(m["id"]).leaves())


def _toml_with(machine, key, value):
    """The default config of `machine` as TOML with the file setting `key` set to `value`."""
    leaf = key.split(".")[1]
    line = f"{leaf} = {json.dumps(value)}"  # a function as the replacement: a string's backslashes would be escapes
    return re.sub(rf"^{leaf} = .*$", lambda _: line, ks.Config(machine).to_toml(), flags=re.M)


def _refusals(*steps):
    """The error text of steps that must all be refused with one and the same text."""
    out = calls(*steps)
    assert all(error for error, _ in out), out
    texts = {text.split(": ", 1)[1] for _, text in out}  # without the "Error executing tool <name>" lead
    assert len(texts) == 1, out
    return texts.pop()


def test_file_settings_are_refused_outside_the_input_folder(tmp_path, monkeypatch):
    # Shows: a model cannot make the core open a path of its choosing (urdf_file, table_file), nor tell whether it
    # exists: the same fixed text for a file that exists, one that does not and one reached by `..`, on both entry
    # points (also as a table); built-in and empty values and a file inside the folder work.
    arm, cam = _machine_with("arm.urdf_file"), _machine_with("cam.table_file")
    inside = tmp_path / "in"
    inside.mkdir()
    # A machine crate's own URDF, found without naming the machine (architecture.rs forbids that outside its crate).
    (inside / "arm.urdf").write_text(next(ROOT.glob("crates/machine-*/urdf/six-axis.urdf")).read_text())
    (inside / "cam.csv").write_text((ROOT / "examples/press-cam.csv").read_text())
    (tmp_path / "secret.csv").write_text("a,b\n")
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(inside))
    paths = [str(tmp_path / "secret.csv"), str(tmp_path / "missing.csv"), str(inside / ".." / "secret.csv"),
             str(inside / ".." / "missing.csv"), "no/such/file"]

    for machine, key in ((arm, "arm.urdf_file"), (cam, "cam.table_file")):
        section, leaf = key.split(".")
        call("create_session", name="s", machine=machine)
        before = server._sessions["s"][key]
        steps = [("create_session", {"name": "t", "machine": machine, "toml": _toml_with(machine, key, p)}) for p in paths]
        steps += [("set_config_values", {"session": "s", "values": {key: p}}) for p in paths]
        # Also in lists of any depth, which the core reads too (`made_with` hashed what they named).
        for value in ([paths[0]], [["", [paths[1]]]], [{leaf: [paths[0]]}]):
            steps += [("set_config_values", {"session": "s", "values": {v: w}}) for v, w in
                      ((key, value), (section, {leaf: value}))]
            line = f"{leaf} = {json.dumps(value).replace(': ', ' = ')}"
            text = re.sub(rf"^{leaf} = .*$", lambda _, line=line: line, ks.Config(machine).to_toml(), flags=re.M)
            steps += [("create_session", {"name": "t", "machine": machine, "toml": text})]
        steps += [("set_config_values", {"session": "s", "values": {section: {leaf: paths[0]}}})]
        text = _refusals(*steps)
        assert "KINEMATICS_SIM_MCP_IN_DIR" in text and not any(p in text for p in paths)
        assert server._sessions["s"][key] == before and "t" not in server._sessions  # nothing was changed or made

    # Text that cannot be read is refused before a config is made of it: no session, and the path is not in the answer.
    unread = _toml_with(arm, "arm.urdf_file", paths[0]) + "\nbroken = [1, 2\n"
    text = _refusals(("create_session", {"name": "u", "machine": arm, "toml": unread}))
    assert "the TOML text could not be read" in text and paths[0] not in text and "u" not in server._sessions

    # Allowed: the built-in name and the empty value (the defaults), and a file inside the folder, on both paths.
    for machine, key, name in ((arm, "arm.urdf_file", "arm.urdf"), (cam, "cam.table_file", "cam.csv")):
        call("create_session", name="d", machine=machine, toml=ks.Config(machine).to_toml())
        call("set_config_values", session="d", values={key: str(inside / name)})
        call("create_session", name="e", machine=machine, toml=_toml_with(machine, key, str(inside / name)))
        assert server._sessions["e"][key] == str(inside / name)

    # Without the variable nothing but the defaults is allowed.
    monkeypatch.delenv("KINEMATICS_SIM_MCP_IN_DIR")
    _refusals(("set_config_values", {"session": "d", "values": {"cam.table_file": str(inside / "cam.csv")}}))


@pytest.mark.skipif(os.name != "nt", reason="only Windows signs in to a share")
def test_a_share_is_refused_without_asking_it(tmp_path, monkeypatch):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(tmp_path))
    real, asked = Path.resolve, []
    monkeypatch.setattr(Path, "resolve", lambda p, *a: asked.append(str(p)) or real(p, *a) if "host" not in str(p)
                        else pytest.fail("the share was asked"))
    for name in (r"\\host.invalid\share\x", "//host.invalid/share/x", r"\\?\UNC\host.invalid\share\x"):
        assert not server._file_allowed(name)
    assert asked


def test_no_config_with_a_file_outside_the_folder_becomes_a_session(tmp_path, monkeypatch):
    # Shows: the last check asks the core itself which files the finished config names, whatever way it came about.
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(tmp_path / "in"))
    (tmp_path / "cam.csv").write_text((ROOT / "examples/press-cam.csv").read_text())
    cfg = ks.Config(_machine_with("cam.table_file"))
    cfg["cam.table_file"] = str(tmp_path / "cam.csv")
    assert cfg.named_files() == [("cam.table_file", str(tmp_path / "cam.csv"))]
    with pytest.raises(server.ToolError):
        server._store("x", cfg)
    assert "x" not in server._sessions


def test_a_link_out_of_the_input_folder_is_refused(tmp_path, monkeypatch):
    # Shows: the path is compared after resolving it, so a symlink inside the folder to a file outside is refused.
    inside = tmp_path / "in"
    inside.mkdir()
    (tmp_path / "out.csv").write_text("a,b\n")
    try:
        (inside / "link.csv").symlink_to(tmp_path / "out.csv")
    except OSError:
        pytest.skip("no symlinks here")
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(inside))
    call("create_session", name="c", machine=_machine_with("cam.table_file"))
    _refusals(("set_config_values", {"session": "c", "values": {"cam.table_file": str(inside / "link.csv")}}))


def test_a_file_over_the_size_limit_is_refused(tmp_path, monkeypatch):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(tmp_path))
    monkeypatch.setattr(server, "MAX_INPUT_BYTES", 3)
    (tmp_path / "big.csv").write_text("a,b\n1,2\n")
    call("create_session", name="c", machine=_machine_with("cam.table_file"))
    _refusals(("set_config_values", {"session": "c", "values": {"cam.table_file": str(tmp_path / "big.csv")}}))


def test_a_refused_file_is_never_assigned(tmp_path, monkeypatch):
    # Shows: assigning a *_file value reads the file in the core, so every one (also inside a table) is checked
    # before the first assignment: a stand-in config records each assignment and must see none.
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(tmp_path / "in"))
    machine = _machine_with("cam.table_file")
    call("create_session", name="c", machine=machine)
    real = server._sessions["c"]
    assigned = []

    class Spy:
        machine = real.machine

        def copy(self):
            return self

        def __setitem__(self, key, value):
            assigned.append(key)

        def leaves(self):
            return real.leaves()

    monkeypatch.setitem(server._sessions, "c", Spy())
    outside = str(tmp_path / "secret.csv")
    for values in ({"mass.payload_kg": 1.0, "cam.table_file": outside}, {"cam": {"table_file": outside}}):
        _refusals(("set_config_values", {"session": "c", "values": values}))
    assert assigned == []


def test_loop_margins_keeps_the_worst_rows_when_it_caps(monkeypatch):
    # Shows: the rows are sorted (failing first, then the smallest phase margin, an unmeasurable one after the
    # measured ones) before the cap, so the worst row survives `top`, and rows_left_out counts the rest.
    fake = {
        "run": [""] * 6, "motor": list("abcdef"), "ok": np.array([True, True, True, True, False, True]),
        "phase_margin_deg": np.array([60.0, 45.0, float("nan"), 30.0, 10.0, 50.0]),
    }
    monkeypatch.setattr(ks, "margins", lambda cfg, bands=False: fake)
    out = call("loop_margins", session=GANTRY, top=2)
    assert [r["motor"] for r in out["rows"]] == ["e", "d"]
    assert out["row_count"] == 6 and out["rows_left_out"] == 4
    assert [r["motor"] for r in call("loop_margins", session=GANTRY, top=6)["rows"]] == ["e", "d", "b", "f", "a", "c"]


def test_a_call_given_up_at_the_timeout_is_cancelled_and_its_thread_ends(monkeypatch):
    # Uncancelled this 3000-run band calculation takes minutes on all processors (it used to be left running to its
    # end after the timeout); with the call's job cancelled it ends with the runs under way: 5 s here, and two minutes
    # are allowed for a runner several times slower.
    import threading

    finished = threading.Event()

    def long_call():
        try:
            return ks.verdicts(ks.Config(GANTRY), bands=True, samples=3000)
        finally:
            finished.set()

    monkeypatch.setattr(server, "TIMEOUT_S", 1.0)
    with pytest.raises(server.ToolError, match="did not finish within"):
        anyio.run(server._call, None, "verdicts", long_call)
    assert finished.wait(120), "the thread of the given-up call still computes"


def test_the_progress_of_a_call_increases_with_every_notice(monkeypatch):
    # MCP wants each progress notice above the last. A job's runs stand still while a run lasts longer than the
    # interval: notices every 20 ms over a bands run of a few seconds meet such pauses, and every notice must still rise.
    notices = []

    class Ctx:
        async def report_progress(self, progress, total, message):
            notices.append((progress, total, message))

    monkeypatch.setattr(server, "HEARTBEAT_S", 0.02)
    anyio.run(server._call, Ctx(), "verdicts", lambda: ks.verdicts(ks.Config(AXIS), bands=True, samples=40))
    progress = [p for p, _, _ in notices]
    assert len(progress) > 10 and all(b > a for a, b in zip(progress, progress[1:])), progress
    assert any(" runs" in m for _, _, m in notices)  # the runs are named in the message


def test_a_panic_of_the_core_is_an_error_of_the_tool_not_the_end_of_the_server():
    class PanicException(BaseException):  # pyo3_runtime.PanicException, which cannot be imported by name
        pass

    def broken():
        raise PanicException("the model panicked")

    with pytest.raises(server.ToolError, match="failed internally"):
        anyio.run(server._call, None, "margins", broken)


def test_the_sessions_are_bounded_and_the_least_recently_used_is_dropped():
    names = [f"s{i}" for i in range(server.MAX_SESSIONS)]
    steps = [("create_session", {"name": n, "machine": AXIS}) for n in names]
    steps += [("get_config", {"session": names[0], "prefix": "mass."})]
    steps += [("create_session", {"name": "one-more", "machine": AXIS})]
    results = calls(*steps)
    assert not any(error for error, _ in results)
    last = results[-1][1]
    assert last["dropped_session"] == names[1] and len(last["sessions"]) == server.MAX_SESSIONS
    assert names[0] in server._sessions and names[1] not in server._sessions
    # A session that is replaced is not a new one.
    ((_, replaced),) = calls(("create_session", {"name": "one-more", "machine": AXIS}))
    assert "dropped_session" not in replaced


def test_the_counts_that_multiply_the_work_are_bounded():
    runs, points, repeats = calls(
        ("optimise_cycle", {"session": AXIS, "runs": server.MAX_RUNS + 1}),
        ("positioning_accuracy", {"session": AXIS, "points": server.MAX_POINTS + 1}),
        ("positioning_accuracy", {"session": AXIS, "repeats": server.MAX_REPEATS + 1}),
    )
    assert runs[0] and f"limit of {server.MAX_RUNS}" in runs[1]
    assert points[0] and f"limit of {server.MAX_POINTS}" in points[1]
    assert repeats[0] and f"limit of {server.MAX_REPEATS}" in repeats[1]


def test_a_check_is_explained_by_its_formula():
    (_, one), (refused, no_such) = calls(("explain_checks", {"session": AXIS, "check": "motor-s1"}), ("explain_checks", {"session": AXIS, "check": "nothing"}))
    assert "sqrt(A / T)" in one["rows"][0]["lines"][0] and refused and "no check nothing" in no_such


def test_a_task_gives_a_machine_and_why_gives_a_change():
    why = call("why_this_cycle_time", session=AXIS, apply=1, save_as="faster")
    assert why["rows"] and why["saved_as"] == "faster" and "faster" in server._sessions
    place = call("best_order_and_place", session=AXIS, goal="energy", save_as="placed")
    assert place["best"]["cycle_s"] and "placed" in server._sessions
    task = (
        "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\ndwell_s = 0.05\npayload_kg = 5.0\nrate_per_min = 40\n"
        'mount = "free"\n'
    )
    found = call("design_machine", task_toml=task, machines=[AXIS], series="1FK2104", save_as="axis")
    assert found["proposals"]["lightest"]["passes"] and set(found["saved_as"]) <= set(server._sessions)
    error, text = calls(("design_machine", {"task_toml": "pick = 3"}))[0]
    assert error and "pick" in text


def test_a_tasks_set_lines_name_no_file_outside_the_folder(monkeypatch, tmp_path):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(tmp_path / "in"))
    secret = (tmp_path / "secret.csv").as_posix()
    task = "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\npayload_kg = 1.0\nrate_per_min = 40\n"
    for line in (f'arm.urdf_file = "{secret}"', f'arm = {{ urdf_file = "{secret}" }}', f'"arm"."urdf_file" = "{secret}"'):
        error, text = calls(("design_machine", {"task_toml": f"{task}set = ['{line}']", "machines": [AXIS]}))[0]
        assert error and "KINEMATICS_SIM_MCP_IN_DIR" in text and secret not in text


def test_a_line_runs_from_sessions_and_opens_no_file():
    text = '[[belt]]\nname = "in"\nlength_m = 3.0\nspeed_m_s = 0.3\nparts_per_min = 20\n[[machine]]\nname = "a"\nbelt = "in"\nat_m = 0.5\n'
    error, said = calls(("line_of_machines", {"line_toml": text + f'machine = "{AXIS}"\n'}))[0]
    assert error and "[conveyor]" in said
    for line in (f'machine = "{AXIS}"\nconfig = "C:/secret.toml"\n', 'machine = "../secret.toml"\n'):
        error, said = calls(("line_of_machines", {"line_toml": text + line}))[0]
        assert error and "without config and set" in said


def test_a_cell_of_two_sessions_tells_their_distance():
    robot = '[[robot]]\nname = "{}"\nmachine = "a"\nbase_m = [0, {}, 0]\n'
    text = "time_s = 4\nmin_clearance_m = 0.1\n" + robot.format("one", 0) + robot.format("two", 5)
    answers = calls(("create_session", {"name": "a", "machine": AXIS}), ("cell_of_robots", {"cell_toml": text}))
    error, found = answers[1]
    assert not error, found
    near = next(r for r in found["rows"] if r["quantity"] == "cell_clearance")
    assert found["passed"] and near["of"] == "one / two" and 4 < near["value"] < 5


def test_a_project_is_checked_and_its_offer_written(tmp_path, monkeypatch):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OUT_DIR", str(tmp_path))
    text = (
        '[project]\nname = "Cell"\n[[requirement]]\nname = "Cycle"\nof = "cycle_time_s"\nmax = 1000\n'
        f'[[variant]]\nname = "A"\nmachine = "{AXIS}"\n'
    )
    error, said = calls(("check_project", {"project_toml": text, "offer": "A", "file_name": "offer.html"}))[0]
    assert not error, said
    assert (tmp_path / "offer.html").exists()
    # No file of the machine it runs on is opened.
    for more in ('config = "secret.toml"', 'set = ["mass.payload_kg = 1"]'):
        error, said = calls(("check_project", {"project_toml": text + more + "\n"}))[0]
        assert error, said
    error, _ = calls(("check_project", {"project_toml": text + '[offer]\nprices = "p.csv"\n'}))[0]
    assert error


def test_safety_cabinet_and_calibration_answer():
    said = [text for error, text in calls(
        ("create_session", {"name": "p", "machine": AXIS}),
        ("safety_distance", {"session": "p", "stops": 2}),
        ("cables_and_cabinet", {"session": "p"}),
        ("calibrate_geometry", {"session": "p", "poses": 6}),
        ("stopping_time", {"session": "p", "stops": 2, "category": 1, "bands": 2}),
        ("performance_level", {"session": "p"}),
        ("tolerances", {"session": "p", "poses": 2, "samples": 200}),
        ("error_budget", {"session": "p"}),
        ("set_config_values", {"session": "p", "values": {"tolerances.class": "f"}}),
        ("error_budget", {"session": "p"}),
        ("supply_networks", {"session": "p"}),
        ("contact_limits", {"session": "p"}),
    ) if not error or pytest.fail(text)]
    values = {row["quantity"]: row["value"] for row in said[1]["rows"] + said[2]["rows"]}
    assert values["safety_distance"] > 0.1 and values["fuse"] >= 2 and values["cabinet_temperature"] > 30
    assert len(said[3]["table"].splitlines()) == 7 and "measured." in said[3]["table"].splitlines()[0]
    # A stop's time lies in the band of its runs; what nobody gave is named, for the client to ask for.
    time = next(r for r in said[4]["rows"] if r["quantity"] == "stopping_time" and not r["of"])
    assert 0 < time["low"] <= time["value"] <= time["high"]
    levels = {r["quantity"]: r for r in said[5]["rows"]}
    assert levels["performance_level"]["limit"] == levels["required_performance_level"]["value"]
    for r in (said[1], said[2], said[5]):
        assert "Not given in the configuration" in r["notes"]
    built = {(row["quantity"], row["of"]): row["value"] for row in said[6]["rows"]}
    assert 0 < built["tolerance_mean", "workspace"] < built["tolerance_95", "workspace"]
    assert not any("geometry_um" in m for m in said[7]["moments"]) and all(m["geometry_um"] > 0 for m in said[9]["moments"])
    link = {row["of"]: row["value"] for row in said[10]["rows"] if row["quantity"] == "link_lowest"}
    assert 0 < link["dip"] < link["cycle"] and "Not given in the configuration" in said[10]["notes"]
    assert any(r["quantity"] == "contact_speed" and r["of"] == "hand" and r["limit"] > 0 for r in said[11]["rows"])


def test_linear_model_writes_a_script_and_names_its_states(tmp_path, monkeypatch):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OUT_DIR", str(tmp_path))
    r = call("linear_model", session=AXIS, file_name="axis.m", friction="stuck")
    text = Path(r["written"]).read_text(encoding="utf-8")
    assert "Friction: stuck" in text and "sys = ss(A, B, C, D" in text and r["inputs"] == ["motor.m.torque"]
    refused, why = calls(("linear_model", {"session": AXIS, "file_name": "axis.exe"}))[0]
    assert refused and ".py" in str(why)


def test_export_for_writes_a_model_and_refuses_what_does_not_fit(tmp_path, monkeypatch):
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OUT_DIR", str(tmp_path))
    r = call("export_for", session=AXIS, file_name="axis.xml")
    assert "<mujoco" in Path(r["written"]).read_text(encoding="utf-8")
    refused, why = calls(("export_for", {"session": AXIS, "file_name": "axis.src"}))[0]
    assert refused and "x, y, z" in str(why)


def test_the_error_is_taken_apart_and_learnt_away():
    (_, found), (_, learnt), (refused, why) = calls(
        ("error_budget", {"session": AXIS}),
        ("learn_cycle", {"session": AXIS, "passes": 4}),
        ("learn_cycle", {"session": AXIS, "gain": 2.5}),
    )
    for m in found["moments"]:
        signed = sum(b["um"] for b in m["bars"] if b["kind"] == "signed")
        assert abs(signed + m["rest_um"] - m["total_um"]) < 0.01
    assert learnt["source_rms_um"][-1] < 0.3 * learnt["source_rms_um"][0] and learnt["best_pass"] > 0
    assert refused and "gain" in str(why)


def test_a_fault_is_diagnosed():
    call("create_session", name="broken", machine=AXIS)
    (error, text), = calls(("diagnose_faults", {"session": "broken"}))
    assert error, text  # no fault to look for
    call("inject_fault", session="broken", part="gearbox", kind="tooth_skip")
    out = call("diagnose_faults", session="broken", top=2)
    assert len(out["rows"]) == 2 and out["rows"][0]["signal"] in out["sentences"][0]
    assert out["place"]["kind"] and out["made_with"]["config_sha256"]


def test_a_workspace_map_is_small_and_says_what_is_out_of_reach():
    machine = next(m["id"] for m in ks.machines() if m["id"].startswith("delta") and len(ks.Config(m["id"])["start.pose"]) == 3)
    out = call("workspace_map", session=machine, points=9)
    assert len(out["condition"]) == len(out["acceleration_m_s2"]) == 9 == len(out["x"])
    nodes = [v for row in out["condition"] for v in row]
    assert None in nodes and max(v for v in nodes if v is not None) == pytest.approx(out["worst_condition"], rel=0.01)
    (error, text), = calls(("workspace_map", {"session": machine, "points": 42}))
    assert error and "limit of 41" in text
    (error, text), = calls(("workspace_map", {"session": AXIS}))
    assert error and "three axes" in text


def test_the_parts_come_with_prices_only_where_given():
    call("create_session", name="p", machine=AXIS)
    call("set_config_values", session="p", values={"parts.motor_supply": "400v", "parts.motor": "1FK2205-4AF"})
    out = call("parts_list", session="p")
    assert [r["part_number"] for r in out["rows"]][0] == "1FK2205-4AF" and "price" not in out["rows"][0]
    (error, text), = calls(("parts_list", {"session": "p", "prices": "1FK2205-4AF,512.50"}))
    assert error and "line 1" in text and "must start with the header" in text
    out = call("parts_list", session="p", prices="part_number,price\n1FK2205-4AF,512.50")
    assert out["rows"][0]["price"] == 512.5 and out["total"]["price"] == 512.5 * out["rows"][0]["count"]


def test_the_signals_of_a_run_are_thinned_and_named():
    names = call("signals_of_run", session=AXIS)["signals"]
    one = next(n for n in names if n.endswith(".torque"))
    out = call("signals_of_run", session=AXIS, signals=[one], seconds=0.5, samples=20)
    signal = out["signals"][one]
    assert len(out["time_s"]) == len(signal["values"]) == 20 and out["time_s"][-1] == pytest.approx(0.5, abs=0.002)
    assert signal["min"] <= min(signal["values"]) and max(signal["values"]) <= signal["max"] and signal["rms"] > 0
    refused = calls(
        ("signals_of_run", {"session": AXIS, "signals": [one[:-1]]}),
        ("signals_of_run", {"session": AXIS, "signals": [one] * 11}),
        ("signals_of_run", {"session": AXIS, "signals": [one], "seconds": 61}),
        ("signals_of_run", {"session": AXIS, "signals": [one], "samples": 201}),
    )
    assert all(error for error, _ in refused) and f"did you mean {one}" in refused[0][1]


def test_the_loops_answer_and_the_effects_are_compared():
    rows = call("loop_response", session=AXIS)["rows"]
    assert rows[0]["bandwidth_hz"] is None or rows[0]["bandwidth_hz"] > 0
    step = call("loop_response", session=AXIS, what="step", points=30)
    assert len(step["response"]) == 30 and step["rise_time_s"] > 0
    assert len(call("loop_response", session=AXIS, what="bode", points=5)["gain_db"]) == 5
    assert len(call("loop_response", session=AXIS, what="sweep", points=5, from_hz=20, to_hz=60)["phase_deg"]) == 5
    refused = calls(("loop_response", {"session": AXIS, "what": "guess"}), ("loop_response", {"session": AXIS, "points": 201}))
    assert all(error for error, _ in refused)
    assert call("resonances", session=AXIS, points=3)["rows"][0]["mode1_hz"] > 0
    out = call("effect_on_and_off", session=AXIS, effect="belt_stretch", top=5)
    shares = [r["share_of_peak"] or 0 for r in out["rows"]]
    assert len(shares) == 5 and shares == sorted(shares, reverse=True) and shares[0] > 0


def test_the_drives_parameters_come_with_a_warning():
    out = call("drive_parameters", session=AXIS, family="s120")
    assert any(r["parameter"] == "p1460" for r in out["rows"]) and "check each number" in out["notes"]
    (error, text), = calls(("drive_parameters", {"session": AXIS}))
    assert error and "s120" in text


@pytest.mark.slow
def test_the_gear_ratio_the_tuning_and_the_machines_compared():
    out = call("gear_ratio", session=AXIS, count=3)
    assert out["best"] in [r["value"] for r in out["rows"]] and out["classic"] > 0
    out = call("tune_loops", session=AXIS, save_as="tuned")
    assert out["saved_as"] == "tuned" and out["motors"][0]["kp_after"] > 0
    assert call("config_diff", session="tuned")["differences"]
    task = "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\nlift_m = 0.025\ndwell_s = 0.05\npayload_kg = 1.0\nrate_per_min = 30\n"
    out = call("compare_machines", task_toml=task, machines=["tuned", GANTRY], series="1FK2104")
    assert [r["session"] for r in out["rows"]] == ["tuned", GANTRY]
    refused = calls(("gear_ratio", {"session": AXIS, "count": 51}),
                    ("compare_machines", {"task_toml": task, "machines": [AXIS] * 11}))
    assert all(error and "limit" in text for error, text in refused)


def test_recordings_are_read_only_inside_the_input_folder(tmp_path, monkeypatch):
    inside, out_dir = tmp_path / "in", tmp_path / "out"
    inside.mkdir()
    monkeypatch.setenv("KINEMATICS_SIM_MCP_OUT_DIR", str(out_dir))
    # A run of the model itself as the recording: the replay finds next to no difference, the fit the config's own values.
    seen = ks.run(ks.Config(AXIS), cycle=True, time=2.0)
    table = np.column_stack(list(seen.values()))
    for file in (inside / "trace.csv", tmp_path / "secret.csv"):
        np.savetxt(file, table, delimiter=",", header=",".join(seen), comments="")
    monkeypatch.delenv("KINEMATICS_SIM_MCP_IN_DIR", raising=False)
    tools = (("replay_recording", {"session": AXIS}), ("fit_recording", {"session": AXIS}),
             ("identify_drive_train", {"session": AXIS}), ("measure_machine", {"session": AXIS}))
    assert all(error for error, _ in calls(*((t, {**a, "trace_file": "trace.csv"}) for t, a in tools)))
    monkeypatch.setenv("KINEMATICS_SIM_MCP_IN_DIR", str(inside))
    for name in ("../secret.csv", str(tmp_path / "secret.csv"), "missing.csv", "../missing.csv"):
        for tool, args in tools:
            (error, text), = calls((tool, {**args, "trace_file": name}))
            assert error and "KINEMATICS_SIM_MCP_IN_DIR" in text, text
    (error, _), = calls(("replay_recording", {"session": AXIS, "trace_file": "trace.csv", "map_file": "../secret.csv"}))
    assert error
    replayed = call("replay_recording", session=AXIS, trace_file="trace.csv")
    assert replayed["rows"][0]["torque_rms_nm"] < 0.05 * float(np.abs(seen[next(k for k in seen if k.endswith(".torque"))]).max())
    assert call("fit_recording", session=AXIS, trace_file="trace.csv")["rows"]
    assert call("identify_drive_train", session=AXIS, trace_file="trace.csv")["rows"]
    # The runs to drive go into a new folder of the output folder and nowhere else.
    out = call("measure_machine", session=AXIS, runs_into="runs")
    assert out["written"] and all(Path(f).is_file() and Path(f).is_relative_to(out_dir.resolve()) for f in out["written"])
    refused = calls(*(("measure_machine", {"session": AXIS, "runs_into": to}) for to in ("runs", "../runs", ".", str(tmp_path))),
                    ("measure_machine", {"session": AXIS}))
    assert all(error for error, _ in refused), refused
