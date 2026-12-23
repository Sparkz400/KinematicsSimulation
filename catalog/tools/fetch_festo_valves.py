"""Fetches Festo's data sheets of the solenoid valves VUVS-L20 and VUVS-L25 and of the proportional directional control
valves MPYE, and writes catalog/festo/valves.csv.

    python tools/catalog.py extract fetch_festo_valves <folder for the downloaded PDFs> [cached]

Festo serves one PDF per part number at the address below. Needs pdftotext (xpdf 4.x) on the path. A PDF in the folder
is not fetched again; with `cached` nothing is fetched. A valve whose sheet prints no C or b stops the script.
"""
import re
import subprocess
import sys
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

URL = "https://ftp.festo.com/public/PNEUMATIC/SOFTWARE_SERVICE/DataSheet/EN_GB/{}.pdf"
# Without plug socket: VUVS-L20 (5/2, 5/3, 3/2), VUVS-L25 (3/2, 5/2, 5/3); MPYE with 0 to 10 V set value.
PARTS = [*range(575250, 575263), *range(575471, 575475), *range(575486, 575490), 575501, 575502, 575509, 575510, 575516, 575517,
         575523, 575524, 575530, 154200, 151692, 151693, 151694, 151695]


def field(text, label, unit):
    m = re.search(rf"^{label}\s{{2,}}(?:\D*?)([\d.,]+) {re.escape(unit)}", text, re.M)
    return number(m.group(1).replace(",", "")) if m else ""


def valve(text, part):
    name = re.search(r"^\s*((?:VUVS|MPYE)-\S+)", text, re.M).group(1)
    function = re.search(r"^Valve function\s+(\d/\d)(?:-way)?,? ?(.*?)\s*$", text, re.M)
    ways, rest = function.group(1), re.sub(r"\s+", " ", function.group(2)).replace(",", "")
    c, b = field(text, "C value", "l/sbar"), re.search(r"^b value\s+([\d.]+)", text, re.M)
    if not c or not b:
        raise ValueError(f"{part}: no C or b")
    flow = re.search(r"([\d.,]+) l/min", text).group(1).replace(",", "")
    ms = lambda label: to_si(field(text, label, "ms"), "milli")
    return {"part_number": name, "vendor": "festo", "series": re.match(r"VUVS-L\d\d|MPYE", name).group(0), "order_number": str(part),
            "function": ways, "actuation": "proportional" if name.startswith("MPYE") else rest,
            "sonic_conductance_m3_s_pa": to_si(c, "dm3_s_bar"), "critical_pressure_ratio": b.group(1),
            "nominal_flow_m3_s": to_si(flow, "litre_minute"), "switch_on_time_s": ms("Switching time on"),
            "switch_off_time_s": ms("Switching time o(?:ff|ﬀ)"), "switchover_time_s": ms("Switching time reversal"),
            "bandwidth_hz": field(text, "Limit frequency", "Hz"), "hysteresis": to_si(field(text, r"Max\. hysteresis", "%"), "percent"),
            "mass_kg": to_si(field(text, "Product weight", "g"), "milli")}


def main(folder, out_dir, cached=""):
    folder, rows = Path(folder), []
    folder.mkdir(parents=True, exist_ok=True)
    for part in PARTS:
        pdf = folder / f"{part}.pdf"
        if not pdf.is_file():
            if cached:
                raise ValueError(f"no {pdf}")
            with urllib.request.urlopen(URL.format(part), timeout=60) as answer:
                pdf.write_bytes(answer.read())
        text = subprocess.run(["pdftotext", "-table", "-enc", "UTF-8", str(pdf), "-"], capture_output=True, check=True).stdout.decode("utf-8")
        rows.append(valve(text, part))
    write(Path(out_dir) / "valves.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:4])
