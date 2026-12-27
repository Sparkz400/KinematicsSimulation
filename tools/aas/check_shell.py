"""Holds .aasx files to the metamodel and to the IDTA's submodel templates.

    pip install aas-test-engines==1.0.3
    python tools/aas/check_shell.py machine.aasx ...

First the IDTA's own test tool (metamodel, package, constraints); it knows none of the newer templates, so each submodel is
then compared with the template itself, fetched from the IDTA's repository at a pinned commit: every element the template
asks for is there, no more of them than it allows, each of its kind and value type, and none it does not know."""

import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile

COMMIT = "e629f8ecfa05253b0e3b3e9aa1e2307404855bdd"
TEMPLATES = [
    "Digital nameplate/4/0/IDTA 02006-4-0_Template_Digital Nameplate.json",
    "Technical_Data/2/0/4/IDTA 02003_2-0-4_Template_TechnicalData.json",
    "Hierarchical Structures enabling Bills of Material/1/1/4/IDTA 02011-1-1-4_Template_HSEBoM.json",
    "Provision of Simulation Models/1/1/2/IDTA 02005_Template_ProvisionOfSimulationModel.json",
]
ARBITRARY = "https://admin-shell.io/SMT/General/Arbitrary"


def meaning(element):
    return element.get("semanticId", {}).get("keys", [{}])[0].get("value", "")


def children(element):
    if element["modelType"] == "Entity":
        return element.get("statements", [])
    grouped = element["modelType"] in ("SubmodelElementCollection", "SubmodelElementList")
    return element.get("value", []) if grouped else []


def amount(element):
    """How many of a template's element there may be: (least, most)."""
    said = {q["type"].split("/")[-1]: q["value"] for q in element.get("qualifiers", [])}
    name = said.get("Cardinality") or said.get("Multiplicity") or "ZeroToMany"
    return {"One": (1, 1), "ZeroToOne": (0, 1), "OneToMany": (1, None), "ZeroToMany": (0, None)}[name]


def compare(mine, wanted, where, problems):
    known = {}
    for w in wanted:
        known.setdefault(meaning(w), []).append(w)
    for w in wanted:
        least, most = amount(w)
        kinds = [k["modelType"] for k in known[meaning(w)]]
        found = [m for m in mine if meaning(m) == meaning(w)]
        if meaning(w) != ARBITRARY and (len(found) < least or (most and len(found) > most)):
            problems.append(f"{where}: {len(found)} of {w.get('idShort')}, asked for {least} to {most or 'any'}")
        for m in found:
            if m["modelType"] not in kinds:
                problems.append(f"{where}/{m.get('idShort')}: a {m['modelType']}, not a {kinds}")
    for m in mine:
        name = f"{where}/{m.get('idShort', '-')}"
        if meaning(m) not in known:
            problems.append(f"{name}: not in the template ({meaning(m)})")
            continue
        same = [w for w in known[meaning(m)] if w["modelType"] == m["modelType"]]
        if not same or meaning(m) == ARBITRARY:
            continue
        if m.get("valueType") != same[0].get("valueType"):
            problems.append(f"{name}: {m.get('valueType')}, not {same[0].get('valueType')}")
        compare(children(m), children(same[0]), name, problems)


def templates():
    out = {}
    for path in TEMPLATES:
        url = f"https://raw.githubusercontent.com/admin-shell-io/submodel-templates/{COMMIT}/published/{urllib.parse.quote(path)}"
        # A busy server answers 5xx for a while (503 on 27 December 2026): asked again after 5, 20 and 60 s.
        for wait in (5, 20, 60, None):
            try:
                with urllib.request.urlopen(url, timeout=60) as answer:
                    submodel = json.load(answer)["submodels"][0]
                break
            except (urllib.error.URLError, TimeoutError) as e:
                if wait is None or getattr(e, "code", 500) < 500:
                    raise
                time.sleep(wait)
        out[meaning(submodel)] = submodel
    return out


def check(path, known):
    from aas_test_engines import file

    problems = []
    with open(path, "rb") as f:
        result = file.check_aasx_file(f)
    if not result.ok():
        result.dump()
        problems.append("the IDTA's test tool finds errors (above)")
    with zipfile.ZipFile(path) as z:
        shell = json.loads(z.read("aasx/machine.aas.json"))
        names = set(z.namelist())
    # A config that names no part has no list of them.
    missing = set(known) - {meaning(s) for s in shell["submodels"]}
    if any("HierarchicalStructures" not in m for m in missing) or len(shell["submodels"]) + len(missing) != len(known):
        problems.append(f"{len(shell['submodels'])} submodels")
    for submodel in shell["submodels"]:
        template = known.get(meaning(submodel))
        if template is None:
            problems.append(f"{submodel['idShort']}: no template for {meaning(submodel)}")
            continue
        for key in ("version", "revision"):
            want = (template.get("administration") or {}).get(key)
            if want and submodel["administration"][key] != want:
                problems.append(f"{submodel['idShort']}: {key} {submodel['administration'][key]}, not {want}")
        compare(submodel["submodelElements"], template["submodelElements"], submodel["idShort"], problems)

    def files(element):
        if element["modelType"] == "File":
            yield element["value"]
        for child in children(element):
            yield from files(child)

    for submodel in shell["submodels"]:
        for element in submodel["submodelElements"]:
            problems += [f"{name}: not in the package" for name in files(element) if name.lstrip("/") not in names]
    return problems


if __name__ == "__main__":
    known = templates()
    failed = False
    for path in sys.argv[1:]:
        problems = check(path, known)
        failed |= bool(problems)
        print(f"{path}: {'ok' if not problems else ''}")
        print("".join(f"  {p}\n" for p in problems), end="")
    sys.exit(failed or len(sys.argv) < 2)
