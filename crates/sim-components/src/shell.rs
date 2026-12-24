//! The machine as an Asset Administration Shell (IDTA 01001, version 3.0 of the metamodel, as JSON): nameplate, technical
//! data, parts and the simulation model, each after the IDTA's submodel template of the time (looked up on
//! 23 December 2026; `tools/aas/check_shell.py` holds the file to the templates themselves):
//!
//! - Digital Nameplate, IDTA 02006, 4.0
//! - Technical Data, IDTA 02003, 2.0
//! - Hierarchical Structures enabling Bills of Material, IDTA 02011, 1.1
//! - Provision of Simulation Models, IDTA 02005, 1.1
//!
//! Who makes the machine, what it is called and every id come from the user's file (`Shell::parse`); what is missing there
//! is an error or stays out, and nothing is made up. The package (`.aasx`) is written by `sim_fmi::shell`.

use crate::catalog::Part;
use crate::line::Read;
use crate::project::Facts;
use serde_json::{Value, json};
use sim_core::{Config, ConfigError, MachineEntry, Translations};

/// What the user says about the product: `[shell]` of the file.
#[derive(Debug, Clone, PartialEq)]
pub struct Shell {
    /// The web address every id starts with: the company's own.
    pub id: String,
    pub manufacturer: String,
    pub product: String,
    /// The version of the simulation model.
    pub version: String,
    pub article_number: String,
    pub order_code: String,
    pub postal_code: String,
    pub city: String,
    /// Two letters, ISO 3166-1.
    pub country: String,
    /// The rest may be missing.
    pub street: String,
    pub street_number: String,
    /// With it the shell is that of one machine, without of a type.
    pub serial_number: String,
    pub date_of_manufacture: String,
    pub author: String,
    pub licence: String,
}

impl Shell {
    /// Reads the file. What is wrong names the key, not what stands there.
    pub fn parse(text: &str) -> Result<Self, String> {
        let file: toml::Table = text.parse().map_err(|e: toml::de::Error| {
            let line = e.span().map_or(0, |s| text[..s.start.min(text.len())].lines().count().max(1));
            format!("line {line}: no TOML")
        })?;
        if let Some(other) = file.keys().find(|k| *k != "shell") {
            return Err(format!("{other}: no such key"));
        }
        let table = file.get("shell").and_then(|v| v.as_table()).ok_or("shell: missing")?;
        let read = Read { name: "shell".into(), table };
        read.only(&[
            "id",
            "manufacturer",
            "product",
            "version",
            "article_number",
            "order_code",
            "postal_code",
            "city",
            "country",
            "street",
            "street_number",
            "serial_number",
            "date_of_manufacture",
            "author",
            "licence",
        ])?;
        let need = |key: &str| match read.text(key)?.trim() {
            "" => Err(format!("shell.{key}: empty")),
            text => Ok(text.to_string()),
        };
        let may = |key: &str| read.text_or(key, "").map(|t| t.trim().to_string());
        let shell = Self {
            id: need("id")?.trim_end_matches('/').to_string(),
            manufacturer: need("manufacturer")?,
            product: need("product")?,
            version: need("version")?,
            article_number: need("article_number")?,
            order_code: need("order_code")?,
            postal_code: need("postal_code")?,
            city: need("city")?,
            country: need("country")?,
            street: may("street")?,
            street_number: may("street_number")?,
            serial_number: may("serial_number")?,
            date_of_manufacture: may("date_of_manufacture")?,
            author: may("author")?,
            licence: may("licence")?,
        };
        let id = &shell.id;
        let host = ["https://", "http://", "urn:"].iter().find_map(|s| id.strip_prefix(s));
        let plain = id.chars().all(|c| c.is_ascii_graphic() && !"<>\"{}|\\^`#?".contains(c));
        if !plain || id.len() > 1900 || host.is_none_or(|h| h.is_empty() || h.starts_with('/')) {
            return Err("shell.id: an address of your own such as https://example.com/machines/m1".into());
        }
        if shell.country.len() != 2 || !shell.country.chars().all(|c| c.is_ascii_uppercase()) {
            return Err("shell.country: two capital letters, ISO 3166-1".into());
        }
        if !shell.date_of_manufacture.is_empty() && !crate::catalog::is_date(&shell.date_of_manufacture) {
            return Err("shell.date_of_manufacture: a day as 2026-12-31".into());
        }
        Ok(shell)
    }
}

/// The simulation model that goes with the shell, as its submodel tells it.
#[derive(Debug, Clone, Default)]
pub struct ModelFile {
    /// Where it stands in the package, `/aasx/files/model.fmu`.
    pub path: String,
    /// "FMI 2.0 Co-Simulation".
    pub kind: String,
    /// The systems it runs on.
    pub systems: Vec<&'static str>,
    pub step_s: f64,
    /// Name, type, unit, causality and description of each variable.
    pub variables: Vec<[String; 5]>,
}

fn reference(id: &str) -> Value {
    json!({"type": "ExternalReference", "keys": [{"type": "GlobalReference", "value": id}]})
}

/// An element with its short id (none in a list) and its meaning.
fn element(kind: &str, short: &str, meaning: &str) -> Value {
    let mut e = json!({"modelType": kind, "semanticId": reference(meaning)});
    if !short.is_empty() {
        e["idShort"] = json!(short);
    }
    e
}

fn property(short: &str, meaning: &str, kind: &str, value: &str) -> Value {
    let mut e = element("Property", short, meaning);
    (e["valueType"], e["value"]) = (json!(kind), json!(value));
    e
}

/// A text, unless it is empty.
fn some(short: &str, meaning: &str, kind: &str, value: &str) -> Option<Value> {
    (!value.is_empty()).then(|| property(short, meaning, kind, value))
}

/// A group of elements: a collection by default, a list for `SubmodelElementList`.
fn group(short: &str, meaning: &str, value: Vec<Value>) -> Value {
    let mut e = element("SubmodelElementCollection", short, meaning);
    if !value.is_empty() {
        e["value"] = json!(value);
    }
    e
}

fn list(short: &str, meaning: &str, value: Vec<Value>) -> Value {
    let mut e = element("SubmodelElementList", short, meaning);
    (e["typeValueListElement"], e["orderRelevant"]) = (json!("SubmodelElementCollection"), json!(true));
    e["value"] = json!(value);
    e
}

fn submodel(id: &str, short: &str, meaning: &str, administration: [&str; 3], elements: Vec<Value>) -> Value {
    let [version, revision, template] = administration;
    let mut about = json!({"version": version, "revision": revision});
    if !template.is_empty() {
        about["templateId"] = json!(template);
    }
    json!({
        "modelType": "Submodel", "kind": "Instance", "id": id, "idShort": short, "administration": about,
        "semanticId": reference(meaning), "submodelElements": elements,
    })
}

/// A text in every language it has.
struct Texts<'a>(&'a [(&'a str, &'a Translations)]);

impl Texts<'_> {
    fn of(&self, text: impl Fn(&Translations) -> String) -> Value {
        json!(self.0.iter().map(|(lang, tr)| json!({"language": lang, "text": text(tr)})).collect::<Vec<_>>())
    }

    fn key(&self, key: &str) -> Value {
        self.of(|tr| tr.tr(key).to_string())
    }

    fn element(&self, short: &str, meaning: &str, key: &str) -> Value {
        let mut e = element("MultiLanguageProperty", short, meaning);
        e["value"] = self.key(key);
        e
    }
}

/// The user's own words, whose language nobody said: under the export's.
fn own_words(lang: &str, short: &str, meaning: &str, value: &str) -> Option<Value> {
    (!value.is_empty()).then(|| {
        let mut e = element("MultiLanguageProperty", short, meaning);
        e["value"] = json!([{"language": lang, "text": value}]);
        e
    })
}

fn nameplate(shell: &Shell, asset: &str, lang: &str) -> Value {
    let iec = |code: &str| format!("0112//2///61360_7#{code}");
    let words = |short: &str, code: &str, value: &str| own_words(lang, short, &iec(code), value);
    let text = |short: &str, code: &str, kind: &str, value: &str| some(short, &iec(code), kind, value);
    let address = [
        words("StreetName", "CBA072#001", &shell.street),
        text("StreetNo", "CBA093#001", "xs:string", &shell.street_number),
        text("PostalCode", "CBA073#001", "xs:string", &shell.postal_code),
        words("CityName", "CBA076#001", &shell.city),
        text("CountryCode", "CBA015#001", "xs:string", &shell.country),
    ];
    let one = !shell.serial_number.is_empty();
    let elements = [
        one.then(|| property("UniqueProductIdentifier", &iec("CBA055#001"), "xs:anyURI", asset)),
        (!one).then(|| property("ProductTypeId", &iec("CBA057#001"), "xs:anyURI", asset)),
        words("ManufacturerName", "CBA031#001", &shell.manufacturer),
        Some(group("AddressInformation", &iec("AAS002#002"), address.into_iter().flatten().collect())),
        words("ModelNameOfProduct", "CBA039#001", &shell.product),
        text("OrderCodeOfProduct", "CBA041#001", "xs:string", &shell.order_code),
        text("ArticleNumber", "CBA042#001", "xs:string", &shell.article_number),
        text("SerialNumber", "CBA050#001", "xs:string", &shell.serial_number),
        text("DateOfManufacture", "CBA051#001", "xs:date", &shell.date_of_manufacture),
    ];
    submodel(
        &format!("{}/submodels/nameplate", shell.id),
        "Nameplate",
        "https://admin-shell.io/idta/cds/nameplate/4",
        ["4", "0", "https://admin-shell.io/idta-02006-4-0"],
        elements.into_iter().flatten().collect(),
    )
}

/// The meaning of a value the template leaves open.
const OPEN: &str = "https://admin-shell.io/SMT/General/Arbitrary";

/// Texts as a `displayName`, which the metamodel ends at 128 characters: a longer one is cut at a word.
fn display(mut texts: Value) -> Value {
    for text in texts.as_array_mut().into_iter().flatten() {
        let full = text["text"].as_str().unwrap_or_default();
        if full.chars().count() > 128 {
            let cut: String = full.chars().take(127).collect();
            let cut = cut.rsplit_once(' ').map_or(cut.as_str(), |(words, _)| words);
            text["text"] = json!(format!("{}…", cut.trim_end_matches([',', ';', ':'])));
        }
    }
    texts
}

/// A number with its name in every language and its unit.
fn figure(short: &str, name: Value, value: f64, unit: &str) -> Value {
    // XML Schema writes an endless value so (a life under no load).
    let shown = if value.is_finite() {
        format!("{value}")
    } else if value > 0.0 {
        "INF".into()
    } else {
        "NaN".into()
    };
    let mut e = property(short, OPEN, "xs:double", &shown);
    let mut about =
        json!({"modelType": "DataSpecificationIec61360", "preferredName": name.clone(), "dataType": "REAL_MEASURE"});
    if unit.is_empty() {
        about["dataType"] = json!("REAL_COUNT");
    } else {
        about["unit"] = json!(unit);
    }
    e["displayName"] = name;
    e["embeddedDataSpecifications"] = json!([{
        "dataSpecification": reference("https://admin-shell.io/DataSpecificationTemplates/DataSpecificationIec61360/3"),
        "dataSpecificationContent": about,
    }]);
    e
}

/// A short id of a check's or an axis' name: letters, digits and `_`, a letter first.
fn short_id(name: &str) -> String {
    let mut out = String::from("v_");
    out.extend(name.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }));
    out.trim_end_matches('_').to_string()
}

fn technical(
    shell: &Shell,
    entry: &MachineEntry,
    cfg: &Config,
    facts: &Facts,
    texts: &Texts,
    lang: &str,
) -> Result<Value, ConfigError> {
    let general = [
        Some(property("ManufacturerName", "0173-1#02-AAO677#004", "xs:string", &shell.manufacturer)),
        own_words(lang, "ManufacturerProductDesignation", "0173-1#02-AAW338#003", &shell.product),
        some("ManufacturerArticleNumber", "0173-1#02-AAO676#005", "xs:string", &shell.article_number),
        some("ManufacturerOrderCode", "0173-1#02-AAO227#004", "xs:string", &shell.order_code),
    ];
    let named = |short: &str, key: &str, value: f64, unit: &str| figure(short, texts.key(key), value, unit);
    let mut performance = vec![
        named("CycleTime", "report-cycle-time", facts.cycle_time, "s"),
        named("EnergyPerCycle", "shell-energy", facts.energy, "J"),
        named("PathError", "shell-path-error", facts.path_error, "m"),
    ];
    if let Ok(payload) = cfg.f64("mass.payload_kg") {
        performance.push(named("Payload", "shell-payload", payload, "kg"));
    }
    let sim = crate::Sim::new(entry, cfg)?;
    let axes = sim.machine.axes().iter().map(|axis| {
        let (unit, id) = (axis.unit, short_id(axis.id));
        let values = [
            ("Lowest", "shell-axis-min", axis.min, unit.to_string()),
            ("Highest", "shell-axis-max", axis.max, unit.to_string()),
            ("Speed", "shell-axis-speed", axis.max_vel, format!("{unit}/s")),
            ("Acceleration", "shell-axis-acceleration", axis.max_acc, format!("{unit}/s²")),
        ];
        let mut section = group(
            &id,
            OPEN,
            values.iter().filter(|v| v.2.is_finite()).map(|(s, key, v, unit)| named(s, key, *v, unit)).collect(),
        );
        section["displayName"] = texts.of(|tr| tr.tr(axis.key).to_string());
        section
    });
    let axes: Vec<Value> = axes.collect();
    // Each check once, on the motor nearest its limit.
    let mut checks: Vec<Value> = Vec::new();
    for band in &facts.bands {
        let v = &band.verdict;
        let worse = |other: &crate::analysis::Band| other.verdict.check == v.check && ratio(other) > ratio(band);
        let id = short_id(v.check);
        if facts.bands.iter().any(worse) || checks.iter().any(|c| c["idShort"] == json!(id)) {
            continue;
        }
        let name = texts.key(&format!("check-{}", v.check));
        let unit = &crate::marks::unit(sim.machine.as_ref(), v);
        let mut section = group(
            &id,
            OPEN,
            vec![
                figure("Value", texts.key("report-value"), v.value, unit),
                figure("Limit", texts.key("report-limit"), v.limit, unit),
                property("Passed", OPEN, "xs:boolean", if v.ok { "true" } else { "false" }),
            ],
        );
        section["displayName"] = display(name.clone());
        section["description"] = name;
        checks.push(section);
    }
    let section = |short: &str, key: &str, value: Vec<Value>| {
        let mut e = group(short, OPEN, value);
        e["displayName"] = texts.key(key);
        e
    };
    let area = group(
        "",
        "0173-1#02-ABL358#002/0173-1#01-AHX773#002",
        vec![
            section("Performance", "shell-performance", performance),
            section("Axes", "shell-axes", axes),
            section("Checks", "report-verdicts", checks),
        ],
    );
    let further = vec![
        texts.element("TextStatement", "0173-1#02-ABK134#002", "shell-simulated"),
        property("ValidDate", "0173-1#02-ABL775#001", "xs:date", &crate::report::today()),
    ];
    Ok(submodel(
        &format!("{}/submodels/technical-data", shell.id),
        "TechnicalData",
        "0173-1#01-AHX837#002",
        ["2", "0", "https://admin-shell.io/idta-02003-2-0"],
        vec![
            group(
                "GeneralInformation",
                "0173-1#02-ABK161#002/0173-1#01-AHX838#002",
                general.into_iter().flatten().collect(),
            ),
            list("TechnicalPropertyAreas", "0173-1#02-ABK163#002", vec![area]),
            group("FurtherInformation", "0173-1#02-ABK164#002", further),
        ],
    ))
}

/// How near a check is to its limit, for the worst of its motors.
fn ratio(band: &crate::analysis::Band) -> f64 {
    crate::analysis::utilisation(&band.verdict)
}

fn bill(shell: &Shell, asset: &str, parts: &[Part], texts: &Texts) -> Value {
    let meaning = |what: &str| format!("https://admin-shell.io/idta/HierarchicalStructures/{what}/1/0");
    let id = format!("{}/submodels/parts", shell.id);
    let place = |path: &[&str]| {
        let mut keys = vec![json!({"type": "Submodel", "value": id})];
        keys.extend(path.iter().map(|p| json!({"type": "Entity", "value": p})));
        json!({"type": "ModelReference", "keys": keys})
    };
    let mut statements = Vec::new();
    for (k, part) in parts.iter().enumerate() {
        let node = format!("Node{:02}", k + 1);
        let mut e = element("Entity", &node, &meaning("Node"));
        // No id of the part is known here, so it is managed with the machine.
        e["entityType"] = json!("CoManagedEntity");
        e["displayName"] = texts.of(|_| part.name.chars().take(128).collect());
        // Of a beam and of the stand's profile the metres are known, not a number of pieces.
        let metres = matches!(part.kind, "beam" | "profile");
        e["description"] = texts.of(|tr| {
            let mut words = vec![tr.tr(&format!("report-part-{}", part.kind)).to_string()];
            words.extend([part.maker()].iter().filter(|m| !m.is_empty()).map(|m| m.to_string()));
            words.push(part.name.clone());
            words.extend(metres.then(|| format!("{:.2} m", part.count)));
            words.extend(part.mass_kg.map(|m| format!("{m:.2} kg")));
            words.join(", ")
        });
        if !metres {
            let count = format!("{}", part.count.round().max(1.0) as u64);
            e["statements"] = json!([property("BulkCount", &meaning("BulkCount"), "xs:unsignedLong", &count)]);
        }
        statements.push(e);
        let mut has = element("RelationshipElement", &format!("HasPart{:02}", k + 1), &meaning("HasPart"));
        (has["first"], has["second"]) = (place(&["EntryNode"]), place(&["EntryNode", &node]));
        statements.push(has);
    }
    let mut entry = element("Entity", "EntryNode", &meaning("EntryNode"));
    (entry["entityType"], entry["globalAssetId"]) = (json!("SelfManagedEntity"), json!(asset));
    entry["statements"] = json!(statements);
    submodel(
        &id,
        "HierarchicalStructures",
        "https://admin-shell.io/idta/HierarchicalStructures/1/1/Submodel",
        ["1", "1", ""],
        vec![entry, property("ArcheType", &meaning("ArcheType"), "xs:string", "OneDown")],
    )
}

fn simulation(shell: &Shell, facts: &Facts, model: &ModelFile, texts: &Texts, tr: &Translations) -> Value {
    let meaning = |what: &str| match what {
        "SimulationModel" => "https://admin-shell.io/idta/SimulationModels/SimulationModel/1/1".to_string(),
        _ => format!("https://admin-shell.io/idta/SimulationModels/{what}/1/0"),
    };
    let text = |what: &str, value: &str| property(what, &meaning(what), "xs:string", value);
    let said = |what: &str, key: &str| text(what, tr.tr(key));
    let flag = |what: &str, value: &str| property(what, &meaning(what), "xs:boolean", value);
    let tool = |system: &&str| {
        let solver = vec![
            flag("StepSizeControlNeeded", "false"),
            property("FixedStepSize", &meaning("FixedStepSize"), "xs:float", &format!("{}", model.step_s)),
            flag("StiffSolverNeeded", "false"),
            flag("SolverIncluded", "true"),
        ];
        let tool = vec![
            said("SimToolName", "shell-tool"),
            group("SolverAndTolerances", &meaning("SolverAndTolerances"), solver),
        ];
        vec![text("OperatingSystem", system), group("SimulationTool", &meaning("SimulationTool"), tool)]
    };
    let environments = model
        .systems
        .iter()
        .enumerate()
        .map(|(k, system)| group(&format!("Environment{k:02}"), &meaning("Environment"), tool(system)));
    let variables = model.variables.iter().enumerate().map(|(k, [name, kind, unit, causality, about])| {
        let mut described = element("MultiLanguageProperty", "VariableDescription", &meaning("VariableDescription"));
        described["value"] = json!([{"language": tr.tr("shell-language"), "text": about}]);
        let mut value = vec![text("VariableName", name), text("VariableType", kind)];
        value.extend((!about.is_empty()).then_some(described));
        value.push(text("UnitList", if unit.is_empty() { "1" } else { unit }));
        value.push(text("VariableCausality", causality));
        group(&format!("Variable{k:03}"), &meaning("Variable"), value)
    });
    let mut connector = vec![property("PortConnectorName", &meaning("PortsConnectorName"), "xs:string", "FMI")];
    connector.extend(variables);
    let mut file = element("File", "DigitalFile", &meaning("DigitalFile"));
    (file["contentType"], file["value"]) = (json!("application/octet-stream"), json!(model.path));
    let version =
        group("ModelFileVersion", &meaning("ModelFileVersion"), vec![text("ModelVersionId", &shell.version), file]);
    let mut value = vec![
        texts.element("Summary", &meaning("Summary"), "shell-model-summary"),
        group(
            "SimPurpose",
            &meaning("SimPurpose"),
            vec![said("PosSimPurpose", "shell-model-for"), said("NegSimPurpose", "shell-model-not-for")],
        ),
        said("TypeOfModel", "shell-model-type"),
        said("ScopeOfModel", "shell-model-scope"),
    ];
    value.extend((!shell.licence.is_empty()).then(|| text("LicenseModel", &shell.licence)));
    value.push(said("EngineeringDomain", "shell-model-domain"));
    value.extend(environments);
    value.push(group("ModelFile", &meaning("ModelFile"), vec![text("ModelFileType", &model.kind), version]));
    value.push(said("ParamMethod", "shell-model-parameters"));
    value.push(said("InitStateMethod", "shell-model-start"));
    let time = format!("{}", facts.cycle_time);
    value.push(property("DefaultSimTime", &meaning("DefaultSimTime"), "xs:float", &time));
    value.push(group("Ports", &meaning("Ports"), vec![group("PortsConnector", &meaning("PortsConnector"), connector)]));
    submodel(
        &format!("{}/submodels/simulation-models", shell.id),
        "SimulationModels",
        "https://admin-shell.io/idta/SubmodelTemplate/SimulationModels/1/1",
        ["1", "1", ""],
        vec![group("SimulationModel00", &meaning("SimulationModel"), value)],
    )
}

/// The shell of the machine with its submodels, as the JSON of an AAS environment. `texts` has the translations of every
/// language, `lang` the one the user's own words and single texts are in.
pub fn environment(
    shell: &Shell,
    entry: &'static MachineEntry,
    cfg: &Config,
    facts: &Facts,
    model: &ModelFile,
    texts: &[(&str, &Translations)],
    lang: &str,
) -> Result<Value, ConfigError> {
    let tr = texts.iter().find(|(l, _)| *l == lang).or(texts.first()).map(|(_, tr)| *tr);
    let tr = tr.ok_or_else(|| ConfigError::Missing(lang.into()))?;
    let texts = &Texts(texts);
    let one = !shell.serial_number.is_empty();
    let asset = format!("{}/asset", shell.id);
    let mut submodels = vec![nameplate(shell, &asset, lang), technical(shell, entry, cfg, facts, texts, lang)?];
    // The template asks for one part at least: a config that names none has no list.
    submodels.extend((!facts.parts.is_empty()).then(|| bill(shell, &asset, &facts.parts, texts)));
    submodels.push(simulation(shell, facts, model, texts, tr));
    let refer = |s: &Value| json!({"type": "ModelReference", "keys": [{"type": "Submodel", "value": s["id"]}]});
    let references: Vec<Value> = submodels.iter().map(refer).collect();
    Ok(json!({
        "assetAdministrationShells": [{
            "modelType": "AssetAdministrationShell",
            "id": format!("{}/shell", shell.id),
            "idShort": "Machine",
            "displayName": [{"language": lang, "text": shell.product.chars().take(128).collect::<String>()}],
            "assetInformation": {"assetKind": if one { "Instance" } else { "Type" }, "globalAssetId": asset},
            "submodels": references,
        }],
        "submodels": submodels,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = include_str!("../../../examples/shell.toml");

    /// The example reads; a missing key, one misspelt, an id that is no address and a country by name are refused by the
    /// key, and what stands there is not repeated.
    #[test]
    fn a_shell_file_is_read_or_its_key_named() {
        let shell = Shell::parse(FILE).unwrap();
        assert_eq!((shell.city.as_str(), shell.serial_number.as_str()), ("Example City", ""));
        let wrong = |from: &str, to: &str| {
            assert!(FILE.contains(from));
            Shell::parse(&FILE.replace(from, to)).unwrap_err()
        };
        assert_eq!(wrong("version = \"1.0\"", ""), "shell.version: a text");
        assert_eq!(wrong("version =", "verson ="), "shell.verson: no such key");
        assert_eq!(wrong("\"EM-100\"", "\" \""), "shell.article_number: empty");
        for id in ["\"example\"", "\"https:///x\"", "\"https://a b\"", "\"https://a/\u{e4}\""] {
            let said = wrong("\"https://example.com/machines/feeding-axis\"", id);
            assert!(said.starts_with("shell.id: an address"), "{said}");
        }
        assert!(wrong("country = \"DE\"", "country = \"Secretland\"").starts_with("shell.country: two"));
        assert!(
            wrong("# date_of_manufacture = \"2026-12-31\"", "date_of_manufacture = \"31.12.2026\"").contains("a day")
        );
        assert!(!wrong("manufacturer = ", "manufacturer = Secret").contains("Secret"));
    }

    #[test]
    fn a_display_name_ends_at_128_characters() {
        let of =
            |text: &str| display(json!([{"language": "de", "text": text}]))[0]["text"].as_str().unwrap().to_string();
        assert_eq!(of(&"ä".repeat(128)), "ä".repeat(128));
        assert_eq!(of(&"word, ".repeat(30)), format!("{}word…", "word, ".repeat(20)));
        assert_eq!(of(&"ä".repeat(200)), format!("{}…", "ä".repeat(127)));
    }

    /// The metamodel allows a letter first, then letters, digits and `_`, no `_` last.
    #[test]
    fn short_ids_are_allowed_ones() {
        assert_eq!((short_id("motor-s1"), short_id("x")), ("v_motor_s1".into(), "v_x".into()));
        assert_eq!(short_id("a-"), "v_a");
    }
}
