//! The Asset Administration Shell package (`.aasx`, IDTA 01005): an Open Packaging Conventions zip with the shell's JSON
//! (`sim_components::shell`) and the machine's FMU.

use crate::{Model, Signature, texts, zip};
use sim_components::project::Facts;
use sim_components::shell::{ModelFile, Shell, environment};
use sim_core::Config;

/// Who stands for the FMU inside the shell.
pub fn signature(shell: &Shell) -> Signature {
    let author = if shell.author.is_empty() { &shell.manufacturer } else { &shell.author };
    Signature { author: author.clone(), version: shell.version.clone(), licence: shell.licence.clone() }
}

const RELATIONSHIPS: &str = "http://schemas.openxmlformats.org/package/2006/relationships";
const XML: &str = r#"<?xml version="1.0" encoding="UTF-8"?>"#;

/// The package: `named` is the config as given, `resolved` what the simulation runs on, `text` the file it came from;
/// `binaries` go into the FMU (`Model::archive`), which `model` writes. An error is a translation key and its detail.
pub fn package(
    shell: &Shell,
    model: &Model,
    binaries: Vec<(String, Vec<u8>)>,
    (named, resolved, text): (&Config, &Config, &str),
) -> Result<Vec<u8>, (&'static str, String)> {
    let entry = model.entry;
    let facts = Facts::of(entry, named, resolved, text).map_err(|e| ("shell-error-run", e))?;
    let mut systems: Vec<&'static str> = Vec::new();
    for (name, _) in &binaries {
        let folder = crate::binary_path(name).ok_or(("fmi-error-binary", name.clone()))?;
        systems.push(if folder.contains("win") {
            "Windows"
        } else if folder.contains("linux") {
            "Linux"
        } else {
            "macOS"
        });
    }
    let sim = sim_components::Sim::new(entry, resolved).map_err(|e| (e.key(), e.detail().to_string()))?;
    let variables =
        model.variables.iter().filter(|v| v.causality() != "independent").map(|v| {
            [v.name.clone(), v.type_name().into(), v.unit.clone(), v.causality().into(), v.description.clone()]
        });
    let file = ModelFile {
        path: "/aasx/files/machine.fmu".into(),
        kind: format!("FMI {}.0 Co-Simulation", model.fmi),
        systems,
        step_s: sim.dt,
        variables: variables.collect(),
    };
    let translated: Vec<_> = sim_machines::LANGUAGES.iter().map(|lang| (*lang, texts(lang, entry))).collect();
    let translated: Vec<_> = translated.iter().map(|(lang, tr)| (*lang, tr)).collect();
    let json = environment(shell, entry, resolved, &facts, &file, &translated, &model.lang)
        .map_err(|e| (e.key(), e.detail().to_string()))?;
    let fmu = model.archive(binaries)?;
    let relation = |kind: &str, target: &str| {
        let kind = format!("http://admin-shell.io/aasx/relationships/{kind}");
        format!(
            r#"{XML}<Relationships xmlns="{RELATIONSHIPS}"><Relationship Type="{kind}" Target="{target}" Id="R1"/></Relationships>"#
        )
        .into_bytes()
    };
    let types = format!(
        r#"{XML}<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="json" ContentType="application/json"/><Default Extension="fmu" ContentType="application/octet-stream"/><Override PartName="/aasx/aasx-origin" ContentType="text/plain"/></Types>"#
    );
    Ok(zip(&[
        ("[Content_Types].xml".into(), types.into_bytes()),
        ("_rels/.rels".into(), relation("aasx-origin", "/aasx/aasx-origin")),
        ("aasx/aasx-origin".into(), b"Intentionally empty".to_vec()),
        ("aasx/_rels/aasx-origin.rels".into(), relation("aas-spec", "/aasx/machine.aas.json")),
        ("aasx/machine.aas.json".into(), json.to_string().into_bytes()),
        ("aasx/_rels/machine.aas.json.rels".into(), relation("aas-suppl", &file.path)),
        (file.path.trim_start_matches('/').into(), fmu),
    ]))
}
