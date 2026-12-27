//! `export`: the machine and its cycle for other programs, by the file's ending, and the tables of any command as a
//! workbook (`--out FILE.xlsx`).

use super::*;
use sim_components::export::{ENDINGS, file, xlsx};
use std::sync::Mutex;

/// The endings `export --out` takes, for the refusal of another.
pub(super) fn endings() -> String {
    format!(".xlsx, {}", ENDINGS.join(", "))
}

pub(super) fn is_workbook(path: &str) -> bool {
    path.to_ascii_lowercase().ends_with(".xlsx")
}

/// The sheets of the workbook `export` is gathering; `None`: every table is a workbook of its own.
static GATHERED: Mutex<Option<Vec<xlsx::Sheet>>> = Mutex::new(None);

/// A table on its way into a workbook: `flush`, which every command calls once it has all it writes, makes the sheet.
pub(super) struct Table {
    pub path: String,
    pub name: String,
    pub csv: Vec<u8>,
}

impl Write for Table {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.csv.extend(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        if self.csv.is_empty() {
            return Ok(());
        }
        let csv = String::from_utf8(std::mem::take(&mut self.csv)).map_err(std::io::Error::other)?;
        let sheet = xlsx::Sheet::of_csv(&self.name, &csv);
        match &mut *GATHERED.lock().unwrap_or_else(|p| p.into_inner()) {
            Some(sheets) => sheets.push(sheet),
            None => write_workbook(&self.path, &[sheet]).map_err(|e| std::io::Error::other(e.1))?,
        }
        Ok(())
    }
}

fn write_workbook(path: &str, sheets: &[xlsx::Sheet]) -> Result<(), Failure> {
    let bytes = xlsx::write(sheets);
    // A zip without its 64-bit extension tells sizes in 32 bits.
    if u32::try_from(bytes.len()).is_err() {
        return Err(Failure("cli-error-too-large", path.into()));
    }
    write_file(path, &bytes)
}

/// `export <machine> --out FILE [--path FILE [--time-optimal]] [--time S] [--every N]`: see `sim_components::export::file`; a
/// workbook has the tables of `analyze`, `verdicts`, `parts` and `run`, a sheet each.
pub(super) fn export(args: &Args, tr: &Translations) -> Result<(), Failure> {
    let path = args.option("--out").ok_or(Failure("cli-error-missing-value", "--out".into()))?;
    if is_workbook(path) {
        *GATHERED.lock().unwrap_or_else(|p| p.into_inner()) = Some(Vec::new());
        let tables: [(&str, fn(&Args, &Translations) -> Result<(), Failure>); 4] =
            [("analyze", analyze), ("verdicts", verdicts), ("parts", parts), ("run", run)];
        let done: Result<(), Failure> = tables.iter().try_for_each(|(name, command)| {
            command(args, tr)?;
            // (Each names its sheet after the command line's word, which is `export` for all.)
            if let Some(sheet) = GATHERED.lock().unwrap_or_else(|p| p.into_inner()).as_mut().and_then(|s| s.last_mut())
            {
                sheet.name = name.to_string();
            }
            Ok(())
        });
        let sheets = GATHERED.lock().unwrap_or_else(|p| p.into_inner()).take().unwrap_or_default();
        done?;
        write_workbook(path, &sheets)?;
    } else {
        let given = ["--time", "--every"].into_iter().find(|option| args.option(option).is_some());
        if let Some(option) = given {
            return Err(Failure("cli-error-conflict", format!("{option} --out {path}")));
        }
        let (entry, cfg) = machine_and_config(args)?;
        let cfg = path_instead(args, entry, cfg)?;
        let bytes = file(path, entry, &cfg, tr)
            .ok_or_else(|| Failure("cli-error-ending", format!("--out {path} ({})", endings())))??;
        write_file(path, &bytes)?;
    }
    eprintln!("{}", tr.tr_arg("cli-export-written", path));
    Ok(())
}
