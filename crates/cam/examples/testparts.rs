//! Generate the test parts and make each in simulation:
//! `cargo run -p solidcraft-cam --example testparts -- OUT_DIR [N [FAMILY]]`. For N seeds (default
//! 10) of every family (or one), writes `OUT_DIR/<machine>/<part>.step` (the model),
//! `<part>.design.json` (what it was designed with), `<part>.job.json` (the job), its programs
//! (`<part>.ngc`, or `<part>_1.ngc` and `<part>_2.ngc` on the twin) and `<part>.outcome.json`
//! (the plan's warnings and the simulation's report), and `OUT_DIR/manifest.json`: every part,
//! its machine and whether it came out clean. Prints a line a part and a summary a family.
// A developer tool run by hand, not a process another program starts (see print_stderr in Cargo.toml).
#![allow(clippy::print_stderr)]

use std::path::Path;
use std::process::ExitCode;

use serde_json::{Value, json};
use solidcraft_cam::testparts::{FAMILIES, Machine, generate, manufacture};

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("testparts: {e}");
            ExitCode::FAILURE
        }
    }
}

fn write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))
}

fn run() -> Result<bool, String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(out) = args.first() else {
        return Err("usage: testparts OUT_DIR [N [FAMILY]]".into());
    };
    let n: u64 = args.get(1).map_or(Ok(10), |s| s.parse().map_err(|_| format!("N: {s} is not a count")))?;
    let only = args.get(2);
    let out = Path::new(out);
    let mut manifest: Vec<Value> = Vec::new();
    let mut all_clean = true;
    for (family, machine) in FAMILIES {
        if only.is_some_and(|f| f != family) {
            continue;
        }
        let dir = out.join(match machine {
            Machine::Router => "router",
            Machine::Lathe => "lathe",
            Machine::TurnMill => "turn_mill",
        });
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let mut clean = 0;
        for seed in 0..n {
            let part = generate(family, seed).map_err(|e| format!("{family}-{seed}: {e}"))?;
            let step = solidcraft_kernel::step_export(&[&part.body], "SolidCraft test parts").map_err(|e| format!("{}: {e}", part.name))?;
            write(&dir.join(format!("{}.step", part.name)), step.as_bytes())?;
            let mut job = part.job.clone();
            job["part"]["design"] = json!(format!("{}.step", part.name));
            if let Some(parts) = job["parts"].as_array_mut() {
                for p in parts {
                    p["design"] = json!(format!("{}.step", part.name));
                }
            }
            write(&dir.join(format!("{}.job.json", part.name)), format!("{job:#}\n").as_bytes())?;
            let design = json!({"family": part.family, "seed": part.seed, "machine": part.machine, "body": part.body_name, "volume_mm3": part.volume, "design": part.design});
            write(&dir.join(format!("{}.design.json", part.name)), format!("{design:#}\n").as_bytes())?;
            let line = match manufacture(&part) {
                Ok(o) => {
                    for (name, text) in &o.programs {
                        write(&dir.join(name), text.as_bytes())?;
                    }
                    let outcome = json!({"clean": o.clean, "problems": o.problems, "warnings": o.warnings, "programs": o.programs.iter().map(|(n, _)| n).collect::<Vec<_>>(), "report": o.report});
                    write(&dir.join(format!("{}.outcome.json", part.name)), format!("{outcome:#}\n").as_bytes())?;
                    if o.clean {
                        clean += 1;
                    } else {
                        all_clean = false;
                    }
                    eprintln!("{} {} {:?}", part.name, if o.clean { "clean" } else { "NOT CLEAN" }, o.problems);
                    json!({"name": part.name, "family": family, "machine": machine, "clean": o.clean, "problems": o.problems, "warnings": o.warnings.len(), "programs": o.programs.iter().map(|(n, _)| n).collect::<Vec<_>>()})
                }
                Err(e) => {
                    all_clean = false;
                    eprintln!("{} FAILED {e}", part.name);
                    json!({"name": part.name, "family": family, "machine": machine, "clean": false, "error": e.to_string()})
                }
            };
            manifest.push(line);
        }
        eprintln!("== {family}: {clean} of {n} clean");
    }
    write(&out.join("manifest.json"), format!("{:#}\n", json!({"parts": manifest})).as_bytes())?;
    Ok(all_clean)
}
