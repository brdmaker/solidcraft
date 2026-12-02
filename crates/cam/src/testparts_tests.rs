use super::*;

/// Seeds checked by the quick tests below, per family; `print_manufacture` (ignored) and the
/// `testparts` example make as many as asked.
const QUICK: u64 = 3;

/// Every family's parts are what they were designed as: the router's and the lathe's of the
/// volume worked out from their parameters (to the kernel's measuring, 2e-6), the turn-mill's
/// carrying every live-tool feature as exact faces; and a seed gives the same part again.
#[test]
fn generated_parts_match_their_designs() {
    for (fam, machine) in FAMILIES {
        for seed in 0..8 {
            let p = generate(fam, seed).unwrap();
            assert_eq!(p.machine, *machine);
            match p.volume {
                Some(want) => {
                    let got = p.body.volume_at(0.002).unwrap();
                    assert!((got - want).abs() <= 2e-6 * want, "{}: volume {got}, designed {want}", p.name);
                }
                None => {
                    let missing = missing_features(&p.body, &p.design["features"]);
                    assert!(missing.is_empty(), "{}: {missing:?}", p.name);
                    assert!(!p.design["features"].as_array().unwrap().is_empty(), "{}: no features", p.name);
                }
            }
            let again = generate(fam, seed).unwrap();
            assert_eq!(again.design, p.design, "{}: not the same twice", p.name);
        }
    }
    assert!(generate("no_such_family", 0).is_err());
}

/// A few of each family's parts made in simulation come out clean on their machine: nothing cut
/// from the part, nothing of it left, no rapid through material, no tool or holder at the jaws
/// or in the part, every part free of the sheet. (Each of these found a planner bug when it
/// was first run: grooves as wide as the blade, drilled holes' points, a boring bar dragged
/// through a drilled hole, steps at a plate's edge, side 2's share of a long bore.)
#[test]
fn generated_parts_are_made_clean() {
    for (fam, _) in FAMILIES {
        for seed in 0..QUICK {
            let p = generate(fam, seed).unwrap();
            let o = manufacture(&p).unwrap();
            assert!(o.clean, "{}: {:?} (warnings {:?})", p.name, o.problems, o.warnings);
            assert!(!o.programs.is_empty() && o.programs.iter().all(|(_, g)| g.ends_with("%\n")), "{}: programs", p.name);
        }
    }
}

#[test]
#[ignore]
fn print_manufacture() {
    let n: u64 = std::env::var("TP_N").ok().and_then(|s| s.parse().ok()).unwrap_or(5);
    let only = std::env::var("TP_FAM").ok();
    for (fam, _) in FAMILIES {
        if only.as_deref().is_some_and(|o| o != *fam) {
            continue;
        }
        for seed in 0..n {
            let t = std::time::Instant::now();
            let res = generate(fam, seed).and_then(|p| manufacture(&p));
            match res {
                Err(e) => println!("{fam}-{seed}: ERROR {e}"),
                Ok(o) => {
                    println!("{} clean {} {:.1}s problems {:?} warnings {:?}", o.name, o.clean, t.elapsed().as_secs_f64(), o.problems, o.warnings)
                }
            }
        }
    }
}

#[test]
#[ignore]
fn print_one() {
    let fam = std::env::var("TP_FAM").unwrap_or_else(|_| "turned_shaft".into());
    let seed: u64 = std::env::var("TP_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(2);
    match generate(&fam, seed) {
        Ok(p) => {
            println!("{:#}", p.design);
            match manufacture(&p) {
                Ok(o) => println!("{:#}", serde_json::json!({"problems": o.problems, "warnings": o.warnings, "report": o.report})),
                Err(e) => println!("manufacture: {e}"),
            }
        }
        Err(e) => println!("generate: {e}"),
    }
}
