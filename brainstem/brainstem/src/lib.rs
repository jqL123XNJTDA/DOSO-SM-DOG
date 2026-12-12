pub mod brainstem_grpc;
pub mod fatal_cleanup;
pub mod hot_deploy;
pub mod watchdog;
pub mod zenoh_telemetry;

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use doso_brain::{BrainEngine, GestureCatalog, DEFAULT_GESTURES_DIR, LEGACY_GESTURES_DIR};
use doso_policy::LoadedPolicyPackage;
use tracing::{info, warn};

use crate::hot_deploy::{PersistedSlotBindings, SLOT_BINDINGS_FILE};

/// Preloads the 4 canonical Thunder baseline policy packages (`flat_w5`, `stairs_cts_v39`,
/// `height_th3f11`, `recovery_v89`), any extra hot-persisted packages found in `packages_dir`,
/// and restores persisted slot bindings (if `.doso_slots.json` is present).
pub fn preload_packages(engine: &mut BrainEngine, packages_dir: &Path) -> Result<()> {
    let slot_defaults = [
        ("flat_w5", Some("flat")),
        ("stairs_cts_v39", Some("stairs")),
        ("height_th3f11", Some("height")),
        ("recovery_v89", None),
    ];
    for (dir_name, slot) in slot_defaults {
        let pkg_path = packages_dir.join(dir_name);
        if pkg_path.join("policy.yaml").is_file() {
            let pkg = LoadedPolicyPackage::load_from_dir(&pkg_path).with_context(|| {
                format!("failed loading baseline package {}", pkg_path.display())
            })?;
            let r = engine.register_policy(pkg, slot)?;
            info!(
                policy = %r.name,
                slot = ?slot,
                warmup_us = r.warmup_last_us,
                golden_steps = r.golden_steps_checked,
                golden_max_err = %format!("{:.2e}", r.golden_max_abs_err),
                "preloaded & Golden-verified policy package"
            );
        }
    }
    if let Ok(entries) = std::fs::read_dir(packages_dir) {
        for entry in entries.flatten() {
            let p = entry.path();
            let Some(fname) = p.file_name().and_then(|s| s.to_str()) else {
                continue;
            };
            // Skip hidden staging/backup dirs (e.g. `.foo.prev`, `.foo.tmp.*`) and baseline dirs.
            if fname.starts_with('.')
                || slot_defaults.iter().any(|(d, _)| *d == fname)
                || !p.join("policy.yaml").is_file()
            {
                continue;
            }
            match LoadedPolicyPackage::load_from_dir(&p) {
                Ok(pkg) => {
                    let r = engine.register_policy(pkg, None)?;
                    info!(policy = %r.name, warmup_us = r.warmup_last_us, "loaded extra policy package");
                }
                Err(e) => {
                    warn!(dir = %p.display(), error = %e, "skipped invalid extra policy package")
                }
            }
        }
    }

    // Restore persisted hot-deploy slot bindings & active profile across restarts.
    let slots_file = packages_dir.join(SLOT_BINDINGS_FILE);
    if slots_file.is_file() {
        match std::fs::read_to_string(&slots_file)
            .ok()
            .and_then(|raw| serde_json::from_str::<PersistedSlotBindings>(&raw).ok())
        {
            Some(saved) => {
                for (slot, target) in saved.slots {
                    if let Err(err) = engine.policies.bind_slot(&slot, &target) {
                        warn!(slot = %slot, target = %target, error = %err, "skipped stale persisted slot binding");
                    }
                }
                if !saved.previous_slots.is_empty() {
                    engine.policies.restore_previous_slots(saved.previous_slots);
                }
                if let Some(active) = saved.active_profile {
                    if engine.switch_profile(&active).is_ok() {
                        return Ok(());
                    }
                }
            }
            None => {
                warn!(path = %slots_file.display(), "ignored unreadable persisted slot bindings file")
            }
        }
    }

    if engine.policies.slots().contains_key("flat") {
        let _ = engine.switch_profile("flat");
    }
    Ok(())
}

/// Preloads external sparse-keyframe gestures (`library.json` + optional `index.json`).
///
/// Resolution order:
/// 1. Explicit `library_override` (`THUNDER_GESTURE_LIBRARY`) + optional `catalog_override` (`THUNDER_GESTURE_CATALOG`)
/// 2. Explicit `gestures_dir` (`--gestures-dir` / `DOSO_GESTURES_DIR`)
/// 3. Release-bundled gestures next to the running binary (`<release_root>/data/gestures`, e.g. `/opt/doso/current/data/gestures`)
/// 4. Auto-detected default directories: `/opt/doso/data/gestures`, `./data/gestures`, `/home/sunrise/gesture-library/gestures`
///
/// Missing or corrupt gesture files never block locomotion startup: built-in clips stay active and a warning is logged.
fn release_bundled_gestures_dir() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let bin_dir = exe.parent()?;
    let release_root = bin_dir.parent()?;
    Some(release_root.join("data").join("gestures"))
}

pub fn preload_gestures(
    engine: &mut BrainEngine,
    gestures_dir: Option<&Path>,
    library_override: Option<&Path>,
    catalog_override: Option<&Path>,
) -> usize {
    if let Some(lib_path) = library_override {
        let sibling_index = lib_path
            .parent()
            .map(|p| p.join("index.json"))
            .filter(|p| p.is_file());
        let catalog_path = catalog_override.or(sibling_index.as_deref());
        match engine.gestures.load_from_paths(lib_path, catalog_path) {
            Ok(count) => {
                info!(
                    count,
                    library = %lib_path.display(),
                    catalog = ?catalog_path.map(|p| p.display().to_string()),
                    "preloaded external gesture library"
                );
                return count;
            }
            Err(err) => {
                warn!(
                    library = %lib_path.display(),
                    error = %err,
                    "failed loading explicit gesture library; keeping built-in gestures"
                );
                return engine.gestures.listed_clips().len();
            }
        }
    }

    if let Some(dir) = gestures_dir {
        match engine.gestures.load_from_dir(dir) {
            Ok(count) => {
                info!(
                    count,
                    dir = %dir.display(),
                    "preloaded external gesture library"
                );
                return count;
            }
            Err(err) => {
                warn!(
                    dir = %dir.display(),
                    error = %err,
                    "failed loading DOSO_GESTURES_DIR; falling back to auto-detected gesture directories"
                );
            }
        }
    }

    let mut candidates: Vec<PathBuf> = Vec::with_capacity(4);
    if let Some(bundled) = release_bundled_gestures_dir() {
        candidates.push(bundled);
    }
    candidates.push(PathBuf::from(DEFAULT_GESTURES_DIR));
    candidates.push(PathBuf::from("data/gestures"));
    candidates.push(PathBuf::from(LEGACY_GESTURES_DIR));

    for candidate in &candidates {
        if gestures_dir.is_some_and(|tried| tried == candidate.as_path()) {
            continue;
        }
        if GestureCatalog::resolve_dir_paths(candidate).is_some() {
            match engine.gestures.load_from_dir(candidate) {
                Ok(count) => {
                    info!(
                        count,
                        dir = %candidate.display(),
                        "preloaded external gesture library (auto-detected)"
                    );
                    return count;
                }
                Err(err) => {
                    warn!(
                        dir = %candidate.display(),
                        error = %err,
                        "failed loading auto-detected gesture library; trying next candidate"
                    );
                }
            }
        }
    }

    info!(
        count = engine.gestures.listed_clips().len(),
        "no external gesture library found; using built-in gestures"
    );
    engine.gestures.listed_clips().len()
}

#[cfg(test)]
mod tests {
    use super::*;
    use doso_hal::BenchNullHal;
    use doso_safety::SafetyConfig;

    #[test]
    fn preload_packages_binds_height_slot_to_th3f11_without_legacy_v2() {
        let packages_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .join("models")
            .join("packages");
        let mut engine =
            BrainEngine::new(Box::new(BenchNullHal::new(false)), SafetyConfig::default());
        preload_packages(&mut engine, &packages_dir).expect("preload_packages must succeed");

        assert_eq!(
            engine.policies.slots().get("height").map(String::as_str),
            Some("height_th3f11")
        );
        assert!(
            !engine
                .policies
                .locomotion_names()
                .iter()
                .any(|n| n == "single_frame_height_v2"),
            "legacy single_frame_height_v2 must be removed"
        );

        engine.switch_profile("height").expect("switch to height");
        assert_eq!(engine.policies.active_name(), "height_th3f11");
        engine
            .set_body_height(0.15)
            .expect("0.15m floor must be accepted");
        engine
            .set_body_height(0.44057)
            .expect("0.44057m ceiling must be accepted");
        assert!(
            engine.set_body_height(0.10).is_err(),
            "0.10m must be rejected under conservative 0.15m floor"
        );
        assert!(
            engine.set_body_height(0.50).is_err(),
            "0.50m must be rejected above 0.44057m ceiling"
        );
    }
}
