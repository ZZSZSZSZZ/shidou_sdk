use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn python_candidates() -> Vec<(String, Vec<String>)> {
    let mut candidates: Vec<(String, Vec<String>)> = Vec::new();
    if let Ok(explicit) = env::var("SHIDOU_PYTHON") {
        if !explicit.trim().is_empty() {
            candidates.push((explicit, Vec::new()));
        }
    }
    if let Ok(explicit) = env::var("PYTHON") {
        if !explicit.trim().is_empty() {
            candidates.push((explicit, Vec::new()));
        }
    }
    candidates.push(("python3".to_string(), Vec::new()));
    candidates.push(("python".to_string(), Vec::new()));
    if cfg!(windows) {
        candidates.push(("py".to_string(), vec!["-3".to_string()]));
    }
    candidates
}

fn probe_python(program: &str, prefix: &[String]) -> bool {
    let result = Command::new(program)
        .args(prefix)
        .arg("-c")
        .arg("import yaml, sys; print(sys.version_info[0])")
        .output();
    match result {
        Ok(output) => output.status.success(),
        Err(_) => false,
    }
}

fn find_python() -> (String, Vec<String>) {
    let explicit = env::var("SHIDOU_PYTHON").ok().filter(|v| !v.trim().is_empty());
    for (program, prefix) in python_candidates() {
        if probe_python(&program, &prefix) {
            return (program, prefix);
        }
    }
    let detail = match explicit {
        Some(value) => format!("SHIDOU_PYTHON={value:?} is not a usable Python 3 with PyYAML"),
        None => "no Python 3 interpreter with PyYAML was found".to_string(),
    };
    panic!(
        "{detail}; install PyYAML or set SHIDOU_PYTHON to a suitable interpreter"
    );
}

fn emit_rerun_for_dir(path: &Path, extension: &str) {
    println!("cargo:rerun-if-changed={}", path.display());
    let entries = match fs::read_dir(path) {
        Ok(entries) => entries,
        Err(_) => return,
    };
    let mut files: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter(|entry| entry.extension().and_then(|ext| ext.to_str()) == Some(extension))
        .collect();
    files.sort();
    for file in files {
        println!("cargo:rerun-if-changed={}", file.display());
    }
}

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let spec_root = manifest_dir
        .parent()
        .expect("spec crate must live directly under spec/")
        .to_path_buf();
    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));

    println!("cargo:rerun-if-env-changed=SHIDOU_PYTHON");
    println!("cargo:rerun-if-env-changed=PYTHON");
    println!("cargo:rerun-if-changed=build.rs");
    println!(
        "cargo:rerun-if-changed={}",
        spec_root.join("VERSION").display()
    );
    emit_rerun_for_dir(&spec_root.join("proto"), "proto");
    emit_rerun_for_dir(&spec_root.join("proto").join("shidou").join("v1"), "proto");
    emit_rerun_for_dir(&spec_root.join("registry"), "yaml");
    emit_rerun_for_dir(&spec_root.join("scripts"), "py");

    let (python, prefix) = find_python();
    let generator = spec_root.join("scripts").join("gen_contracts.py");
    let status = Command::new(&python)
        .args(&prefix)
        .arg(&generator)
        .arg("--root")
        .arg(&spec_root)
        .arg("--out")
        .arg(&out_dir)
        .arg("--lang")
        .arg("rust")
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .status()
        .unwrap_or_else(|error| {
            panic!("failed to launch {python} for contract code generation: {error}")
        });
    if !status.success() {
        panic!(
            "contract code generation failed with exit status {status} (python: {python})"
        );
    }
}
