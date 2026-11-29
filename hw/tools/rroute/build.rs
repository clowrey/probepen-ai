use std::env;
use std::path::PathBuf;
use std::process::Command;

fn find_nvcc() -> PathBuf {
    if let Ok(cuda_home) = env::var("CUDA_HOME") {
        let p = PathBuf::from(cuda_home).join("bin").join("nvcc");
        if p.exists() {
            return p;
        }
    }
    if let Ok(home) = env::var("HOME") {
        let p = PathBuf::from(home).join(".local/cuda/bin/nvcc");
        if p.exists() {
            return p;
        }
    }
    PathBuf::from("nvcc")
}

fn main() {
    println!("cargo:rerun-if-changed=kernels/rroute_kernels.cu");
    println!("cargo:rerun-if-env-changed=CUDA_HOME");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let ptx_path = out_dir.join("rroute_kernels.ptx");
    let nvcc = find_nvcc();

    let status = Command::new(&nvcc)
        .args([
            "-ptx",
            "-arch=compute_120",
            "-O3",
            "--use_fast_math",
            "-lineinfo",
            "kernels/rroute_kernels.cu",
            "-o",
        ])
        .arg(&ptx_path)
        .status()
        .unwrap_or_else(|e| panic!("Failed to launch nvcc ({:?}): {}", nvcc, e));

    assert!(
        status.success(),
        "nvcc failed compiling kernels/rroute_kernels.cu (exit: {})",
        status
    );
}
