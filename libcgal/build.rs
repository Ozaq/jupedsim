// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compiles the bridge and the C++ over CGAL.
//!
//! Topics: `src/<topic>.rs` holds the bridge module and the Rust API, `src/<topic>.hpp` and
//! `src/<topic>.cpp` the C++. A new topic is added to `TOPICS` and declared in `lib.rs`.

use std::{
    env, fs,
    path::{Path, PathBuf},
};

const TOPICS: &[&str] = &[
    "edge_clearance",
    "mesh_processing",
    "polygon",
    "predicates",
    "shortest_path",
    "surface",
    "triangulation",
    "visibility",
];

/// Headers shared by several topics.
const COMMON_HEADERS: &[&str] = &["kernels", "rings"];

const BUILDING_FROM_SOURCE: &str = "\
Building JuPedSim from source failed. The output above names the missing prerequisite and
how to install it. If you only want to use JuPedSim, install a prebuilt wheel instead:
    pip install --only-binary=jupedsim jupedsim
Building from source: https://github.com/PedestrianDynamics/jupedsim#building-from-source";

fn main() {
    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("set by cargo"));
    let third_party = manifest_dir
        .parent()
        .expect("the crate lies in the repository")
        .join("third-party");

    let cgal_dirs = cgal_include_dirs(&third_party.join("cgal"));
    let boost_dir = third_party.join("boost-1.91.0/include");
    if !cgal_dirs
        .iter()
        .any(|dir| dir.join("CGAL/version.h").is_file())
    {
        panic!(
            "The CGAL headers are missing. In a git checkout, run `git submodule update --init`.\n{BUILDING_FROM_SOURCE}"
        );
    }
    if !boost_dir.join("boost/version.hpp").is_file() {
        panic!(
            "The Boost headers are missing: {} does not exist.\n{BUILDING_FROM_SOURCE}",
            boost_dir.display()
        );
    }

    let bridges = TOPICS.iter().map(|topic| format!("src/{topic}.rs"));
    let sources = TOPICS.iter().map(|topic| format!("src/{topic}.cpp"));
    let mut build = cxx_build::bridges(bridges);
    build.files(sources).std("c++20").warnings(false);
    for dir in &cgal_dirs {
        system_include(&mut build, dir);
    }
    system_include(&mut build, &boost_dir);

    // As in the reference build. The numbers must not depend on the Cargo profile, and an
    // unoptimised CGAL is unusably slow, so the glue is always optimised and without assertions.
    build
        .opt_level(3)
        .define("NDEBUG", None)
        .define("CGAL_DISABLE_GMP", "1");
    let compiler = build.get_compiler();
    if compiler.is_like_msvc() {
        for flag in ["/fp:strict", "/fp:except-", "/bigobj", "/EHsc"] {
            build.flag(flag);
        }
    } else {
        build.flag("-ffp-contract=off");
        if compiler.is_like_gnu() && !compiler.is_like_clang() {
            build.flag("-frounding-math");
        }
    }
    if let Err(error) = build.try_compile("jupedsim_cgal_glue") {
        panic!("{error}\n{BUILDING_FROM_SOURCE}");
    }

    println!("cargo::rerun-if-changed=build.rs");
    for topic in TOPICS {
        for extension in ["rs", "hpp", "cpp"] {
            println!("cargo::rerun-if-changed=src/{topic}.{extension}");
        }
    }
    for header in COMMON_HEADERS {
        println!("cargo::rerun-if-changed=src/{header}.hpp");
    }
}

/// CGAL is vendored as a git checkout, where every package has its own include directory. Empty
/// if the submodule is not checked out.
fn cgal_include_dirs(cgal: &Path) -> Vec<PathBuf> {
    let entries = fs::read_dir(cgal).into_iter().flatten();
    let mut dirs: Vec<PathBuf> = entries
        .map(|entry| entry.expect("readable directory").path().join("include"))
        .filter(|dir| dir.is_dir())
        .collect();
    dirs.sort();
    dirs
}

/// Warnings in third-party headers are not ours.
fn system_include(build: &mut cc::Build, dir: &Path) {
    if build.get_compiler().is_like_msvc() {
        build.include(dir);
    } else {
        build.flag("-isystem").flag(dir);
    }
}
