// SPDX-License-Identifier: LGPL-3.0-or-later
//! Finds out what `jupedsim.get_build_info()` tells.

use std::{env, path::Path, process::Command};

/// What `program` prints, without the end of the line. `None` if it fails or prints nothing.
fn output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    let text = String::from_utf8(output.stdout).ok()?;
    let text = text.trim();
    (output.status.success() && !text.is_empty()).then(|| text.to_owned())
}

fn tell(name: &str, value: Option<String>) {
    let value = value.unwrap_or_else(|| "UNKNOWN".to_owned());
    println!("cargo::rustc-env=JUPEDSIM_{name}={value}");
}

fn main() {
    println!("cargo::rerun-if-changed=build.rs");

    // Only in a checkout: an unpacked source distribution may lie within another repository.
    let is_checkout = Path::new("../.git").exists();
    let git = |arguments: &[&str]| is_checkout.then(|| output("git", arguments)).flatten();
    let describe = [
        "--no-pager",
        "describe",
        "--match=Nevermatch",
        "--tags",
        "--always",
        "--dirty",
    ];
    tell("GIT_COMMIT_HASH", git(&describe));
    tell(
        "GIT_COMMIT_DATE",
        git(&["log", "-1", "--format=%ad", "--date=local"]),
    );
    tell("GIT_BRANCH", git(&["rev-parse", "--abbrev-ref", "HEAD"]));
    // Another commit or branch: both append to the log of HEAD.
    if let Some(log) = git(&["rev-parse", "--git-path", "logs/HEAD"]) {
        println!("cargo::rerun-if-changed={log}");
    }

    let rustc = env::var("RUSTC").unwrap_or_else(|_| "rustc".to_owned());
    let version = output(&rustc, &["--version"]);
    let version = version.and_then(|text| text.split(' ').nth(1).map(str::to_owned));
    tell("COMPILER_VERSION", version);
}
