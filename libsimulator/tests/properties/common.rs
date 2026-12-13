// SPDX-License-Identifier: LGPL-3.0-or-later
//! What the property tests share.

use std::{any::Any, sync::mpsc, thread, time::Duration};

use proptest::test_runner::{Config, RngSeed};

/// Seed of the generator, unless `PROPTEST_RNG_SEED` says otherwise.
const SEED: u64 = 0x4a75_5065_6453_696d;

/// Fixed seed and `cases` cases, unless `PROPTEST_RNG_SEED` and `PROPTEST_CASES` say otherwise.
pub fn config(cases: u32) -> Config {
    let mut config = Config::default();
    if std::env::var_os("PROPTEST_CASES").is_none() {
        config.cases = cases;
    }
    if std::env::var_os("PROPTEST_RNG_SEED").is_none() {
        config.rng_seed = RngSeed::Fixed(SEED);
    }
    // The seed is enough to repeat a run, and the files would end up in the repository.
    config.failure_persistence = None;
    config
}

/// Runs `work` on another thread and fails if it panics or takes longer than `seconds`: a hang
/// would otherwise stop the whole run. A thread that does not end keeps running.
pub fn within<T: Send + 'static>(
    seconds: u64,
    work: impl FnOnce() -> T + Send + 'static,
) -> Result<T, String> {
    let (sender, receiver) = mpsc::channel();
    let worker = thread::spawn(move || {
        // The receiver is gone if the time is up.
        sender.send(work()).ok();
    });
    match receiver.recv_timeout(Duration::from_secs(seconds)) {
        Ok(value) => Ok(value),
        Err(mpsc::RecvTimeoutError::Timeout) => Err(format!("no result after {seconds} s")),
        Err(mpsc::RecvTimeoutError::Disconnected) => Err(worker.join().err().map_or_else(
            || "the thread ended without a result".to_owned(),
            |payload| format!("panic: {}", panic_message(&*payload)),
        )),
    }
}

fn panic_message(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<String>()
        .cloned()
        .or_else(|| {
            payload
                .downcast_ref::<&str>()
                .map(|text| (*text).to_owned())
        })
        .unwrap_or_else(|| "(no text)".to_owned())
}
