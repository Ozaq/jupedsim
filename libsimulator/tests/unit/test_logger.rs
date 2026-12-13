// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite.
use std::sync::{Arc, Mutex};

use simulator::{
    kernel::Vector,
    log_debug, log_error, log_info, log_warning,
    logger::{self, Level},
};

/// One test for everything, because the callbacks are shared by the whole process. Only messages
/// of this test are looked at.
#[test]
fn messages_go_to_the_callback_of_their_level() {
    let messages = Arc::new(Mutex::new(Vec::new()));
    let collect = |level: Level| {
        let messages = Arc::clone(&messages);
        logger::set_callback(level, move |message: &str| {
            messages.lock().unwrap().push((level, message.to_owned()));
        });
    };
    let taken = || {
        let mut messages = messages.lock().unwrap();
        messages.retain(|(_, message)| message.contains("LoggerTest") || message.contains("1e-40"));
        std::mem::take(&mut *messages)
    };

    for level in [Level::Debug, Level::Info, Level::Warning, Level::Error] {
        collect(level);
    }
    log_debug!("LoggerTest {}", 1);
    log_info!("LoggerTest");
    log_warning!("LoggerTest");
    log_error!("LoggerTest {:?}", "x");
    assert_eq!(
        taken(),
        [
            (Level::Debug, "LoggerTest 1".to_owned()),
            (Level::Info, "LoggerTest".to_owned()),
            (Level::Warning, "LoggerTest".to_owned()),
            (Level::Error, "LoggerTest \"x\"".to_owned()),
        ]
    );

    logger::clear_callback(Level::Info);
    log_info!("LoggerTest dropped");
    assert_eq!(taken(), []);

    let unchanged = Vector::new(1.0, 2.0).guarded_division(1e-40);
    assert_eq!(unchanged, Vector::new(1.0, 2.0));
    assert_eq!(
        taken(),
        [(
            Level::Warning,
            "Vector::guarded_division dividend 1e-40 is too small. Using 1 instead.".to_owned()
        )]
    );

    // A callback may log and change the callbacks.
    logger::set_callback(Level::Error, |_| {
        logger::clear_callback(Level::Error);
        log_warning!("LoggerTest nested");
    });
    log_error!("LoggerTest");
    assert_eq!(taken(), [(Level::Warning, "LoggerTest nested".to_owned())]);

    logger::clear_all_callbacks();
    log_error!("LoggerTest");
    log_warning!("LoggerTest");
    assert_eq!(taken(), []);
}
