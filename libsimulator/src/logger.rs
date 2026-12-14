// SPDX-License-Identifier: LGPL-3.0-or-later
//! Messages to the user, handed to callbacks.
//!
//! There is one callback per level for the whole process. Without one, messages of that level are
//! dropped. Log with the macros [`log_debug!`](crate::log_debug), [`log_info!`](crate::log_info),
//! [`log_warning!`](crate::log_warning) and [`log_error!`](crate::log_error).
//!
//! A callback may fail, e.g. raise an exception if it is written in Python. Whoever logs passes that
//! on, so that a simulation step fails with the error of the callback.

use std::{
    cell::RefCell,
    fmt,
    panic::{AssertUnwindSafe, catch_unwind, resume_unwind},
    sync::{Arc, PoisonError, RwLock},
};

use crate::error::Result;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Debug,
    Info,
    Warning,
    Error,
}

pub type LogCallback = dyn Fn(&str) -> Result<()> + Send + Sync;

/// The callbacks, indexed by [`Level`].
static CALLBACKS: RwLock<[Option<Arc<LogCallback>>; 4]> = RwLock::new([const { None }; 4]);

fn replace_callback(level: Level, callback: Option<Arc<LogCallback>>) {
    // A poisoned lock does not matter: the callbacks are always in a valid state.
    let mut callbacks = CALLBACKS.write().unwrap_or_else(PoisonError::into_inner);
    let previous = std::mem::replace(&mut callbacks[level as usize], callback);
    // Dropping the callback may run foreign code, which may log.
    drop(callbacks);
    drop(previous);
}

/// Hands the messages of `level` to `callback` from now on, instead of to the previous one.
pub fn set_callback(level: Level, callback: impl Fn(&str) -> Result<()> + Send + Sync + 'static) {
    replace_callback(level, Some(Arc::new(callback)));
}

/// Drops the messages of `level` from now on.
pub fn clear_callback(level: Level) {
    replace_callback(level, None);
}

pub fn clear_all_callbacks() {
    for level in [Level::Debug, Level::Info, Level::Warning, Level::Error] {
        clear_callback(level);
    }
}

/// A message that [`capture`] kept back.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    level: Level,
    text: String,
}

impl Message {
    /// Hands the message on, as if it was logged now.
    pub fn log(&self) -> Result<()> {
        log(self.level, format_args!("{}", self.text))
    }
}

thread_local! {
    /// The messages this thread keeps back; `None` unless it runs [`capture`].
    static CAPTURED: RefCell<Option<Vec<Message>>> = const { RefCell::new(None) };
}

/// Runs `f` and returns, with its result, what it logged on this thread, instead of handing that to the
/// callbacks. Agents stepped by several threads log like this: their messages are handed on
/// afterwards, in the order of the agents and by the thread that called the simulator.
///
/// Keeps every message, also if its level has no callback: a callback may set others. If `f` panics, the
/// messages are lost.
pub fn capture<R>(f: impl FnOnce() -> R) -> (R, Vec<Message>) {
    let outer = CAPTURED.replace(Some(Vec::new()));
    let result = catch_unwind(AssertUnwindSafe(f));
    let captured = CAPTURED.replace(outer);
    let result = result.unwrap_or_else(|panic| resume_unwind(panic));
    (result, captured.unwrap_or_default())
}

/// Whether the thread runs [`capture`].
pub fn is_capturing() -> bool {
    CAPTURED.with_borrow(Option::is_some)
}

/// Hands a message to the callback of `level`, and fails if that does. Use the macros instead.
pub fn log(level: Level, message: fmt::Arguments<'_>) -> Result<()> {
    if is_capturing() {
        let text = message.to_string();
        CAPTURED.with_borrow_mut(|captured| {
            captured
                .get_or_insert_default()
                .push(Message { level, text })
        });
        return Ok(());
    }
    // The lock is released before the call: the callback may log or change the callbacks.
    let callback = CALLBACKS.read().unwrap_or_else(PoisonError::into_inner)[level as usize].clone();
    callback.map_or(Ok(()), |callback| callback(&message.to_string()))
}

/// Logs a message for developers. Takes the arguments of `format!` and returns the `Result` of the
/// callback.
#[macro_export]
macro_rules! log_debug {
    ($($argument:tt)*) => {
        $crate::logger::log($crate::logger::Level::Debug, ::std::format_args!($($argument)*))
    };
}

/// Logs an information. Takes the arguments of `format!` and returns the `Result` of the
/// callback.
#[macro_export]
macro_rules! log_info {
    ($($argument:tt)*) => {
        $crate::logger::log($crate::logger::Level::Info, ::std::format_args!($($argument)*))
    };
}

/// Logs a warning. Takes the arguments of `format!` and returns the `Result` of the
/// callback.
#[macro_export]
macro_rules! log_warning {
    ($($argument:tt)*) => {
        $crate::logger::log($crate::logger::Level::Warning, ::std::format_args!($($argument)*))
    };
}

/// Logs an error. Takes the arguments of `format!` and returns the `Result` of the
/// callback.
#[macro_export]
macro_rules! log_error {
    ($($argument:tt)*) => {
        $crate::logger::log($crate::logger::Level::Error, ::std::format_args!($($argument)*))
    };
}
