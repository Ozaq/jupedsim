// SPDX-License-Identifier: LGPL-3.0-or-later
//! Traces of what the simulator does, in the Perfetto format.
//!
//! There is one profiler per process. Recording an event costs next to nothing while it is
//! disabled: one relaxed atomic load.
//!
//! The trace is kept in memory and written when it is dumped, as a `perfetto.protos.Trace`
//! (`TracePacket`, `TrackEvent`, `TrackDescriptor`) that Perfetto's trace processor and UI read.
//! Every thread that records an event gets a track below the process track, events nest as slices.

use std::{
    borrow::Cow,
    cell::Cell,
    fs,
    marker::PhantomData,
    path::{Path, PathBuf},
    sync::{
        Mutex, MutexGuard, OnceLock, PoisonError,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Instant,
};

use crate::log_error;

/// Where an event comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Category {
    /// "C++": the simulator core. The name stays, so that traces stay comparable.
    Core,
    /// "Python"
    Python,
}

impl Category {
    fn name(self) -> &'static str {
        match self {
            Self::Core => "C++",
            Self::Python => "Python",
        }
    }
}

/// Whether a session is running. Checked first by every event, so that disabled tracing is cheap.
static ENABLED: AtomicBool = AtomicBool::new(false);
static SESSION: Mutex<Option<Session>> = Mutex::new(None);
/// Sessions are numbered, so that events and guards of a finished session are not mixed up with
/// the ones of the next.
static LAST_SESSION_ID: AtomicU64 = AtomicU64::new(0);
static EPOCH: OnceLock<Instant> = OnceLock::new();

/// What a thread knows about its place in the current session.
#[derive(Clone, Copy, Default)]
struct Local {
    /// The session `thread` and `depth` belong to; 0 for none.
    session: u64,
    thread: u32,
    /// Number of events begun and not yet ended.
    depth: u32,
}

thread_local! {
    static LOCAL: Cell<Local> = const { Cell::new(Local { session: 0, thread: 0, depth: 0 }) };
}

enum Kind {
    Begin(Category, Cow<'static, str>),
    End,
}

struct RawEvent {
    /// Nanoseconds since [`EPOCH`].
    timestamp: u64,
    thread: u32,
    kind: Kind,
}

struct Session {
    id: u64,
    /// Names of the threads that recorded events, by thread index.
    thread_names: Vec<String>,
    events: Vec<RawEvent>,
}

fn lock_session() -> MutexGuard<'static, Option<Session>> {
    // A panic never leaves the session in an invalid state.
    SESSION.lock().unwrap_or_else(PoisonError::into_inner)
}

fn now() -> u64 {
    let nanoseconds = EPOCH.get_or_init(Instant::now).elapsed().as_nanos();
    u64::try_from(nanoseconds).unwrap_or(u64::MAX)
}

impl Session {
    fn push(&mut self, thread: u32, kind: Kind) {
        // The timestamp is taken under the lock, so that events are ordered per thread.
        self.events.push(RawEvent {
            timestamp: now(),
            thread,
            kind,
        });
    }

    /// The state of the calling thread in this session; registers it if it is new to it.
    fn local(&mut self) -> Local {
        let local = LOCAL.get();
        if local.session == self.id {
            return local;
        }
        let thread = u32::try_from(self.thread_names.len()).unwrap_or(u32::MAX);
        let current = std::thread::current();
        self.thread_names.push(
            current
                .name()
                .map_or_else(|| format!("thread-{thread}"), str::to_owned),
        );
        Local {
            session: self.id,
            thread,
            depth: 0,
        }
    }
}

/// Starts a tracing session that records into memory. Does nothing if tracing is already enabled.
pub fn enable() {
    let mut session = lock_session();
    if session.is_some() {
        return;
    }
    EPOCH.get_or_init(Instant::now);
    *session = Some(Session {
        id: LAST_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1,
        thread_names: Vec::new(),
        events: Vec::new(),
    });
    ENABLED.store(true, Ordering::Release);
}

/// Ends the tracing session and discards its trace.
pub fn disable() {
    ENABLED.store(false, Ordering::Release);
    lock_session().take();
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

/// Ends the tracing session and saves its trace to `filename`, replacing a file of that name. Does
/// nothing if there is no session. An empty `filename` discards the trace, like [`disable`]. If the
/// trace cannot be saved it is lost, and that is logged as an error: "Failed to save Perfetto
/// trace to: {filename}".
pub fn dump_and_reset(filename: &str) {
    ENABLED.store(false, Ordering::Release);
    let Some(session) = lock_session().take() else {
        return;
    };
    if filename.is_empty() {
        return;
    }
    if write_file(Path::new(filename), &encode(&session)).is_err() {
        log_error!("Failed to save Perfetto trace to: {filename}");
    }
}

/// Writes next to the destination first, so that a failure leaves an existing file as it was.
fn write_file(path: &Path, content: &[u8]) -> std::io::Result<()> {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(format!(".{}.tmp", std::process::id()));
    let temporary = PathBuf::from(temporary);
    let result = fs::write(&temporary, content).and_then(|()| fs::rename(&temporary, path));
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

/// Records the beginning of an event. Returns the session it was recorded in.
fn begin(category: Category, name: Cow<'static, str>) -> Option<u64> {
    if !is_enabled() {
        return None;
    }
    let mut guard = lock_session();
    let session = guard.as_mut()?;
    let mut local = session.local();
    session.push(local.thread, Kind::Begin(category, name));
    local.depth += 1;
    LOCAL.set(local);
    Some(session.id)
}

/// Records the end of the last event begun on the calling thread; if `only_session` is given, only
/// if it began in that session.
fn end(only_session: Option<u64>) {
    if !is_enabled() {
        return;
    }
    let mut guard = lock_session();
    let Some(session) = guard.as_mut() else {
        return;
    };
    if only_session.is_some_and(|id| id != session.id) {
        return;
    }
    let mut local = LOCAL.get();
    // Nothing to end that began in this session.
    if local.session != session.id || local.depth == 0 {
        return;
    }
    session.push(local.thread, Kind::End);
    local.depth -= 1;
    LOCAL.set(local);
}

/// Begins an event on the calling thread. It lasts until the matching [`end_event`]; events nest.
pub fn begin_event(category: Category, name: &str) {
    if is_enabled() {
        begin(category, Cow::Owned(name.to_owned()));
    }
}

/// Ends the last event begun on the calling thread. Does nothing if there is none.
pub fn end_event(_category: Category) {
    end(None);
}

/// Ends its event when it goes out of scope, see [`event`].
#[must_use]
pub struct EventGuard {
    /// The session the event began in, `None` if tracing was disabled by then.
    session: Option<u64>,
    /// Events belong to the thread they began on.
    not_send: PhantomData<*const ()>,
}

impl Drop for EventGuard {
    fn drop(&mut self) {
        if self.session.is_some() {
            end(self.session);
        }
    }
}

/// An event of the simulator core that lasts until the guard returned goes out of scope.
pub fn event(name: &'static str) -> EventGuard {
    EventGuard {
        session: begin(Category::Core, Cow::Borrowed(name)),
        not_send: PhantomData,
    }
}

// Perfetto protobuf. Field numbers of perfetto/trace/perfetto_trace.proto.

const WIRE_VARINT: u32 = 0;
const WIRE_LEN: u32 = 2;

const TRACE_PACKET: u32 = 1;

const PACKET_TIMESTAMP: u32 = 8;
const PACKET_TRUSTED_PACKET_SEQUENCE_ID: u32 = 10;
const PACKET_TRACK_EVENT: u32 = 11;
const PACKET_SEQUENCE_FLAGS: u32 = 13;
const PACKET_TRACK_DESCRIPTOR: u32 = 60;
const SEQ_INCREMENTAL_STATE_CLEARED: u64 = 1;
const SEQ_NEEDS_INCREMENTAL_STATE: u64 = 2;

const TRACK_EVENT_TYPE: u32 = 9;
const TRACK_EVENT_TRACK_UUID: u32 = 11;
const TRACK_EVENT_CATEGORIES: u32 = 22;
const TRACK_EVENT_NAME: u32 = 23;
const TYPE_SLICE_BEGIN: u64 = 1;
const TYPE_SLICE_END: u64 = 2;

const TRACK_DESCRIPTOR_UUID: u32 = 1;
const TRACK_DESCRIPTOR_PROCESS: u32 = 3;
const TRACK_DESCRIPTOR_THREAD: u32 = 4;
const TRACK_DESCRIPTOR_PARENT_UUID: u32 = 5;

const PROCESS_PID: u32 = 1;
const PROCESS_NAME: u32 = 6;

const THREAD_PID: u32 = 1;
const THREAD_TID: u32 = 2;
const THREAD_NAME: u32 = 5;

/// All packets of a trace belong to one sequence.
const SEQUENCE_ID: u64 = 1;

fn put_varint(buffer: &mut Vec<u8>, mut value: u64) {
    while value >= 0x80 {
        buffer.push((value & 0x7f) as u8 | 0x80);
        value >>= 7;
    }
    buffer.push(value as u8);
}

fn put_tag(buffer: &mut Vec<u8>, field: u32, wire_type: u32) {
    put_varint(buffer, u64::from(field << 3 | wire_type));
}

fn put_uint(buffer: &mut Vec<u8>, field: u32, value: u64) {
    put_tag(buffer, field, WIRE_VARINT);
    put_varint(buffer, value);
}

fn put_bytes(buffer: &mut Vec<u8>, field: u32, value: &[u8]) {
    put_tag(buffer, field, WIRE_LEN);
    put_varint(buffer, value.len() as u64);
    buffer.extend_from_slice(value);
}

fn put_string(buffer: &mut Vec<u8>, field: u32, value: &str) {
    put_bytes(buffer, field, value.as_bytes());
}

/// A message as the field of another, built by `fill`.
fn put_message(buffer: &mut Vec<u8>, field: u32, fill: impl FnOnce(&mut Vec<u8>)) {
    let mut message = Vec::new();
    fill(&mut message);
    put_bytes(buffer, field, &message);
}

/// A `TracePacket` of the trace, built by `fill`.
fn put_packet(trace: &mut Vec<u8>, fill: impl FnOnce(&mut Vec<u8>)) {
    put_message(trace, TRACE_PACKET, |packet| {
        fill(packet);
        put_uint(packet, PACKET_TRUSTED_PACKET_SEQUENCE_ID, SEQUENCE_ID);
    });
}

fn process_name() -> String {
    std::env::current_exe()
        .ok()
        .and_then(|path| {
            path.file_name()
                .map(|name| name.to_string_lossy().into_owned())
        })
        .unwrap_or_else(|| "jupedsim".to_owned())
}

fn encode(session: &Session) -> Vec<u8> {
    let pid = u64::from(std::process::id());
    // Unique within the trace: the process has index 0, thread `i` has `i + 1`.
    let track_uuid = |index: u64| session.id << 32 | index;
    let process_uuid = track_uuid(0);
    let mut trace = Vec::new();

    put_packet(&mut trace, |packet| {
        put_uint(packet, PACKET_SEQUENCE_FLAGS, SEQ_INCREMENTAL_STATE_CLEARED);
        put_message(packet, PACKET_TRACK_DESCRIPTOR, |descriptor| {
            put_uint(descriptor, TRACK_DESCRIPTOR_UUID, process_uuid);
            put_message(descriptor, TRACK_DESCRIPTOR_PROCESS, |process| {
                put_uint(process, PROCESS_PID, pid);
                put_string(process, PROCESS_NAME, &process_name());
            });
        });
    });
    for (index, name) in (1..).zip(&session.thread_names) {
        put_packet(&mut trace, |packet| {
            put_message(packet, PACKET_TRACK_DESCRIPTOR, |descriptor| {
                put_uint(descriptor, TRACK_DESCRIPTOR_UUID, track_uuid(index));
                put_uint(descriptor, TRACK_DESCRIPTOR_PARENT_UUID, process_uuid);
                put_message(descriptor, TRACK_DESCRIPTOR_THREAD, |thread| {
                    put_uint(thread, THREAD_PID, pid);
                    // There is no portable way to ask for the id the OS gave the thread.
                    put_uint(thread, THREAD_TID, pid + index);
                    put_string(thread, THREAD_NAME, name);
                });
            });
        });
    }
    for event in &session.events {
        put_packet(&mut trace, |packet| {
            put_uint(packet, PACKET_TIMESTAMP, event.timestamp);
            put_uint(packet, PACKET_SEQUENCE_FLAGS, SEQ_NEEDS_INCREMENTAL_STATE);
            put_message(packet, PACKET_TRACK_EVENT, |track_event| {
                let track = track_uuid(u64::from(event.thread) + 1);
                match &event.kind {
                    Kind::Begin(category, name) => {
                        put_uint(track_event, TRACK_EVENT_TYPE, TYPE_SLICE_BEGIN);
                        put_uint(track_event, TRACK_EVENT_TRACK_UUID, track);
                        put_string(track_event, TRACK_EVENT_CATEGORIES, category.name());
                        put_string(track_event, TRACK_EVENT_NAME, name);
                    }
                    Kind::End => {
                        put_uint(track_event, TRACK_EVENT_TYPE, TYPE_SLICE_END);
                        put_uint(track_event, TRACK_EVENT_TRACK_UUID, track);
                    }
                }
            });
        });
    }
    trace
}

/// Tracing is global, the tests that use it take turns. Starts with tracing disabled.
#[cfg(test)]
pub(crate) fn exclusive() -> MutexGuard<'static, ()> {
    static TEST_LOCK: Mutex<()> = Mutex::new(());
    let guard = TEST_LOCK.lock().unwrap_or_else(PoisonError::into_inner);
    disable();
    guard
}

#[cfg(test)]
mod tests {
    use std::{
        collections::HashMap,
        sync::{Arc, Mutex},
    };

    use super::*;
    use crate::logger::{self, Level};

    use super::exclusive;

    // A reader of the protobuf wire format, independent of the writer.

    enum Value<'a> {
        Varint(u64),
        Bytes(&'a [u8]),
    }

    fn read_varint(bytes: &mut &[u8]) -> u64 {
        let mut value = 0;
        let mut shift = 0;
        loop {
            let (&byte, rest) = bytes.split_first().expect("truncated varint");
            *bytes = rest;
            value |= u64::from(byte & 0x7f) << shift;
            if byte & 0x80 == 0 {
                return value;
            }
            shift += 7;
        }
    }

    fn fields(mut bytes: &[u8]) -> Vec<(u32, Value<'_>)> {
        let mut fields = Vec::new();
        while !bytes.is_empty() {
            let tag = read_varint(&mut bytes);
            let field = (tag >> 3) as u32;
            match tag & 7 {
                0 => fields.push((field, Value::Varint(read_varint(&mut bytes)))),
                2 => {
                    let length = read_varint(&mut bytes) as usize;
                    let (content, rest) = bytes.split_at(length);
                    bytes = rest;
                    fields.push((field, Value::Bytes(content)));
                }
                wire_type => panic!("unexpected wire type {wire_type}"),
            }
        }
        fields
    }

    fn varint(fields: &[(u32, Value)], number: u32) -> Option<u64> {
        fields.iter().find_map(|(field, value)| match value {
            Value::Varint(v) if *field == number => Some(*v),
            _ => None,
        })
    }

    fn bytes<'a>(fields: &[(u32, Value<'a>)], number: u32) -> Option<&'a [u8]> {
        fields.iter().find_map(|(field, value)| match value {
            Value::Bytes(v) if *field == number => Some(*v),
            _ => None,
        })
    }

    fn string(fields: &[(u32, Value)], number: u32) -> Option<String> {
        bytes(fields, number).map(|b| String::from_utf8(b.to_vec()).expect("utf-8"))
    }

    #[derive(Debug, PartialEq)]
    enum Decoded {
        Begin { category: String, name: String },
        End,
    }

    #[derive(Default)]
    struct DecodedTrace {
        process: Option<(u64, String)>,
        /// Track uuid to (parent uuid, tid, name).
        threads: HashMap<u64, (u64, u64, String)>,
        /// (timestamp, track uuid, event), in file order.
        events: Vec<(u64, u64, Decoded)>,
    }

    fn decode(trace: &[u8]) -> DecodedTrace {
        let mut decoded = DecodedTrace::default();
        for (field, packet) in fields(trace) {
            assert_eq!(field, TRACE_PACKET);
            let Value::Bytes(packet) = packet else {
                panic!("packet")
            };
            let packet = fields(packet);
            assert_eq!(varint(&packet, PACKET_TRUSTED_PACKET_SEQUENCE_ID), Some(1));
            if let Some(descriptor) = bytes(&packet, PACKET_TRACK_DESCRIPTOR) {
                let descriptor = fields(descriptor);
                let uuid = varint(&descriptor, TRACK_DESCRIPTOR_UUID).expect("uuid");
                if let Some(process) = bytes(&descriptor, TRACK_DESCRIPTOR_PROCESS) {
                    let process = fields(process);
                    decoded.process = Some((
                        varint(&process, PROCESS_PID).expect("pid"),
                        string(&process, PROCESS_NAME).expect("process name"),
                    ));
                } else {
                    let thread =
                        fields(bytes(&descriptor, TRACK_DESCRIPTOR_THREAD).expect("thread"));
                    decoded.threads.insert(
                        uuid,
                        (
                            varint(&descriptor, TRACK_DESCRIPTOR_PARENT_UUID).expect("parent"),
                            varint(&thread, THREAD_TID).expect("tid"),
                            string(&thread, THREAD_NAME).expect("thread name"),
                        ),
                    );
                }
            } else {
                let timestamp = varint(&packet, PACKET_TIMESTAMP).expect("timestamp");
                let event = fields(bytes(&packet, PACKET_TRACK_EVENT).expect("track event"));
                let track = varint(&event, TRACK_EVENT_TRACK_UUID).expect("track");
                let event = match varint(&event, TRACK_EVENT_TYPE) {
                    Some(TYPE_SLICE_BEGIN) => Decoded::Begin {
                        category: string(&event, TRACK_EVENT_CATEGORIES).expect("category"),
                        name: string(&event, TRACK_EVENT_NAME).expect("name"),
                    },
                    Some(TYPE_SLICE_END) => Decoded::End,
                    other => panic!("unexpected event type {other:?}"),
                };
                decoded.events.push((timestamp, track, event));
            }
        }
        decoded
    }

    fn begin_of(category: &str, name: &str) -> Decoded {
        Decoded::Begin {
            category: category.into(),
            name: name.into(),
        }
    }

    /// Dumps to a file in a fresh directory and reads it back.
    fn dump() -> DecodedTrace {
        let directory = std::env::temp_dir().join(format!(
            "jupedsim-tracing-test-{}-{}",
            std::process::id(),
            LAST_SESSION_ID.load(Ordering::Relaxed)
        ));
        fs::create_dir_all(&directory).unwrap();
        let file = directory.join("trace.pftrace");
        dump_and_reset(file.to_str().unwrap());
        let trace = decode(&fs::read(&file).unwrap());
        fs::remove_dir_all(directory).unwrap();
        trace
    }

    fn collect_errors() -> Arc<Mutex<Vec<String>>> {
        let errors = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&errors);
        logger::set_callback(Level::Error, move |message| {
            sink.lock().unwrap().push(message.to_owned());
        });
        errors
    }

    #[test]
    fn enable_disable_is_enabled() {
        let _lock = exclusive();
        assert!(!is_enabled());
        enable();
        assert!(is_enabled());
        enable();
        assert!(is_enabled());
        disable();
        assert!(!is_enabled());
        disable();
        assert!(!is_enabled());
    }

    #[test]
    fn dump_resets_and_ends_the_session() {
        let _lock = exclusive();
        enable();
        let _ = dump();
        assert!(!is_enabled());
    }

    #[test]
    fn slices_nest_per_thread_with_categories_and_names() {
        let _lock = exclusive();
        enable();
        begin_event(Category::Python, "outer");
        {
            let _inner = event("inner");
            begin_event(Category::Python, "innermost");
            end_event(Category::Python);
        }
        end_event(Category::Python);
        let trace = dump();

        let (_, process_name) = trace.process.clone().expect("process descriptor");
        assert!(!process_name.is_empty());
        assert_eq!(trace.threads.len(), 1);
        let (&track, (parent, _, name)) = trace.threads.iter().next().unwrap();
        assert_ne!(*parent, track);
        assert!(!name.is_empty());
        let events: Vec<_> = trace.events.iter().map(|(_, t, e)| (*t, e)).collect();
        assert!(events.iter().all(|(t, _)| *t == track));
        let kinds: Vec<_> = events.into_iter().map(|(_, e)| e).collect();
        assert_eq!(
            kinds,
            [
                &begin_of("Python", "outer"),
                &begin_of("C++", "inner"),
                &begin_of("Python", "innermost"),
                &Decoded::End,
                &Decoded::End,
                &Decoded::End,
            ]
        );
        assert!(trace.events.windows(2).all(|w| w[0].0 <= w[1].0));
    }

    #[test]
    fn threads_get_their_own_named_tracks() {
        let _lock = exclusive();
        enable();
        begin_event(Category::Python, "main-work");
        std::thread::Builder::new()
            .name("worker".into())
            .spawn(|| {
                let _guard = event("worker-work");
            })
            .unwrap()
            .join()
            .unwrap();
        end_event(Category::Python);
        let trace = dump();

        assert_eq!(trace.threads.len(), 2);
        let worker = trace
            .threads
            .iter()
            .find(|(_, (_, _, name))| name == "worker")
            .map(|(uuid, _)| *uuid)
            .expect("worker track");
        let tids: Vec<_> = trace.threads.values().map(|(_, tid, _)| *tid).collect();
        assert_ne!(tids[0], tids[1]);
        let worker_events: Vec<_> = trace
            .events
            .iter()
            .filter(|(_, track, _)| *track == worker)
            .map(|(_, _, e)| e)
            .collect();
        assert_eq!(
            worker_events,
            [&begin_of("C++", "worker-work"), &Decoded::End]
        );
        assert_eq!(trace.events.len(), 4);
    }

    #[test]
    fn events_while_disabled_are_not_recorded() {
        let _lock = exclusive();
        begin_event(Category::Python, "before");
        end_event(Category::Python);
        drop(event("before"));
        enable();
        let trace = dump();
        assert!(trace.events.is_empty());
    }

    #[test]
    fn unbalanced_end_is_ignored() {
        let _lock = exclusive();
        enable();
        end_event(Category::Python);
        begin_event(Category::Python, "a");
        end_event(Category::Python);
        end_event(Category::Python);
        let trace = dump();
        assert_eq!(trace.events.len(), 2);
    }

    #[test]
    fn a_guard_does_not_end_events_of_another_session() {
        let _lock = exclusive();
        enable();
        let guard = event("old");
        disable();
        enable();
        begin_event(Category::Python, "new");
        drop(guard);
        end_event(Category::Python);
        let trace = dump();
        let kinds: Vec<_> = trace.events.iter().map(|(_, _, e)| e).collect();
        assert_eq!(kinds, [&begin_of("Python", "new"), &Decoded::End]);
    }

    #[test]
    fn a_guard_begun_while_disabled_ends_nothing_when_enabled_later() {
        let _lock = exclusive();
        let guard = event("early");
        enable();
        begin_event(Category::Python, "a");
        drop(guard);
        end_event(Category::Python);
        let trace = dump();
        let kinds: Vec<_> = trace.events.iter().map(|(_, _, e)| e).collect();
        assert_eq!(kinds, [&begin_of("Python", "a"), &Decoded::End]);
    }

    #[test]
    fn open_events_of_an_old_session_do_not_leak_into_the_next() {
        let _lock = exclusive();
        enable();
        begin_event(Category::Python, "never ended");
        disable();
        enable();
        end_event(Category::Python);
        begin_event(Category::Python, "fresh");
        end_event(Category::Python);
        let trace = dump();
        assert_eq!(trace.events.len(), 2);
    }

    #[test]
    fn disable_discards_the_trace() {
        let _lock = exclusive();
        enable();
        begin_event(Category::Python, "a");
        disable();
        let file = std::env::temp_dir().join(format!("jupedsim-discarded-{}", std::process::id()));
        dump_and_reset(file.to_str().unwrap());
        assert!(!file.exists());
    }

    #[test]
    fn dump_without_a_session_writes_nothing() {
        let _lock = exclusive();
        let errors = collect_errors();
        let file = std::env::temp_dir().join(format!("jupedsim-nothing-{}", std::process::id()));
        dump_and_reset(file.to_str().unwrap());
        logger::clear_callback(Level::Error);
        assert!(!file.exists());
        assert!(errors.lock().unwrap().is_empty());
    }

    #[test]
    fn dump_with_empty_filename_discards_without_error() {
        let _lock = exclusive();
        let errors = collect_errors();
        enable();
        begin_event(Category::Python, "a");
        dump_and_reset("");
        logger::clear_callback(Level::Error);
        assert!(!is_enabled());
        assert!(errors.lock().unwrap().is_empty());
    }

    #[test]
    fn dump_overwrites_an_existing_file_and_leaves_no_temporary_one() {
        let _lock = exclusive();
        let directory =
            std::env::temp_dir().join(format!("jupedsim-overwrite-{}", std::process::id()));
        fs::create_dir_all(&directory).unwrap();
        let file = directory.join("trace.pftrace");
        fs::write(&file, "old content, much longer than nothing").unwrap();
        enable();
        begin_event(Category::Python, "a");
        end_event(Category::Python);
        dump_and_reset(file.to_str().unwrap());
        assert_eq!(decode(&fs::read(&file).unwrap()).events.len(), 2);
        assert_eq!(fs::read_dir(&directory).unwrap().count(), 1);
        fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn failed_dump_is_logged_and_loses_the_trace() {
        let _lock = exclusive();
        let errors = collect_errors();
        enable();
        begin_event(Category::Python, "a");
        let file = std::env::temp_dir()
            .join(format!("jupedsim-missing-{}", std::process::id()))
            .join("no")
            .join("trace.pftrace");
        let name = file.to_str().unwrap().to_owned();
        dump_and_reset(&name);
        logger::clear_callback(Level::Error);
        assert!(!is_enabled());
        assert_eq!(
            *errors.lock().unwrap(),
            [format!("Failed to save Perfetto trace to: {name}")]
        );
        // A new session starts clean.
        enable();
        assert!(dump().events.is_empty());
    }

    #[test]
    fn many_threads_record_balanced_slices() {
        let _lock = exclusive();
        enable();
        let threads: Vec<_> = (0..8)
            .map(|_| {
                std::thread::spawn(|| {
                    for _ in 0..100 {
                        let _outer = event("outer");
                        begin_event(Category::Python, "inner");
                        end_event(Category::Python);
                    }
                })
            })
            .collect();
        for thread in threads {
            thread.join().unwrap();
        }
        let trace = dump();
        assert_eq!(trace.threads.len(), 8);
        assert_eq!(trace.events.len(), 8 * 100 * 4);
        for track in trace.threads.keys() {
            let mut depth = 0i32;
            for (_, t, event) in &trace.events {
                if t == track {
                    depth += if matches!(event, Decoded::End) { -1 } else { 1 };
                    assert!((0..=2).contains(&depth));
                }
            }
            assert_eq!(depth, 0);
        }
    }

    /// The calls of `test_timer_profiler.py`, in order.
    #[test]
    fn python_test_expectations() {
        let _lock = exclusive();
        // test_is_tracing_enabled_follows_enable_and_disable
        enable();
        assert!(is_enabled());
        disable();
        assert!(!is_enabled());
        // test_profiler_integration_with_cpp_extension: probes while disabled, dump is accepted
        // and writes nothing.
        begin_event(Category::Python, "integration_probe");
        end_event(Category::Python);
        let file = std::env::temp_dir().join(format!("jupedsim-pytest-{}", std::process::id()));
        dump_and_reset(file.to_str().unwrap());
        assert!(!file.exists());
        // test_trace_event_balanced_when_body_raises: a dump of an enabled session is not empty.
        enable();
        begin_event(Category::Python, "fails()");
        end_event(Category::Python);
        begin_event(Category::Python, "region");
        end_event(Category::Python);
        assert!(is_enabled());
        dump_and_reset(file.to_str().unwrap());
        assert!(fs::metadata(&file).unwrap().len() > 0);
        fs::remove_file(&file).unwrap();
        disable();
        assert!(!is_enabled());
    }

    #[test]
    fn varints_round_trip() {
        for value in [0, 1, 127, 128, 300, u64::from(u32::MAX), u64::MAX] {
            let mut buffer = Vec::new();
            put_varint(&mut buffer, value);
            let mut slice = buffer.as_slice();
            assert_eq!(read_varint(&mut slice), value);
            assert!(slice.is_empty());
        }
        let mut buffer = Vec::new();
        put_varint(&mut buffer, 300);
        assert_eq!(buffer, [0xac, 0x02]);
    }

    #[test]
    fn names_with_any_characters_survive() {
        let _lock = exclusive();
        enable();
        let name = "ünïcode \"quoted\" \n and a long one ".repeat(10);
        begin_event(Category::Python, &name);
        end_event(Category::Python);
        let trace = dump();
        assert_eq!(trace.events[0].2, begin_of("Python", &name));
    }

    #[test]
    fn disabled_events_are_cheap() {
        let _lock = exclusive();
        let start = Instant::now();
        for _ in 0..1_000_000 {
            drop(event("x"));
        }
        // Generous bound: it is a relaxed atomic load.
        assert!(start.elapsed() < std::time::Duration::from_secs(2));
    }
}
