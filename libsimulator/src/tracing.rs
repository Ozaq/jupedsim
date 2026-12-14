// SPDX-License-Identifier: LGPL-3.0-or-later
//! Traces of what the simulator does, in the Perfetto format.
//!
//! There is one profiler per process. Recording an event costs next to nothing while it is
//! disabled: one atomic load.
//!
//! The trace is streamed into a temporary file while the session runs (`jupedsim_trace*.pftrace`
//! in the temp directory) and moved to its destination when it is dumped. It is a `perfetto.protos.Trace`
//! (`TracePacket`, `TrackEvent`, `TrackDescriptor`) that Perfetto's trace processor and UI read.
//! Every thread that records an event gets a track below the process track, events nest as slices.

use std::{
    cell::Cell,
    fs::{self, File},
    io::{BufWriter, Write},
    marker::PhantomData,
    path::{Path, PathBuf},
    sync::{
        Mutex, MutexGuard, OnceLock, PoisonError,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Instant, SystemTime, UNIX_EPOCH},
};

use crate::{error::Result, log_error, logger};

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
#[derive(Clone, Copy)]
struct Local {
    /// The session `thread` and `depth` belong to.
    session: u64,
    thread: u32,
    /// Number of events begun and not yet ended.
    depth: u32,
}

thread_local! {
    /// `None` until the thread records its first event.
    static LOCAL: Cell<Option<Local>> = const { Cell::new(None) };
}

struct Session {
    id: u64,
    /// Number of threads that recorded events; they are numbered in order.
    thread_count: u32,
    /// Where the trace is streamed to while the session runs. `None` once writing failed: the trace
    /// is incomplete then and cannot be saved.
    writer: Option<BufWriter<File>>,
    temp_path: PathBuf,
    /// A failure not reported yet; reported once, outside of the lock.
    unreported_failure: bool,
    /// Holds one packet at a time.
    scratch: Vec<u8>,
}

fn lock_session() -> MutexGuard<'static, Option<Session>> {
    // A panic never leaves the session in an invalid state.
    SESSION.lock().unwrap_or_else(PoisonError::into_inner)
}

fn now() -> u64 {
    let nanoseconds = EPOCH.get_or_init(Instant::now).elapsed().as_nanos();
    u64::try_from(nanoseconds).unwrap_or(u64::MAX)
}

fn make_temp_trace_path(id: u64) -> PathBuf {
    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    std::env::temp_dir().join(format!(
        "jupedsim_trace{}_{id}_{timestamp}.pftrace",
        std::process::id()
    ))
}

impl Session {
    fn new(id: u64) -> Self {
        let temp_path = make_temp_trace_path(id);
        let writer = File::create(&temp_path).ok().map(BufWriter::new);
        let mut session = Self {
            id,
            thread_count: 0,
            unreported_failure: writer.is_none(),
            writer,
            temp_path,
            scratch: Vec::new(),
        };
        encode_process_descriptor(&mut session.scratch, track_uuid(id, 0));
        session.flush_scratch();
        session
    }

    /// Writes the packet in the scratch buffer. A failure is remembered, not returned: tracing
    /// must not disturb the simulation.
    fn flush_scratch(&mut self) {
        if let Some(writer) = &mut self.writer
            && writer.write_all(&self.scratch).is_err()
        {
            self.writer = None;
            self.unreported_failure = true;
        }
        self.scratch.clear();
    }

    /// The path to report, once, if writing failed since the last call.
    fn take_failure(&mut self) -> Option<PathBuf> {
        std::mem::take(&mut self.unreported_failure).then(|| self.temp_path.clone())
    }

    /// The state of the calling thread in this session; registers it if it is new to it.
    fn local(&mut self) -> Local {
        if let Some(local) = LOCAL.get()
            && local.session == self.id
        {
            return local;
        }
        let thread = self.thread_count;
        self.thread_count += 1;
        let current = std::thread::current();
        let name = current
            .name()
            .map_or_else(|| format!("thread-{thread}"), str::to_owned);
        encode_thread_descriptor(&mut self.scratch, self.id, thread, &name);
        self.flush_scratch();
        Local {
            session: self.id,
            thread,
            depth: 0,
        }
    }

    fn record_begin(&mut self, thread: u32, category: Category, name: &str) {
        // The timestamp is taken under the lock, so that events are ordered per thread.
        encode_begin(
            &mut self.scratch,
            now(),
            track_uuid(self.id, u64::from(thread) + 1),
            category,
            name,
        );
        self.flush_scratch();
    }

    fn record_end(&mut self, thread: u32) {
        encode_end(
            &mut self.scratch,
            now(),
            track_uuid(self.id, u64::from(thread) + 1),
        );
        self.flush_scratch();
    }

    /// Closes the file; whether everything arrived in it.
    fn finish(&mut self) -> bool {
        self.writer
            .take()
            .is_some_and(|writer| writer.into_inner().is_ok())
    }
}

/// Logs that writing failed, unless that is done. While the messages of this thread are kept back, it is
/// left to the next event of another thread, or of this one afterwards, or to the end of the session: what
/// is kept back may get dropped, and whoever hands it on takes it for a message of the simulation.
fn report_failure_of(mut guard: MutexGuard<'_, Option<Session>>) {
    if !logger::is_capturing() {
        let failure = guard.as_mut().and_then(Session::take_failure);
        drop(guard);
        report_failure(failure);
    }
}

fn report_failure(path: Option<PathBuf>) {
    if let Some(path) = path {
        // Nobody who could handle it: a callback that fails does not stop the traced code.
        let _ = log_error!("Failed to write Perfetto trace to: {}", path.display());
    }
}

/// Starts a tracing session that streams into a temporary file. Does nothing if tracing is
/// already enabled.
pub fn enable() {
    let mut guard = lock_session();
    if guard.is_some() {
        return;
    }
    EPOCH.get_or_init(Instant::now);
    *guard = Some(Session::new(
        LAST_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1,
    ));
    ENABLED.store(true, Ordering::Release);
    report_failure_of(guard);
}

/// Ends the tracing session and discards its trace.
pub fn disable() {
    ENABLED.store(false, Ordering::Release);
    let session = lock_session().take();
    if let Some(mut session) = session {
        session.finish();
        let _ = fs::remove_file(&session.temp_path);
        report_failure(session.take_failure());
    }
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

/// Ends the tracing session and saves its trace to `filename`, replacing a file of that name. Does
/// nothing if there is no session. An empty `filename` discards the trace, like [`disable`]. If the
/// trace cannot be saved it is lost, and that is logged as an error: "Failed to save Perfetto
/// trace to: {filename}". Fails only if the logging callback does.
pub fn dump_and_reset(filename: &str) -> Result<()> {
    ENABLED.store(false, Ordering::Release);
    let Some(mut session) = lock_session().take() else {
        return Ok(());
    };
    let complete = session.finish();
    if filename.is_empty() || !complete {
        let _ = fs::remove_file(&session.temp_path);
    }
    report_failure(session.take_failure());
    if filename.is_empty() {
        return Ok(());
    }
    if !complete || move_file(&session.temp_path, Path::new(filename)).is_err() {
        log_error!("Failed to save Perfetto trace to: {filename}")?;
    }
    Ok(())
}

/// Renames, or copies and deletes if that does not work, e.g. across devices. The source is gone
/// afterwards in any case.
fn move_file(from: &Path, to: &Path) -> std::io::Result<()> {
    let result = fs::rename(from, to).or_else(|_| fs::copy(from, to).map(|_| ()));
    let _ = fs::remove_file(from);
    result
}

/// Records the beginning of an event. Returns the session it was recorded in.
fn begin(category: Category, name: &str) -> Option<u64> {
    if !is_enabled() {
        return None;
    }
    let mut guard = lock_session();
    let session = guard.as_mut()?;
    let mut local = session.local();
    session.record_begin(local.thread, category, name);
    local.depth += 1;
    LOCAL.set(Some(local));
    let id = session.id;
    report_failure_of(guard);
    Some(id)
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
    // Nothing to end that began in this session.
    let Some(mut local) = LOCAL.get() else {
        return;
    };
    if local.session != session.id || local.depth == 0 {
        return;
    }
    session.record_end(local.thread);
    local.depth -= 1;
    LOCAL.set(Some(local));
    report_failure_of(guard);
}

/// Begins an event on the calling thread. It lasts until the matching [`end_event`]; events nest.
pub fn begin_event(category: Category, name: &str) {
    if is_enabled() {
        begin(category, name);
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
        session: begin(Category::Core, name),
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

/// Unique within the trace: the process has index 0, thread `i` has `i + 1`.
fn track_uuid(session: u64, index: u64) -> u64 {
    session << 32 | index
}

fn encode_process_descriptor(packet: &mut Vec<u8>, uuid: u64) {
    put_packet(packet, |packet| {
        put_uint(packet, PACKET_SEQUENCE_FLAGS, SEQ_INCREMENTAL_STATE_CLEARED);
        put_message(packet, PACKET_TRACK_DESCRIPTOR, |descriptor| {
            put_uint(descriptor, TRACK_DESCRIPTOR_UUID, uuid);
            put_message(descriptor, TRACK_DESCRIPTOR_PROCESS, |process| {
                put_uint(process, PROCESS_PID, u64::from(std::process::id()));
                put_string(process, PROCESS_NAME, &process_name());
            });
        });
    });
}

fn encode_thread_descriptor(packet: &mut Vec<u8>, session: u64, thread: u32, name: &str) {
    let pid = u64::from(std::process::id());
    let index = u64::from(thread) + 1;
    put_packet(packet, |packet| {
        put_message(packet, PACKET_TRACK_DESCRIPTOR, |descriptor| {
            put_uint(
                descriptor,
                TRACK_DESCRIPTOR_UUID,
                track_uuid(session, index),
            );
            put_uint(
                descriptor,
                TRACK_DESCRIPTOR_PARENT_UUID,
                track_uuid(session, 0),
            );
            put_message(descriptor, TRACK_DESCRIPTOR_THREAD, |thread| {
                put_uint(thread, THREAD_PID, pid);
                // There is no portable way to ask for the id the OS gave the thread.
                put_uint(thread, THREAD_TID, pid + index);
                put_string(thread, THREAD_NAME, name);
            });
        });
    });
}

fn encode_begin(packet: &mut Vec<u8>, timestamp: u64, track: u64, category: Category, name: &str) {
    put_packet(packet, |packet| {
        put_uint(packet, PACKET_TIMESTAMP, timestamp);
        put_uint(packet, PACKET_SEQUENCE_FLAGS, SEQ_NEEDS_INCREMENTAL_STATE);
        put_message(packet, PACKET_TRACK_EVENT, |event| {
            put_uint(event, TRACK_EVENT_TYPE, TYPE_SLICE_BEGIN);
            put_uint(event, TRACK_EVENT_TRACK_UUID, track);
            put_string(event, TRACK_EVENT_CATEGORIES, category.name());
            put_string(event, TRACK_EVENT_NAME, name);
        });
    });
}

fn encode_end(packet: &mut Vec<u8>, timestamp: u64, track: u64) {
    put_packet(packet, |packet| {
        put_uint(packet, PACKET_TIMESTAMP, timestamp);
        put_uint(packet, PACKET_SEQUENCE_FLAGS, SEQ_NEEDS_INCREMENTAL_STATE);
        put_message(packet, PACKET_TRACK_EVENT, |event| {
            put_uint(event, TRACK_EVENT_TYPE, TYPE_SLICE_END);
            put_uint(event, TRACK_EVENT_TRACK_UUID, track);
        });
    });
}

/// Test hooks.
#[cfg(test)]
pub(crate) fn temp_trace_path() -> Option<PathBuf> {
    lock_session().as_ref().map(|s| s.temp_path.clone())
}

#[cfg(test)]
pub(crate) fn scratch_capacity() -> usize {
    lock_session().as_ref().map_or(0, |s| s.scratch.capacity())
}

#[cfg(test)]
pub(crate) fn break_writer() {
    if let Some(session) = lock_session().as_mut() {
        // A read-only handle to the file: every write fails.
        session.writer = File::open(&session.temp_path)
            .ok()
            .map(|f| BufWriter::with_capacity(1, f));
    }
}

#[cfg(test)]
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
    use crate::{
        logger::{self, Level},
        workers::Workers,
    };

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
        dump_and_reset(file.to_str().unwrap()).unwrap();
        let trace = decode(&fs::read(&file).unwrap());
        fs::remove_dir_all(directory).unwrap();
        trace
    }

    fn collect_errors() -> Arc<Mutex<Vec<String>>> {
        let errors = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&errors);
        logger::set_callback(Level::Error, move |message| {
            sink.lock().unwrap().push(message.to_owned());
            Ok(())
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
        dump_and_reset(file.to_str().unwrap()).unwrap();
        assert!(!file.exists());
    }

    #[test]
    fn dump_without_a_session_writes_nothing() {
        let _lock = exclusive();
        let errors = collect_errors();
        let file = std::env::temp_dir().join(format!("jupedsim-nothing-{}", std::process::id()));
        dump_and_reset(file.to_str().unwrap()).unwrap();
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
        dump_and_reset("").unwrap();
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
        dump_and_reset(file.to_str().unwrap()).unwrap();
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
        dump_and_reset(&name).unwrap();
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
        dump_and_reset(file.to_str().unwrap()).unwrap();
        assert!(!file.exists());
        // test_trace_event_balanced_when_body_raises: a dump of an enabled session is not empty.
        enable();
        begin_event(Category::Python, "fails()");
        end_event(Category::Python);
        begin_event(Category::Python, "region");
        end_event(Category::Python);
        assert!(is_enabled());
        dump_and_reset(file.to_str().unwrap()).unwrap();
        assert!(fs::metadata(&file).unwrap().len() > 0);
        fs::remove_file(&file).unwrap();
        disable();
        assert!(!is_enabled());
    }

    #[test]
    fn events_are_streamed_not_held_in_memory() {
        let _lock = exclusive();
        enable();
        let temp = temp_trace_path().expect("session");
        assert!(temp.starts_with(std::env::temp_dir()));
        let name = temp.file_name().unwrap().to_str().unwrap();
        assert!(name.starts_with(&format!("jupedsim_trace{}", std::process::id())));
        assert!(name.ends_with(".pftrace"));
        for _ in 0..20_000 {
            drop(event("streamed"));
        }
        // The file grows during the session, the session keeps no events.
        assert!(fs::metadata(&temp).unwrap().len() > 100_000);
        assert!(scratch_capacity() < 1024);
        let trace = dump();
        assert_eq!(trace.events.len(), 40_000);
        assert!(!temp.exists());
    }

    #[test]
    fn temporary_file_is_gone_after_dump_and_after_disable() {
        let _lock = exclusive();
        enable();
        let temp = temp_trace_path().unwrap();
        assert!(temp.exists());
        disable();
        assert!(!temp.exists());
        enable();
        let temp = temp_trace_path().unwrap();
        dump_and_reset("").unwrap();
        assert!(!temp.exists());
        enable();
        let temp = temp_trace_path().unwrap();
        let _ = dump();
        assert!(!temp.exists());
        // Also if saving fails.
        enable();
        let temp = temp_trace_path().unwrap();
        let errors = collect_errors();
        dump_and_reset("/nonexistent-directory/trace.pftrace").unwrap();
        logger::clear_callback(Level::Error);
        assert_eq!(errors.lock().unwrap().len(), 1);
        assert!(!temp.exists());
    }

    #[test]
    fn write_failure_is_logged_once_then_dump_fails() {
        let _lock = exclusive();
        let errors = collect_errors();
        enable();
        break_writer();
        for _ in 0..10 {
            drop(event("lost"));
        }
        assert!(is_enabled());
        assert_eq!(errors.lock().unwrap().len(), 1);
        assert!(errors.lock().unwrap()[0].starts_with("Failed to write Perfetto trace to: "));
        let temp = temp_trace_path().unwrap();
        let file = std::env::temp_dir().join(format!("jupedsim-broken-{}", std::process::id()));
        dump_and_reset(file.to_str().unwrap()).unwrap();
        logger::clear_callback(Level::Error);
        assert!(!file.exists());
        assert!(!temp.exists());
        let errors = errors.lock().unwrap();
        assert_eq!(errors.len(), 2);
        assert_eq!(
            errors[1],
            format!("Failed to save Perfetto trace to: {}", file.display())
        );
    }

    /// Workers must not call callbacks. The calling thread does, with its next event or, if there is
    /// none, when the session ends.
    #[test]
    fn a_write_failure_on_a_worker_is_logged_by_the_calling_thread() {
        let _lock = exclusive();
        let logged_by = Arc::new(Mutex::new(Vec::new()));
        logger::set_callback(Level::Error, {
            let logged_by = Arc::clone(&logged_by);
            move |message| {
                if message.starts_with("Failed to write Perfetto trace to: ") {
                    logged_by.lock().unwrap().push(std::thread::current().id());
                }
                Ok(())
            }
        });
        let next_event = || drop(event("next"));
        let dump_nothing = || dump_and_reset("").unwrap();
        for learn in [&next_event as &dyn Fn(), &disable, &dump_nothing] {
            enable();
            break_writer();
            let workers = Workers::new(2).unwrap();
            let work = || drop(event("lost"));
            workers.work_together(2, work).unwrap();
            assert!(logged_by.lock().unwrap().is_empty());
            learn();
            let logged_by = std::mem::take(&mut *logged_by.lock().unwrap());
            assert_eq!(logged_by, [std::thread::current().id()]);
            disable();
        }
        logger::clear_callback(Level::Error);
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
