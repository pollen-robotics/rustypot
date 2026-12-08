//! A serial port that answers from a script, for tests that have no bus.

use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// What the code under test did to the port's settings.
///
/// A controller owns its port, so a test keeps sight of these through the `Arc` that
/// [`FakePort::settings`] hands out before the port is given away.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Settings {
    pub baud_rate: u32,
    /// Every timeout set on the port, oldest first; the last one is in force.
    pub timeouts: Vec<Duration>,
}

/// A serial port that replays canned status packets and records what is written.
///
/// Each instruction written loads the next scripted answer. An empty answer, or a
/// script that has run out, reads as nothing on the wire: the timeout case, without the
/// wait. `bytes_to_read` always answers 0, so the pre-send flush never eats a queued
/// answer. Everything the protocol does not call is left unimplemented.
pub(crate) struct FakePort {
    answers: VecDeque<Vec<u8>>,
    to_read: io::Cursor<Vec<u8>>,
    settings: Arc<Mutex<Settings>>,
    written: Arc<Mutex<Vec<Vec<u8>>>>,
}

impl FakePort {
    pub(crate) fn new(answers: Vec<Vec<u8>>) -> Self {
        FakePort {
            answers: answers.into(),
            to_read: io::Cursor::new(Vec::new()),
            settings: Arc::new(Mutex::new(Settings {
                baud_rate: 1_000_000,
                timeouts: vec![Duration::from_millis(10)],
            })),
            written: Arc::new(Mutex::new(Vec::new())),
        }
    }

    pub(crate) fn settings(&self) -> Arc<Mutex<Settings>> {
        Arc::clone(&self.settings)
    }

    /// Every instruction packet written so far, oldest first.
    pub(crate) fn written(&self) -> Arc<Mutex<Vec<Vec<u8>>>> {
        Arc::clone(&self.written)
    }
}

impl io::Read for FakePort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.to_read.read(buf)
    }
}

impl io::Write for FakePort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.written.lock().unwrap().push(buf.to_vec());
        self.to_read = io::Cursor::new(self.answers.pop_front().unwrap_or_default());
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl crate::SerialTransport for FakePort {
    fn bytes_to_read(&self) -> crate::Result<u32> {
        Ok(0)
    }
    fn timeout(&self) -> Duration {
        *self.settings.lock().unwrap().timeouts.last().unwrap()
    }
    fn set_timeout(&mut self, timeout: Duration) -> crate::Result<()> {
        self.settings.lock().unwrap().timeouts.push(timeout);
        Ok(())
    }
    fn baud_rate(&self) -> crate::Result<u32> {
        Ok(self.settings.lock().unwrap().baud_rate)
    }
    fn set_baud_rate(&mut self, baud_rate: u32) -> crate::Result<()> {
        self.settings.lock().unwrap().baud_rate = baud_rate;
        Ok(())
    }
}
