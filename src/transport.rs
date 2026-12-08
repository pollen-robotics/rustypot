use std::io::{Read, Write};
use std::time::Duration;

/// Byte I/O and serial settings used by the servo protocols.
///
/// The caller configures framing and, for half-duplex buses, the transport
/// handles switching between transmission and reception. Reads that exceed
/// the configured timeout should return an error of kind
/// [`std::io::ErrorKind::TimedOut`].
pub trait SerialTransport: Read + Write + Send {
    /// Number of bytes available to read immediately.
    fn bytes_to_read(&self) -> crate::Result<u32>;
    fn timeout(&self) -> Duration;
    fn set_timeout(&mut self, timeout: Duration) -> crate::Result<()>;
    fn baud_rate(&self) -> crate::Result<u32>;
    fn set_baud_rate(&mut self, baud_rate: u32) -> crate::Result<()>;
}

#[cfg(feature = "serialport")]
mod native {
    use super::{Duration, Read, SerialTransport, Write};
    use serialport::SerialPort;
    use std::{io, ops::DerefMut};

    // Bus owns a port, while the low-level serial API borrows one.
    pub(crate) struct SerialPortTransport<T>(pub(crate) T);

    impl<T: DerefMut<Target: SerialPort>> Read for SerialPortTransport<T> {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.0.read(buffer)
        }
    }

    impl<T: DerefMut<Target: SerialPort>> Write for SerialPortTransport<T> {
        fn write(&mut self, buffer: &[u8]) -> io::Result<usize> {
            self.0.write(buffer)
        }

        fn flush(&mut self) -> io::Result<()> {
            self.0.flush()
        }
    }

    impl<T: DerefMut<Target: SerialPort> + Send> SerialTransport for SerialPortTransport<T> {
        fn bytes_to_read(&self) -> crate::Result<u32> {
            Ok(self.0.bytes_to_read()?)
        }

        fn timeout(&self) -> Duration {
            self.0.timeout()
        }

        fn set_timeout(&mut self, timeout: Duration) -> crate::Result<()> {
            Ok(self.0.set_timeout(timeout)?)
        }

        fn baud_rate(&self) -> crate::Result<u32> {
            Ok(self.0.baud_rate()?)
        }

        fn set_baud_rate(&mut self, baud_rate: u32) -> crate::Result<()> {
            Ok(self.0.set_baud_rate(baud_rate)?)
        }
    }
}

#[cfg(feature = "serialport")]
pub(crate) use native::SerialPortTransport;
