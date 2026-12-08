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
    use std::io;

    impl<T: SerialPort + ?Sized> SerialTransport for T {
        fn bytes_to_read(&self) -> crate::Result<u32> {
            Ok(SerialPort::bytes_to_read(self)?)
        }

        fn timeout(&self) -> Duration {
            SerialPort::timeout(self)
        }

        fn set_timeout(&mut self, timeout: Duration) -> crate::Result<()> {
            Ok(SerialPort::set_timeout(self, timeout)?)
        }

        fn baud_rate(&self) -> crate::Result<u32> {
            Ok(SerialPort::baud_rate(self)?)
        }

        fn set_baud_rate(&mut self, baud_rate: u32) -> crate::Result<()> {
            Ok(SerialPort::set_baud_rate(self, baud_rate)?)
        }
    }

    pub(crate) struct SerialPortTransport(pub(crate) Box<dyn SerialPort>);

    impl Read for SerialPortTransport {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.0.read(buffer)
        }
    }

    impl Write for SerialPortTransport {
        fn write(&mut self, buffer: &[u8]) -> io::Result<usize> {
            self.0.write(buffer)
        }

        fn flush(&mut self) -> io::Result<()> {
            self.0.flush()
        }
    }

    impl SerialTransport for SerialPortTransport {
        fn bytes_to_read(&self) -> crate::Result<u32> {
            SerialTransport::bytes_to_read(self.0.as_ref())
        }

        fn timeout(&self) -> Duration {
            SerialTransport::timeout(self.0.as_ref())
        }

        fn set_timeout(&mut self, timeout: Duration) -> crate::Result<()> {
            SerialTransport::set_timeout(self.0.as_mut(), timeout)
        }

        fn baud_rate(&self) -> crate::Result<u32> {
            SerialTransport::baud_rate(self.0.as_ref())
        }

        fn set_baud_rate(&mut self, baud_rate: u32) -> crate::Result<()> {
            SerialTransport::set_baud_rate(self.0.as_mut(), baud_rate)
        }
    }
}

#[cfg(feature = "serialport")]
pub(crate) use native::SerialPortTransport;
