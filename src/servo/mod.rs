pub mod conversion;
pub mod definition;
pub mod info;

pub mod dynamixel;
pub mod feetech;
pub mod orbita;
pub(crate) mod servo_macro;

pub use definition::ServoDefinition;
pub use info::{encoding_for, Encoding, RegisterError, RegisterType, ServoInfo, WordOrder};

/// The read timeout of an ID sweep at `baudrate`.
///
/// Every absent id costs one timeout, so a sweep at a port's usual timeout takes
/// minutes. A Model Number read and its answer are under 320 bits on the wire; the
/// floor leaves room for the motor's return delay and for USB scheduling.
pub fn scan_timeout(baudrate: u32) -> std::time::Duration {
    std::time::Duration::from_micros(u64::from(320_000_000 / baudrate).max(5_000))
}

/// Where a register exists in a servo's control table.
///
/// Each servo module exposes its full table as `REGISTERS`, which lets callers work with
/// registers chosen at runtime (building an indirect address map, or a config tool that
/// takes register names) without hardcoding addresses.
///
/// In Python the same table is reached through the static `registers()` and
/// `register(name)` of each controller class, with no serial port involved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
#[cfg_attr(
    feature = "python",
    pyo3_stub_gen::derive::gen_stub_pyclass,
    pyo3::pyclass(frozen, eq, hash, skip_from_py_object)
)]
pub struct RegisterInfo {
    /// Register name, matching the generated accessor (`present_position` -> `read_present_position`).
    pub name: &'static str,
    /// Address in the control table.
    pub addr: u8,
    /// Size in bytes.
    pub size: u8,
    /// Whether the register can be read, written, or both.
    pub access: RegisterAccess,
    /// How the raw bytes carry a sign, for callers reading the register through the raw
    /// address API.
    pub encoding: Encoding,
}

#[cfg(feature = "python")]
#[pyo3_stub_gen::derive::gen_stub_pymethods]
#[pyo3::pymethods]
impl RegisterInfo {
    /// Register name, as spelled in the servo definition (`present_position`).
    #[getter]
    fn name(&self) -> &'static str {
        self.name
    }

    /// Address in the control table.
    #[getter]
    fn addr(&self) -> u8 {
        self.addr
    }

    /// Size in bytes.
    #[getter]
    fn size(&self) -> u8 {
        self.size
    }

    /// Whether the register can be read, written, or both.
    #[getter]
    fn access(&self) -> RegisterAccess {
        self.access
    }

    /// How the raw bytes carry a sign: "unsigned", "twos_complement" or "sign_magnitude".
    #[getter]
    fn encoding(&self) -> &'static str {
        self.encoding.as_str()
    }

    /// The sign bit of a sign-magnitude register, `None` for the other encodings.
    #[getter]
    fn sign_bit(&self) -> Option<u8> {
        self.encoding.sign_bit()
    }

    fn __repr__(&self) -> String {
        let sign = match self.encoding.sign_bit() {
            Some(bit) => format!(", sign_bit={bit}"),
            None => String::new(),
        };
        format!(
            "RegisterInfo(name='{}', addr={}, size={}, access=RegisterAccess.{:?}, encoding='{}'{})",
            self.name,
            self.addr,
            self.size,
            self.access,
            self.encoding.as_str(),
            sign
        )
    }
}

/// How a register can be accessed, as declared in its servo definition.
///
/// Worth checking before a generic tool writes a register it was given by name: nothing else
/// at runtime says whether a write will be refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(
    feature = "python",
    pyo3_stub_gen::derive::gen_stub_pyclass_enum,
    pyo3::pyclass(frozen, eq, eq_int, hash, skip_from_py_object)
)]
pub enum RegisterAccess {
    /// Read only (`r`).
    Read,
    /// Write only (`w`).
    Write,
    /// Readable and writable (`rw`).
    ReadWrite,
}

crate::register_servo!(
    servo: (dynamixel, AX,
        (AX12, 12), // All AX12, except the W are equivalent.
        (AX12W, 300),
        (AX18A, 18)
    ),
    servo: (dynamixel, MX,
        (MX28, 29),
        (MX64, 310),
        (MX106, 320)
    ),
    servo: (dynamixel, XL320,
        (XL320, 35)
    ),
    servo: (dynamixel, XL330,
        (XL330M077, 1190),
        (XL330M288, 1200),
        (XC330T181, 1210), // Same control table as the XL330.
        (XC330T288, 1220)
    ),
    servo: (dynamixel, XL430,
        (XL430W250, 1060),
        (XL430W2502, 1090),
        (XC430W150, 1070),
        (XM430W350, 1020), // The XL430 definition is the XM430 control table, current registers included.
        (XM540W270, 1120),
        (XH540W150, 1110)
    ),
    servo: (feetech, STS3215,
        (STS3215, 777), // Bytes 9, 3 at address 3, read little-endian (STS byte order), as LeRobot's handshake does.
        (STS3235, 2057),
        (STS3250, 2825),
        (SM8512BL, 11272), // Same control table as the STS3215.
        (STS3036, 521), // Same control table as the STS3215, checked on an ST-3036-C001.
        (STS3032, 521) // Same bytes 9, 2 as the STS3036 (FD shows 2306), so the number resolves to the STS3036.
    ),
    servo: (feetech, SCS0009,
        (SCS0009, 1284) // Bytes 5, 4 at address 3, read big-endian as the SCS series stores words.
    ),
    servo: (feetech, SCS0043,
        (SCS0043, 1290)
    ),
    servo: (orbita, orbita2d_poulpe,
        (orbita2d_poulpe, 10020)
    ),
    servo: (orbita, orbita2d_foc,
        (orbita2d_foc, 10021)
    ),
    servo: (orbita, orbita3d_poulpe,
        (orbita3d_poulpe, 10030)
    ),
    servo: (orbita, orbita3d_foc,
        (orbita3d_foc, 10031)
    )
);

#[cfg(test)]
mod tests {
    use super::{
        dynamixel::{mx, xl330, xl430},
        feetech::{scs0009, sts3215},
        Encoding, ServoKind, WordOrder,
    };

    #[test]
    fn a_model_is_found_by_name_with_its_number_and_definition() {
        assert_eq!(
            super::find_model("STS3215"),
            Some((777, sts3215::DEFINITION))
        );
        assert_eq!(
            super::find_model("sm8512bl"),
            Some((11272, sts3215::DEFINITION))
        );
        // LeRobot spells the X series with a hyphen.
        assert_eq!(
            super::find_model("xl330-m288"),
            Some((1200, xl330::DEFINITION))
        );
        assert_eq!(super::find_model("sts3216"), None);

        assert_eq!(
            super::find_model("sts3235"),
            Some((2057, sts3215::DEFINITION))
        );
        assert_eq!(
            super::find_model("sts3036"),
            Some((521, sts3215::DEFINITION))
        );
        // The STS3032 answers the STS3036's number: the bytes at address 3 are a servo
        // version, not a unique model id.
        assert_eq!(
            super::find_model("sts3032"),
            Some((521, sts3215::DEFINITION))
        );
        assert_eq!(
            sts3215::DEFINITION.models,
            [
                ("STS3215", 777),
                ("STS3235", 2057),
                ("STS3250", 2825),
                ("SM8512BL", 11272),
                ("STS3036", 521),
                ("STS3032", 521)
            ]
        );
    }

    #[test]
    fn definitions_state_their_facts() {
        assert_eq!(sts3215::INFO.resolution, Some(4096));
        assert_eq!(sts3215::INFO.word_order, WordOrder::Little);
        assert!(sts3215::INFO.supports_sync_read);
        assert!(sts3215::INFO.baudrates.contains(&(1_000_000, 0)));

        assert_eq!(scs0009::INFO.resolution, Some(1024));
        assert_eq!(scs0009::INFO.word_order, WordOrder::Big);
        assert!(!scs0009::INFO.supports_sync_read);
        assert!(sts3215::INFO.supports_broadcast_ping);
        assert!(!scs0009::INFO.supports_broadcast_ping);
        assert!(xl330::INFO.supports_broadcast_ping);
        assert!(!mx::INFO.supports_broadcast_ping);

        // Feetech: present = actual - offset; Dynamixel: present = actual + offset.
        assert_eq!(sts3215::INFO.homing_offset_sign, Some(-1));
        assert_eq!(xl330::INFO.homing_offset_sign, Some(1));
        assert_eq!(scs0009::INFO.homing_offset_sign, None);
        // The same mode under one name, at a different value per family.
        assert!(sts3215::INFO.operating_modes.contains(&("position", 0)));
        assert!(xl430::INFO.operating_modes.contains(&("position", 3)));
        assert!(scs0009::INFO.operating_modes.is_empty());
        assert_eq!(sts3215::INFO.factory_baudrate, Some(1_000_000));
        assert_eq!(xl330::INFO.factory_baudrate, Some(57_600));
        assert_eq!(mx::INFO.factory_baudrate, None);

        assert_eq!(mx::INFO.resolution, Some(4096));
        assert!(mx::INFO.baudrates.is_empty());
    }

    #[test]
    fn encodings_come_from_the_override_or_the_type() {
        let encoding = |reg: Option<super::RegisterInfo>| reg.unwrap().encoding;
        assert_eq!(
            encoding(sts3215::register("present_position")),
            Encoding::SignMagnitude { sign_bit: 15 }
        );
        assert_eq!(
            encoding(sts3215::register("present_load")),
            Encoding::SignMagnitude { sign_bit: 10 }
        );
        assert_eq!(
            encoding(sts3215::register("min_position_limit")),
            Encoding::Unsigned
        );
        assert_eq!(encoding(sts3215::register("id")), Encoding::Unsigned);
        assert_eq!(
            encoding(scs0009::register("goal_position")),
            Encoding::Unsigned
        );
        // Declared u16, overridden to match the conversion the SCS0009 reads it with.
        assert_eq!(
            encoding(scs0009::register("present_load")),
            Encoding::SignMagnitude { sign_bit: 10 }
        );
        // Declared i32, nothing to override.
        assert_eq!(
            encoding(xl330::register("goal_position")),
            Encoding::TwosComplement
        );
        // Declared u16, overridden.
        assert_eq!(
            encoding(xl330::register("goal_pwm")),
            Encoding::TwosComplement
        );
        assert_eq!(
            encoding(xl430::register("present_position")),
            Encoding::TwosComplement
        );
        assert_eq!(
            encoding(xl430::register("torque_enable")),
            Encoding::Unsigned
        );
    }

    #[test]
    fn port_settings_reach_the_serial_port() {
        use crate::fake_port::FakePort;
        use std::time::Duration;

        let port = FakePort::new(vec![]);
        let settings = port.settings();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        c.set_baudrate(57_600).unwrap();
        c.set_timeout(Duration::from_millis(20)).unwrap();

        let settings = settings.lock().unwrap();
        assert_eq!(settings.baud_rate, 57_600);
        assert_eq!(settings.timeouts.last(), Some(&Duration::from_millis(20)));
    }

    #[test]
    fn a_controller_resets_the_turn_count_of_a_servo_known_to_answer_it_only() {
        use crate::fake_port::FakePort;
        use crate::servo::RegisterError;

        // The XL430 is not known to answer Clear: refused before the bus, nothing sent.
        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = xl430::Xl430Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v2();
        let error = c.reset_turn_count(1).unwrap_err();
        assert!(matches!(
            error.downcast_ref::<RegisterError>(),
            Some(RegisterError::TurnCountReset("XL430"))
        ));
        assert!(written.lock().unwrap().is_empty());

        // The STS3215 answers RESET (0x0A).
        let port = FakePort::new(vec![vec![0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC]]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();
        assert!(c.reset_turn_count(1).unwrap().is_ok());
        assert_eq!(
            *written.lock().unwrap(),
            [vec![0xFF, 0xFF, 0x01, 0x02, 0x0A, 0xF2]]
        );
    }

    #[test]
    fn registers_are_read_and_written_by_name() {
        use crate::fake_port::FakePort;

        // The answers: homing_offset of motor 1 as 0x0AC5, then the status of the write.
        let port = FakePort::new(vec![
            vec![0xFF, 0xFF, 0x01, 0x04, 0x00, 0xC5, 0x0A, 0x2B],
            vec![0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC],
        ]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        // Sign-magnitude on bit 11: 0x0AC5 is -709.
        assert_eq!(c.read_register(1, "homing_offset").unwrap(), -709);

        // Sign-magnitude on bit 15: -100 is 0x8064, little-endian at address 42.
        c.write_register(1, "goal_position", -100).unwrap();
        assert_eq!(
            written.lock().unwrap()[1],
            [0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2A, 0x64, 0x80, 0xE8]
        );
    }

    #[test]
    fn an_answer_of_another_size_fails_every_way_to_read_a_register() {
        use crate::fake_port::FakePort;
        use crate::DynamixelProtocolHandler;

        // Motor 1 answers a read of its present position (2 bytes) with a status packet
        // that carries none. The typed accessors used to panic on it, and a read by name
        // to give 0.
        let answer = vec![0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC];
        let dph = DynamixelProtocolHandler::v1();

        let mut port = FakePort::new(vec![answer.clone(); 4]);
        assert!(sts3215::read_raw_present_position(&dph, &mut port, 1).is_err());
        assert!(sts3215::read_present_position(&dph, &mut port, 1).is_err());
        assert!(sts3215::sync_read_raw_present_position(&dph, &mut port, &[1]).is_err());
        assert!(sts3215::sync_read_present_position(&dph, &mut port, &[1]).is_err());

        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(FakePort::new(vec![answer; 2])))
            .with_protocol_v1();
        assert!(c.read_register(1, "present_position").is_err());
        assert!(c.sync_read_register(&[1], "present_position").is_err());
    }

    #[test]
    fn big_endian_servos_write_each_word_high_byte_first() {
        use crate::fake_port::FakePort;

        let port = FakePort::new(vec![vec![0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC]]);
        let written = port.written();
        let mut c = scs0009::Scs0009Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        c.write_register(1, "goal_position", 0x1234).unwrap();
        assert_eq!(
            written.lock().unwrap()[0],
            [0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2A, 0x12, 0x34, 0x86]
        );
    }

    #[test]
    fn a_negative_speed_is_written_with_its_sign_by_every_way_to_write_it() {
        use crate::fake_port::FakePort;
        use crate::servo::conversion::Conversion;

        // One step per second on the SCS0009, in rad/s.
        let step = 300.0_f64.to_radians() / 1024.0;

        let ack = vec![0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC];
        let port = FakePort::new(vec![ack; 4]);
        let written = port.written();
        let mut c = scs0009::Scs0009Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        // 100 steps per second backwards: bit 15 and the magnitude, high byte first.
        c.write_register(1, "goal_speed", -100).unwrap();
        c.write_goal_speed(1, -100.0 * step).unwrap();
        // Forwards, as before.
        c.write_register(1, "goal_speed", 100).unwrap();
        c.write_goal_speed(1, 100.0 * step).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(
            written[0],
            [0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2E, 0x80, 0x64, 0xE4]
        );
        assert_eq!(written[1], written[0]);
        assert_eq!(
            written[2],
            [0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2E, 0x00, 0x64, 0x64]
        );
        assert_eq!(written[3], written[2]);

        let register_value = |speed: f64| u16::from_be(scs0009::Velocity::to_raw(speed));
        // The magnitude is rounded, as it is for a speed forwards.
        assert_eq!(register_value(-100.4 * step), 0x8064);
        assert_eq!(register_value(-100.6 * step), 0x8065);
        // A speed that rounds to no step is zero, without a sign.
        assert_eq!(register_value(-0.4 * step), 0);
        // The magnitude stops at 32767, so a speed out of range keeps its sign.
        assert_eq!(register_value(40000.0 * step), 0x7FFF);
        assert_eq!(register_value(-40000.0 * step), 0xFFFF);
        // A speed that is not a number is written as 0, as before.
        assert_eq!(register_value(f64::NAN), 0);
    }

    #[test]
    fn a_bad_name_or_value_never_reaches_the_bus() {
        use crate::fake_port::FakePort;

        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        assert_eq!(
            c.write_register(1, "torque_enable", 256)
                .unwrap_err()
                .to_string(),
            "256 does not fit register 'torque_enable'"
        );
        assert_eq!(
            c.read_register(1, "current_limit").unwrap_err().to_string(),
            "no register named 'current_limit'"
        );
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn a_servo_without_sync_read_is_read_one_id_at_a_time() {
        use crate::fake_port::FakePort;

        // Present position 256 from motor 1 and 16 from motor 2, big-endian.
        let port = FakePort::new(vec![
            vec![0xFF, 0xFF, 0x01, 0x04, 0x00, 0x01, 0x00, 0xF9],
            vec![0xFF, 0xFF, 0x02, 0x04, 0x00, 0x00, 0x10, 0xE9],
        ]);
        let written = port.written();
        let mut c = scs0009::Scs0009Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        assert_eq!(
            c.sync_read_register(&[1, 2], "present_position").unwrap(),
            [256, 16]
        );

        // Two Read instructions (0x02), one per id; no Sync Read (0x82).
        let written = written.lock().unwrap();
        assert_eq!(written.len(), 2);
        assert!(written.iter().all(|packet| packet[4] == 0x02));
        assert_eq!([written[0][2], written[1][2]], [1, 2]);
    }

    #[test]
    fn a_bus_failure_is_tried_again_until_the_retries_run_out() {
        use crate::fake_port::FakePort;

        // Present position 2048 from motor 1, little-endian.
        let answer = vec![0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2];

        // The first read times out, the second is answered.
        let port = FakePort::new(vec![vec![], answer.clone()]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();
        assert_eq!(
            c.with_retries(1, |c| c.read_register(1, "present_position"))
                .unwrap(),
            2048
        );
        assert_eq!(written.lock().unwrap().len(), 2);

        // Without a retry left, the timeout is the answer.
        let port = FakePort::new(vec![vec![], answer]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();
        assert!(c
            .with_retries(0, |c| c.read_register(1, "present_position"))
            .is_err());
        assert_eq!(written.lock().unwrap().len(), 1);
    }

    #[test]
    fn a_bad_name_or_value_is_not_tried_again() {
        use crate::fake_port::FakePort;

        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        let mut attempts = 0;
        let result = c.with_retries(3, |c| {
            attempts += 1;
            c.write_register(1, "torque_enable", 256)
        });

        assert!(result.unwrap_err().is::<super::RegisterError>());
        assert_eq!(attempts, 1);
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn a_scan_reports_the_ids_that_answer_and_puts_the_timeout_back() {
        use crate::fake_port::FakePort;
        use std::time::Duration;

        // Only motor 2 answers, with model number 777: bytes 9, 3 at address 3.
        let port = FakePort::new(vec![
            vec![],
            vec![0xFF, 0xFF, 0x02, 0x04, 0x00, 0x09, 0x03, 0xED],
            vec![],
        ]);
        let settings = port.settings();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        let found = c.scan(&[1, 2, 3]).unwrap();

        assert_eq!(found, std::collections::BTreeMap::from([(2, 777)]));
        assert_eq!(
            settings.lock().unwrap().timeouts,
            [
                Duration::from_millis(10),
                super::scan_timeout(1_000_000),
                Duration::from_millis(10)
            ]
        );
    }

    #[test]
    fn a_full_scan_sweeps_every_id_the_protocol_allows() {
        use crate::fake_port::FakePort;

        // Nothing answers: the sweep is one instruction per id.
        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();
        assert!(c.scan_all().unwrap().is_empty());
        assert_eq!(written.lock().unwrap().len(), 254);

        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = xl330::Xl330Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v2();
        assert!(c.scan_all().unwrap().is_empty());
        assert_eq!(written.lock().unwrap().len(), 253);
    }

    #[test]
    fn a_broadcast_scan_pings_once_then_reads_the_motors_that_answered() {
        use crate::fake_port::FakePort;

        // Motors 2 and 5 answer the broadcast ping; 5 was not asked for. Motor 2 then
        // gives its model number, 777: bytes 9, 3 at address 3.
        let port = FakePort::new(vec![
            [
                [0xFF, 0xFF, 0x02, 0x02, 0x00, 0xFB],
                [0xFF, 0xFF, 0x05, 0x02, 0x00, 0xF8],
            ]
            .concat(),
            vec![0xFF, 0xFF, 0x02, 0x04, 0x00, 0x09, 0x03, 0xED],
        ]);
        let written = port.written();
        let mut c = sts3215::Sts3215Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        let found = c.broadcast_scan(&[1, 2, 3]).unwrap();

        assert_eq!(found, std::collections::BTreeMap::from([(2, 777)]));
        // The ping, to the broadcast id, then one read.
        let written = written.lock().unwrap();
        assert_eq!(written.len(), 2);
        assert_eq!(written[0][2], 0xFE);

        // Nothing answers on protocol v2 either: a single instruction for every id.
        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = xl330::Xl330Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v2();
        assert!(c.broadcast_scan_all().unwrap().is_empty());
        assert_eq!(written.lock().unwrap().len(), 1);
    }

    #[test]
    fn a_broadcast_scan_refuses_a_servo_that_does_not_answer_one() {
        use crate::fake_port::FakePort;

        let port = FakePort::new(vec![]);
        let written = port.written();
        let mut c = scs0009::Scs0009Controller::new()
            .with_serial_port(Box::new(port))
            .with_protocol_v1();

        let err = c.broadcast_scan_all().unwrap_err();

        assert_eq!(
            err.downcast_ref::<super::RegisterError>(),
            Some(&super::RegisterError::BroadcastPing("SCS0009"))
        );
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn the_scan_timeout_follows_the_baud_rate_down_to_a_floor() {
        use std::time::Duration;

        assert_eq!(super::scan_timeout(1_000_000), Duration::from_millis(5));
        assert_eq!(super::scan_timeout(115_200), Duration::from_millis(5));
        assert_eq!(super::scan_timeout(57_600), Duration::from_micros(5_555));
        assert_eq!(super::scan_timeout(9_600), Duration::from_micros(33_333));
    }

    #[test]
    fn model_numbers_resolve_to_their_definition() {
        assert!(matches!(
            ServoKind::try_from(777),
            Ok(ServoKind::feetech_STS3215)
        ));
        assert!(matches!(
            ServoKind::try_from(2057),
            Ok(ServoKind::feetech_STS3235)
        ));
        assert!(matches!(
            ServoKind::try_from(2825),
            Ok(ServoKind::feetech_STS3250)
        ));
        assert!(matches!(
            ServoKind::try_from(11272),
            Ok(ServoKind::feetech_SM8512BL)
        ));
        assert!(matches!(
            ServoKind::try_from(521),
            Ok(ServoKind::feetech_STS3036)
        ));
        assert!(matches!(
            ServoKind::try_from(1220),
            Ok(ServoKind::dynamixel_XC330T288)
        ));
        assert!(matches!(
            ServoKind::try_from(1020),
            Ok(ServoKind::dynamixel_XM430W350)
        ));
        assert!(ServoKind::try_from(2307).is_err());
    }

    #[test]
    fn scs0009_model_number_resolves_to_its_definition() {
        assert!(matches!(
            ServoKind::try_from(1284),
            Ok(ServoKind::feetech_SCS0009)
        ));
        assert!(ServoKind::try_from(1280).is_err());
    }
}
