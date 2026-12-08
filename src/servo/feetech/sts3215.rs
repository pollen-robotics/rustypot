use std::f64::consts::PI;
use std::io;

use crate::bus::Bus;
use crate::servo::conversion::Conversion;
use crate::servo::dynamixel::mx::AnglePosition;
use crate::{generate_servo, Result, StatusError};

generate_servo!(
    STS3215, v1,
    resolution: 4096,
    supports_broadcast_ping: true,
    baudrates: [
        (1_000_000, 0), (500_000, 1), (250_000, 2), (128_000, 3),
        (115_200, 4), (57_600, 5), (38_400, 6), (19_200, 7),
    ],
    factory_baudrate: 1_000_000,
    homing_offset_sign: -1,
    operating_modes: [(position, 0), (velocity, 1), (pwm, 2), (step, 3)],
    eeprom_lock: true,
    status_alarms_only: true,
    // Answers RESET (0x0A), which zeroes the turn count: checked on an STS3215.
    supports_turn_count_reset: true,
    // Parameter restore (0x06) was checked on model 777 with firmware 3.10.
    parameter_restore_models: [777],
    // Positions, speeds and the offset are sign-magnitude; the limits are plain steps.
    encoding: [
        (min_angle_limit, unsigned), (min_position_limit, unsigned),
        (max_angle_limit, unsigned), (max_position_limit, unsigned),
        (offset, sign_magnitude(11)), (homing_offset, sign_magnitude(11)),
        (goal_position, sign_magnitude(15)), (present_position, sign_magnitude(15)),
        (goal_speed, sign_magnitude(15)), (goal_velocity, sign_magnitude(15)),
        (present_speed, sign_magnitude(15)), (present_velocity, sign_magnitude(15)),
        (present_load, sign_magnitude(10)),
    ],
    reg: (firmware_major_version, r, 0, u8, None),
    reg: (firmware_minor_version, r, 1, u8, None),
    reg: (model, r, 3, u16, None),
    reg: (model_number, r, 3, u16, None),
    reg: (id, rw, 5, u8, None),
    reg: (baudrate, rw, 6, u8, None),
    reg: (baud_rate, rw, 6, u8, None),
    reg: (return_delay_time, rw, 7, u8, None),
    reg: (response_status_level, rw, 8, u8, None),
    reg: (min_angle_limit, rw, 9, i16, AnglePosition),
    reg: (min_position_limit, rw, 9, i16, AnglePosition),
    reg: (max_angle_limit, rw, 11, i16, AnglePosition),
    reg: (max_position_limit, rw, 11, i16, AnglePosition),
    reg: (max_temperature_limit, rw, 13, u8, None),
    reg: (max_voltage_limit, rw, 14, u8, None),
    reg: (min_voltage_limit, rw, 15, u8, None),
    reg: (max_torque_limit, rw, 16, u16, None),
    reg: (phase, rw, 18, u8, None),
    reg: (unloading_condition, rw, 19, u8, None),
    reg: (led_alarm_condition, rw, 20, u8, None),
    reg: (p_coefficient, rw, 21, u8, None),
    reg: (d_coefficient, rw, 22, u8, None),
    reg: (i_coefficient, rw, 23, u8, None),
    reg: (minimum_startup_force, rw, 24, u16, None),
    reg: (cw_dead_zone, rw, 26, u8, None),
    reg: (ccw_dead_zone, rw, 27, u8, None),
    reg: (protection_current, rw, 28, u16, None),
    reg: (angular_resolution, rw, 30, u8, None),
    reg: (offset, rw, 31, u16, Offset),
    reg: (homing_offset, rw, 31, u16, Offset),
    reg: (mode, rw, 33, u8, None),
    reg: (operating_mode, rw, 33, u8, None),
    reg: (protective_torque, rw, 34, u8, None),
    reg: (protection_time, rw, 35, u8, None),
    reg: (overload_torque, rw, 36, u8, None),
    reg: (speed_closed_loop_p_coefficient, rw, 37, u8, None),
    reg: (over_current_protection_time, rw, 38, u8, None),
    reg: (velocity_closed_loop_i_coefficient, rw, 39, u8, None),
    reg: (torque_enable, rw, 40, u8, bool),
    reg: (acceleration, rw, 41, u8, None),
    reg: (goal_position, rw, 42, i16, AnglePosition),
    reg: (goal_time, rw, 44, u16, None),
    reg: (goal_speed, rw, 46, u16, Velocity),
    reg: (goal_velocity, rw, 46, u16, Velocity),
    reg: (torque_limit, rw, 48, u16, None),
    reg: (lock, rw, 55, u8, bool),
    reg: (present_position, r, 56, i16, AnglePosition),
    reg: (present_speed, r, 58, u16, Velocity),
    reg: (present_velocity, r, 58, u16, Velocity),
    reg: (present_load, r, 60, u16, None),
    reg: (present_voltage, r, 62, u8, None),
    reg: (present_temperature, r, 63, u8, None),
    reg: (async_write_flag, r, 64, u8, None),
    reg: (status, r, 65, u8, None),
    reg: (moving, r, 66, u8, bool),
    reg: (present_current, r, 69, u16, None),
    // Factory block; hts is only meaningful from firmware 2.54 and reads 0 before.
    reg: (moving_velocity_threshold, rw, 80, u8, None),
    reg: (dts, rw, 81, u8, None),
    reg: (velocity_unit_factor, rw, 82, u8, None),
    reg: (hts, rw, 83, u8, None),
    reg: (maximum_velocity_limit, rw, 84, u8, None),
    reg: (maximum_acceleration, rw, 85, u8, None),
    reg: (acceleration_multiplier, rw, 86, u8, None),
);

pub struct Velocity;

impl Conversion for Velocity {
    type RegisterType = u16;
    type UsiType = f64;

    fn from_raw(raw: u16) -> f64 {
        // Sign-magnitude: bit 15 is the sign, also when the magnitude is 0.
        let mut value = f64::from(raw & 0x7FFF);
        if raw & (1 << 15) != 0 {
            value = -value;
        }
        (2.0 * PI * value) / (4096.0 - 1.0)
    }

    fn to_raw(value: f64) -> u16 {
        let mut value = (4096.0 - 1.0) * value / (2.0 * PI);
        if value < 0.0 {
            value = -value + (1 << 15) as f64;
        }
        value as u16
    }
}

pub struct Offset;
const MAX_MAGNITUDE: u16 = 2047;

impl Conversion for Offset {
    type RegisterType = u16;
    type UsiType = f64;

    fn from_raw(raw: u16) -> f64 {
        use std::f64::consts::PI;
        let negative = (raw >> 11) == 1;
        let magnitude = raw % (MAX_MAGNITUDE + 1);

        let float_magnitude = PI * f64::from(magnitude) / f64::from(MAX_MAGNITUDE);

        if negative {
            -float_magnitude
        } else {
            float_magnitude
        }
    }

    fn to_raw(value: f64) -> u16 {
        use std::f64::consts::PI;

        let magnitude = (value.abs() * f64::from(MAX_MAGNITUDE) / PI) as u16;

        if value.is_sign_negative() {
            magnitude | (1 << 11)
        } else {
            magnitude
        }
    }
}

/// The contiguous STS3215 telemetry block at addresses 56–65 and its packet status.
///
/// Position, speed and load are decoded from sign-magnitude register values.
/// All values are in register units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Telemetry {
    pub position_steps: i16,
    pub speed_steps_per_second: i16,
    /// Signed load in tenths of a percent.
    pub load_tenths_percent: i16,
    pub voltage_tenths_volt: u8,
    pub temperature_celsius: u8,
    pub async_write_flag: u8,
    pub servo_status: u8,
    pub packet_status: StatusError,
}

/// Read the STS3215 telemetry block for each ID, in the requested order.
///
/// All IDs must be registered on the bus with the STS3215 definition. An empty
/// request returns an empty vector without sending a packet.
pub fn sync_read_telemetry(bus: &mut Bus, ids: &[u8]) -> Result<Vec<Telemetry>> {
    for &id in ids {
        let definition = bus.definition(id)?;
        if definition != DEFINITION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "Motor {id} uses {}, expected {}",
                    definition.name, DEFINITION.name
                ),
            )
            .into());
        }
    }

    const TELEMETRY_REGISTERS: [&str; 7] = [
        "present_position",
        "present_speed",
        "present_load",
        "present_voltage",
        "present_temperature",
        "async_write_flag",
        "status",
    ];
    bus.sync_read_block_with_error(ids, &TELEMETRY_REGISTERS)?
        .into_iter()
        .map(|(values, packet_status)| {
            let [position, speed, load, voltage, temperature, async_write_flag, servo_status] =
                values.as_slice()
            else {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "Invalid STS3215 telemetry block",
                )
                .into());
            };
            Ok(Telemetry {
                position_steps: i16::try_from(*position)?,
                speed_steps_per_second: i16::try_from(*speed)?,
                load_tenths_percent: i16::try_from(*load)?,
                voltage_tenths_volt: u8::try_from(*voltage)?,
                temperature_celsius: u8::try_from(*temperature)?,
                async_write_flag: u8::try_from(*async_write_flag)?,
                servo_status: u8::try_from(*servo_status)?,
                packet_status,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn telemetry_uses_register_units_and_keeps_both_status_fields() {
        use std::collections::BTreeMap;

        use super::{sync_read_telemetry, Bus, StatusError, Telemetry, DEFINITION};
        use crate::fake_port::FakePort;
        use crate::servo::feetech::scs0009;

        let port = FakePort::new(vec![vec![
            0xff, 0xff, 0x07, 0x0c, 0x20, 0x34, 0x12, 0x64, 0x80, 0x2c, 0x05, 0x75, 0x29, 0x01,
            0x08, 0xca, 0xff, 0xff, 0x03, 0x0c, 0x00, 0x00, 0x08, 0x32, 0x00, 0x64, 0x00, 0x78,
            0x26, 0x00, 0x00, 0xb4,
        ]]);
        let written = port.written();
        let mut bus = Bus::new(
            Box::new(port),
            BTreeMap::from([(3, DEFINITION), (7, DEFINITION), (9, scs0009::DEFINITION)]),
        );

        assert!(sync_read_telemetry(&mut bus, &[]).unwrap().is_empty());
        assert!(sync_read_telemetry(&mut bus, &[7, 9]).is_err());
        assert!(written.lock().unwrap().is_empty());
        assert_eq!(
            sync_read_telemetry(&mut bus, &[7, 3]).unwrap(),
            [
                Telemetry {
                    position_steps: 0x1234,
                    speed_steps_per_second: -100,
                    load_tenths_percent: -300,
                    voltage_tenths_volt: 117,
                    temperature_celsius: 41,
                    async_write_flag: 1,
                    servo_status: 8,
                    packet_status: StatusError::new(0x20),
                },
                Telemetry {
                    position_steps: 2048,
                    speed_steps_per_second: 50,
                    load_tenths_percent: 100,
                    voltage_tenths_volt: 120,
                    temperature_celsius: 38,
                    async_write_flag: 0,
                    servo_status: 0,
                    packet_status: StatusError::new(0),
                },
            ],
        );
        assert_eq!(written.lock().unwrap().len(), 1);
    }

    #[test]
    fn aliases_share_their_register() {
        use crate::servo::feetech::sts3215::register;

        for (alias, original) in [
            ("model_number", "model"),
            ("baud_rate", "baudrate"),
            ("min_position_limit", "min_angle_limit"),
            ("max_position_limit", "max_angle_limit"),
            ("homing_offset", "offset"),
            ("operating_mode", "mode"),
            ("goal_velocity", "goal_speed"),
            ("present_velocity", "present_speed"),
        ] {
            let (a, o) = (register(alias).unwrap(), register(original).unwrap());
            assert_eq!(
                (a.addr, a.size, a.access),
                (o.addr, o.size, o.access),
                "{alias}"
            );
        }
    }

    #[test]
    fn maximum_acceleration_and_multiplier_are_one_byte_each() {
        use crate::servo::feetech::sts3215::register;

        let acceleration = register("maximum_acceleration").unwrap();
        let multiplier = register("acceleration_multiplier").unwrap();
        assert_eq!((acceleration.addr, acceleration.size), (85, 1));
        assert_eq!((multiplier.addr, multiplier.size), (86, 1));
    }

    #[test]
    fn a_speed_with_the_sign_bit_and_no_magnitude_is_zero() {
        use crate::servo::feetech::sts3215::{register, Velocity};
        use crate::servo::{conversion::Conversion, Encoding};
        use std::f64::consts::PI;

        // 0x8000 is sign-magnitude for minus zero. It read as 32768 steps per second
        // forwards, some 50 rad/s.
        assert_eq!(Velocity::from_raw(0x8000), 0.0);

        // The typed read and the read by name agree on every value: the same steps per
        // second, with the same sign.
        let rad_per_s = |steps: i64| 2.0 * PI * steps as f64 / 4095.0;
        let encoding = register("present_speed").unwrap().encoding;
        assert_eq!(encoding, Encoding::SignMagnitude { sign_bit: 15 });
        for raw in 0..=u16::MAX {
            let steps = encoding.decode(raw.into(), 2);
            assert_eq!(Velocity::from_raw(raw), rad_per_s(steps), "0x{raw:04X}");
        }
        assert_eq!(Velocity::from_raw(0x0001), rad_per_s(1));
        assert_eq!(Velocity::from_raw(0x8001), rad_per_s(-1));
    }

    #[test]
    fn offset_conversions() {
        use crate::servo::{conversion::Conversion, feetech::sts3215::Offset};
        use std::f64::consts::{FRAC_PI_2, PI};

        assert_eq!(Offset::to_raw(0.0), 0);
        assert_eq!(Offset::to_raw(PI), 2047);
        assert_eq!(Offset::to_raw(-PI), 4095);
        assert_eq!(Offset::to_raw(FRAC_PI_2), 1023);
        assert_eq!(Offset::to_raw(-FRAC_PI_2), 3071);

        assert_eq!(Offset::from_raw(0), 0.0);
        assert_eq!(Offset::from_raw(2047), PI);
        assert_eq!(Offset::from_raw(4095), -PI);
        assert_eq!(Offset::from_raw(1023), 1.5700289617109715); // About PI/2
        assert_eq!(Offset::from_raw(3071), -1.5700289617109715); // About -PI/2
    }
}
