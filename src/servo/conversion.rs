pub trait Conversion {
    type RegisterType;
    type UsiType;
    fn from_raw(raw: Self::RegisterType) -> Self::UsiType;
    fn to_raw(value: Self::UsiType) -> Self::RegisterType;
}

impl Conversion for bool {
    type RegisterType = u8;
    type UsiType = bool;

    fn from_raw(raw: u8) -> bool {
        raw != 0
    }

    fn to_raw(value: bool) -> u8 {
        if value {
            1
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests {
    //! Reading a register and writing the value back must not move the servo: every raw
    //! value converted to its unit and back has to come out as the same raw value.

    use std::fmt::Debug;

    use super::Conversion;
    use crate::servo::{dynamixel, feetech};

    /// The raw values among `raws` that `to_raw(from_raw(raw))` changes.
    fn changed<R: Copy + PartialEq>(
        raws: impl IntoIterator<Item = R>,
        from_raw: impl Fn(R) -> f64,
        to_raw: impl Fn(f64) -> R,
    ) -> Vec<R> {
        raws.into_iter()
            .filter(|&raw| to_raw(from_raw(raw)) != raw)
            .collect()
    }

    fn assert_round_trips<R: Debug>(name: &str, changed: Vec<R>) {
        assert!(
            changed.is_empty(),
            "{name}: {} raw values change on a round trip, the first ones {:?}",
            changed.len(),
            &changed[..changed.len().min(8)]
        );
    }

    fn assert_conversion_round_trips<C>(name: &str, raws: impl IntoIterator<Item = C::RegisterType>)
    where
        C: Conversion<UsiType = f64>,
        C::RegisterType: Copy + PartialEq + Debug,
    {
        assert_round_trips(name, changed(raws, C::from_raw, C::to_raw));
    }

    #[test]
    fn mx_position_round_trips() {
        // One turn, and the multi-turn range.
        assert_conversion_round_trips::<dynamixel::mx::AnglePosition>(
            "mx::AnglePosition",
            -28_672..=28_672,
        );
    }

    #[test]
    fn xl330_position_round_trips() {
        // Extended position mode spans -256 to 256 turns.
        assert_conversion_round_trips::<dynamixel::xl330::AnglePosition>(
            "xl330::AnglePosition",
            -1_048_575..=1_048_575,
        );
        let conv = |raw: i32| f64::from(dynamixel::xl330::conv::dxl_pos_to_radians(raw));
        assert_round_trips(
            "xl330::conv positions",
            changed(0..=4095, conv, |rads| {
                dynamixel::xl330::conv::radians_to_dxl_pos(rads as f32)
            }),
        );
    }

    #[test]
    fn ax_position_round_trips() {
        assert_conversion_round_trips::<dynamixel::ax::AnglePosition>(
            "ax::AnglePosition",
            0..=1023,
        );
    }

    #[test]
    fn xl320_position_round_trips() {
        use dynamixel::xl320::conv::*;
        assert_round_trips(
            "xl320::conv positions",
            changed(0..=1023, xl320_pos_to_radians, radians_to_xl320_pos),
        );
    }

    #[test]
    fn sts3215_offset_round_trips() {
        assert_conversion_round_trips::<feetech::sts3215::Offset>("sts3215::Offset", 0..=4095);
    }

    #[test]
    fn sts3215_velocity_round_trips() {
        // 0x8000 is left out: the sign bit with no magnitude, minus zero, is written back as 0.
        assert_conversion_round_trips::<feetech::sts3215::Velocity>(
            "sts3215::Velocity",
            (0..=u16::MAX).filter(|&raw| raw != 0x8000),
        );
    }

    #[test]
    fn scs_position_round_trips() {
        // The SCS registers are big endian, the conversions swap the bytes themselves.
        assert_conversion_round_trips::<feetech::scs0009::AnglePosition>(
            "scs0009::AnglePosition",
            (0..=1023i16).map(i16::to_be),
        );
        assert_conversion_round_trips::<feetech::scs0043::AnglePosition>(
            "scs0043::AnglePosition",
            (0..=1023i16).map(i16::to_be),
        );
    }

    #[test]
    fn scs0009_velocity_round_trips() {
        // Both directions. 0x8000 is left out: the sign bit with no magnitude reads as 0 and
        // is written back as 0.
        assert_conversion_round_trips::<feetech::scs0009::Velocity>(
            "scs0009::Velocity",
            (0..=1023u16)
                .chain(0x8000 + 1..=0x8000 + 1023)
                .map(u16::to_be),
        );
    }

    #[test]
    fn protocol_v1_speed_and_load_round_trips() {
        // The direction bit is bit 11 for the speeds and bit 10 for the loads. Raw 0 is left
        // out of the oriented ones: it reads as -0.0, which writes back with the bit set.
        let speeds = || (0..=1023).chain(2048 + 1..=2048 + 1023);
        let loads = || (0..=1023).chain(1024 + 1..=1024 + 1023);
        {
            use dynamixel::ax::conv::*;
            assert_round_trips(
                "ax abs speed",
                changed(
                    0..=1023,
                    dxl_abs_speed_to_rad_per_sec,
                    rad_per_sec_to_dxl_abs_speed,
                ),
            );
            assert_round_trips(
                "ax oriented speed",
                changed(
                    speeds().skip(1),
                    dxl_oriented_speed_to_rad_per_sec,
                    rad_per_sec_to_dxl_oriented_speed,
                ),
            );
            assert_round_trips(
                "ax abs load",
                changed(0..=1023, dxl_load_to_abs_torque, torque_to_dxl_abs_load),
            );
            assert_round_trips(
                "ax oriented load",
                changed(
                    loads().skip(1),
                    dxl_load_to_oriented_torque,
                    oriented_torque_to_dxl_load,
                ),
            );
        }
        {
            use dynamixel::mx::conv::*;
            assert_round_trips(
                "mx abs speed",
                changed(
                    0..=1023,
                    dxl_abs_speed_to_rad_per_sec,
                    rad_per_sec_to_dxl_abs_speed,
                ),
            );
            assert_round_trips(
                "mx oriented speed",
                changed(
                    speeds().skip(1),
                    dxl_oriented_speed_to_rad_per_sec,
                    rad_per_sec_to_dxl_oriented_speed,
                ),
            );
            assert_round_trips(
                "mx abs load",
                changed(0..=1023, dxl_load_to_abs_torque, torque_to_dxl_abs_load),
            );
            assert_round_trips(
                "mx oriented load",
                changed(
                    loads().skip(1),
                    dxl_load_to_oriented_torque,
                    oriented_torque_to_dxl_load,
                ),
            );
        }
        {
            use dynamixel::xl320::conv::*;
            assert_round_trips(
                "xl320 abs speed",
                changed(
                    0..=1023,
                    xl320_abs_speed_to_rad_per_sec,
                    rad_per_sec_to_xl320_abs_speed,
                ),
            );
            assert_round_trips(
                "xl320 oriented speed",
                changed(
                    speeds().skip(1),
                    xl320_oriented_speed_to_rad_per_sec,
                    rad_per_sec_to_xl320_oriented_speed,
                ),
            );
            assert_round_trips(
                "xl320 abs load",
                changed(0..=1023, xl320_load_to_abs_torque, torque_to_xl320_abs_load),
            );
            assert_round_trips(
                "xl320 oriented load",
                changed(
                    loads().skip(1),
                    xl320_load_to_oriented_torque,
                    oriented_torque_to_xl320_load,
                ),
            );
        }
    }

    #[test]
    fn xl330_conv_round_trips() {
        use dynamixel::xl330::conv::*;
        let f = f64::from;
        assert_round_trips(
            "xl330 velocity",
            changed(
                -1023..=1023,
                |raw| f(dxl_vel_to_rpm(raw)),
                |v| rpm_to_dxl_vel(v as f32),
            ),
        );
        assert_round_trips(
            "xl330 current",
            changed(
                -1750..=1750,
                |raw| f(dxl_current_to_ma(raw)),
                |v| ma_to_dxl_current(v as f32),
            ),
        );
        assert_round_trips(
            "xl330 pwm",
            changed(
                0..=885,
                |raw| f(dxl_pwm_to_percentage(raw)),
                |v| percentage_to_dxl_pwm(v as f32),
            ),
        );
        assert_round_trips(
            "xl330 voltage",
            changed(
                0..=160,
                |raw| f(dxl_to_volt(raw)),
                |v| volt_to_dxl(v as f32),
            ),
        );
        assert_round_trips(
            "xl330 temperature",
            changed(
                0..=u8::MAX,
                |raw| f(dxl_to_temperature(raw)),
                |v| temperature_to_dxl(v as f32),
            ),
        );
    }

    #[test]
    fn xl330_temperature_rounds() {
        use dynamixel::xl330::conv::temperature_to_dxl;
        assert_eq!(temperature_to_dxl(41.4), 41);
        assert_eq!(temperature_to_dxl(41.7), 42);
    }
}
