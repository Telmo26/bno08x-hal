use bitflags::bitflags;

use crate::{bno08x::{BNO08X, SensorError, sensor_report}, common::{q_to_f32, read_i16_le, read_i32_le, read_u16_le, read_u32_le, unsigned_q_to_f32}, interface::Interface};

// Compile-time checks to ensure the values are correctly mapped
const _: () = assert!(SensorReport::StabilityDetector as u8 == 0x1C);
const _: () = assert!(SensorReport::HeartRateMonitor as u8 == 0x23);
const _: () = assert!(SensorReport::StepCounter as u8 == 0x11);
const _: () = assert!(SensorReport::ARVRStabilizedGameRotationVector as u8 == 0x29);

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorReport {
    Accelerometer = 0x01,
    Gyroscope,
    MagneticField,
    LinearAcceleration,
    RotationVector,
    Gravity,
    UncalibratedGyroscope,
    GameRotationVector,
    GeomagneticRotationVector,
    Pressure,
    AmbientLight,
    Humidity,
    Proximity,
    Temperature,
    UncalibratedMagneticField,
    TapDetector,
    StepCounter,
    SignificantMotion,
    StabilityClassifier,
    RawAccelerometer,
    RawGyroscope,
    RawMagnetometer,
    SAR,
    StepDetector,
    ShakeDetector,
    FlipDetector,
    PickupDetector,
    StabilityDetector,
    PersonalActivityClassifier = 0x1E,
    SleepDetector,
    TiltDetector,
    PocketDetector,
    CircleDetector,
    HeartRateMonitor,
    ARVRStabilizedRotationVector = 0x28,
    ARVRStabilizedGameRotationVector = 0x29,
}

impl From<SensorReport> for u8 {
    fn from(value: SensorReport) -> Self {
        value as u8
    }
}

impl TryFrom<u8> for SensorReport {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0x01..=0x1C | 0x1E..=0x23 | 0x28 | 0x29 => Ok(unsafe {
                // SAFETY
                // Every value above is matched directly to an enum variant
                core::mem::transmute(value)
            }),
            _ => Err(())
        }
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stability {
    Unknown = 0,
    OnTable,
    Stationary,
    Stable,
    Motion
}

impl TryFrom<u8> for Stability {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0..5 => Ok(unsafe {
                // SAFETY
                // Every value above is matched directly to an enum variant
                core::mem::transmute(value)
            }),
            _ => Err(())
        }
    }
}

bitflags! {
    pub struct Shake: u8 {
        const X_AXIS = 0x01;
        const Y_AXIS = 0x02;
        const Z_AXIS = 0x04;
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pickup {
    None = 0,
    LevelToNotLevel,
    StoppedWithinTiltRegion,
    Both
}

impl TryFrom<u8> for Pickup {
    type Error = ();
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            1..4 => Ok(unsafe {
                // SAFETY
                // Every value above is matched directly to an enum variant
                core::mem::transmute(value)
            }),
            _ => Err(())
        }
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SleepState {
    HardWake = 0,
    SoftWake,
    LightSleep,
    DeepSleep,
    Unknown
}

impl TryFrom<u8> for SleepState {
    type Error = ();
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0..5 => Ok(unsafe {
                // SAFETY
                // Every value above is matched directly to an enum variant
                core::mem::transmute(value)
            }),
            _ => Err(())
        }
    }
}

#[inline(always)]
fn parse_vec3<IE: core::fmt::Debug, const Q: u8, const OFFSET: usize>(
    body: &[u8]
) -> Result<[f32; 3], SensorError<IE>> 
{
    let mut result = [0.0; 3];
    for i in 0..3 {
        let start = OFFSET + 2*i;
        let value = read_i16_le(body, start)?;
        result[i] = q_to_f32::<Q>(value as i32);
    }
    Ok(result)
}

#[inline(always)]
fn rotation_vector_helper<IE: core::fmt::Debug, const Q: u8, const OFFSET: usize>(
    body: &[u8]
) -> Result<[f32; 4], SensorError<IE>> 
{
    let mut result = [0.0; 4];
    for i in 0..4 {
        let start = OFFSET + 2*i;
        let value = read_i16_le(body, start)?;
        result[i] = q_to_f32::<Q>(value as i32);
    };

    Ok(result)
}

impl<I, IE> BNO08X<I>
where 
    I: Interface<InterfaceError = IE>,
    IE: core::fmt::Debug     
{
    pub(super) fn parse_input_report(&mut self, body: &[u8]) -> Result<(), SensorError<IE>>
    {
        use SensorReport::*;

        let sensor_report = body[0]
            .try_into()
            .map_err(|_| SensorError::MalformedPacket)?;
        match sensor_report {
            Accelerometer                       => self.parse_accelerometer(body),
            Gyroscope                           => self.parse_gyroscope(body),
            MagneticField                       => self.parse_magnetic_field(body),
            LinearAcceleration                  => self.parse_linear_acceleration(body),
            RotationVector                      => self.parse_rotation_vector(body),
            Gravity                             => self.parse_gravity(body),
            UncalibratedGyroscope               => self.parse_uncalibrated_gyroscope(body),
            GameRotationVector                  => self.parse_game_rotation_vector(body),
            GeomagneticRotationVector           => self.parse_geomagnetic_rotation_vector(body),
            Pressure                            => self.parse_pressure(body),
            AmbientLight                        => self.parse_ambient_light(body),
            Humidity                            => self.parse_humidity(body),
            Proximity                           => self.parse_proximity(body),
            Temperature                         => self.parse_temperature(body),
            UncalibratedMagneticField           => self.parse_uncalibrated_magnetic_field(body),
            TapDetector                         => self.parse_tap_detector(body),
            StepCounter                         => self.parse_step_counter(body),
            SignificantMotion                   => self.parse_significant_motion(body),
            StabilityClassifier                 => self.parse_stability_classifier(body),
            RawAccelerometer                    => self.parse_raw_accelerometer(body),
            RawGyroscope                        => self.parse_raw_gyroscope(body),
            RawMagnetometer                     => self.parse_raw_magnetometer(body),
            SAR                                 => Err(SensorError::MalformedPacket),
            StepDetector                        => self.parse_step_detector(body),
            ShakeDetector                       => self.parse_shake_detector(body),
            FlipDetector                        => self.parse_flip_detector(body),
            PickupDetector                      => self.parse_pickup_detector(body),
            StabilityDetector                   => self.parse_stability_detector(body),
            PersonalActivityClassifier          => todo!(),
            SleepDetector                       => self.parse_sleep_detector(body),
            TiltDetector                        => self.parse_tilt_detector(body),
            PocketDetector                      => self.parse_pocket_detector(body),
            CircleDetector                      => self.parse_circle_detector(body),
            HeartRateMonitor                    => self.parse_heart_rate_monitor(body),
            ARVRStabilizedRotationVector        => self.parse_arvr_stabilized_rotation_vector(body),
            ARVRStabilizedGameRotationVector    => self.parse_arvr_stabilized_game_rotation_vector(body),
        }
    }

    fn parse_accelerometer(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }
        self.accelerometer = parse_vec3::<IE, 8, 4>(body)?;
        Ok(())
    }

    fn parse_gyroscope(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 10 {
            return Err(SensorError::MalformedPacket)
        }
        self.gyroscope = parse_vec3::<IE, 9, 4>(body)?;
        Ok(())
    }

    fn parse_magnetic_field(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 10 {
            return Err(SensorError::MalformedPacket)
        }
        self.magnetic_field = parse_vec3::<IE, 4, 4>(body)?;
        Ok(())
    }

    fn parse_linear_acceleration(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 10 {
            return Err(SensorError::MalformedPacket)
        }
        self.linear_acceleration = parse_vec3::<IE, 8, 4>(body)?;
        Ok(())
    }

    fn parse_rotation_vector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 14 {
            return Err(SensorError::MalformedPacket)
        }

        self.rotation_vector = rotation_vector_helper::<IE, 14, 4>(body)?;

        let accuracy = read_i16_le(body, 12)?;
        self.rotation_vector_accuracy = q_to_f32::<12>(accuracy as i32);

        Ok(())
    }

    fn parse_gravity(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 10 {
            return Err(SensorError::MalformedPacket)
        }
        self.gravity = parse_vec3::<IE, 8, 4>(body)?;
        Ok(())
    }

    fn parse_uncalibrated_gyroscope(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        self.uncalibrated_gyroscope = parse_vec3::<IE, 9, 4>(body)?;

        self.uncalibrated_gyroscope_bias = parse_vec3::<IE, 9, 10>(body)?;

        Ok(())
    }

    fn parse_game_rotation_vector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 12 {
            return Err(SensorError::MalformedPacket)
        }

        self.game_rotation_vector = rotation_vector_helper::<IE, 14, 4>(body)?;
        Ok(())
    }

    fn parse_geomagnetic_rotation_vector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 14 {
            return Err(SensorError::MalformedPacket)
        }

        self.geomagnetic_rotation_vector = rotation_vector_helper::<IE, 14, 4>(body)?;

        let accuracy = read_i16_le(body, 12)?;
        self.geomagnetic_rotation_vector_accuracy = q_to_f32::<12>(accuracy as i32);

        Ok(())
    }

    fn parse_pressure(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 8 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u32_le(body, 4)?;
        self.pressure = unsigned_q_to_f32::<20>(value);

        Ok(())
    }

    fn parse_ambient_light(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 8 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u32_le(body, 4)?;
        self.ambient_light = unsigned_q_to_f32::<8>(value);

        Ok(())
    }

    fn parse_humidity(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_i16_le(body, 4)?;
        self.humidity = q_to_f32::<8>(value as i32);

        Ok(())
    }

    fn parse_proximity(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_i16_le(body, 4)?;
        self.proximity = q_to_f32::<4>(value as i32);

        Ok(())
    }

    fn parse_temperature(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_i16_le(body, 4)?;
        self.temperature = q_to_f32::<7>(value as i32);

        Ok(())
    }

    fn parse_uncalibrated_magnetic_field(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        self.uncalibrated_magnetic_field = parse_vec3::<IE, 4, 4>(body)?;

        self.uncalibrated_magnetic_field_bias = parse_vec3::<IE, 4, 10>(body)?;

        Ok(())
    }

    fn parse_tap_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 5 {
            return Err(SensorError::MalformedPacket)
        }

        self.tap_detector = body[4];

        Ok(())
    }

    fn parse_step_counter(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 12 {
            return Err(SensorError::MalformedPacket)
        }

        self.step_latency = read_u32_le(body, 4)?;
        self.steps = read_u16_le(body, 8)?;
        Ok(())
    }

    fn parse_significant_motion(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_i16_le(body, 4)?;
        self.significant_motion = value == 1;
        Ok(())
    }

    fn parse_stability_classifier(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = body[4];
        self.stability = value.try_into().map_err(|_| SensorError::MalformedPacket)?;
        Ok(())
    }

    fn parse_raw_accelerometer(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        for i in 0..3 {
            let start = 4 + 2*i;
            self.raw_accelerometer[i] = read_i16_le(body, start)?;
        }

        self.raw_accelerometer_timestamp = read_u32_le(body, 12)?;

        Ok(())
    }

    fn parse_raw_gyroscope(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        for i in 0..3 {
            let start = 4 + 2*i;
            self.raw_gyroscope[i] = read_i16_le(body, start)?;
        }

        self.raw_gyroscope_temperature = read_u16_le(body, 10)?;

        self.raw_gyroscope_timestamp = read_u32_le(body, 12)?;

        Ok(())
    }

    fn parse_raw_magnetometer(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        for i in 0..3 {
            let start = 4 + 2*i;
            self.raw_magnetometer[i] = read_i16_le(body, start)?;
        }

        self.raw_magnetometer_timestamp = read_u32_le(body, 12)?;

        Ok(())
    }

    fn parse_step_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 5 {
            return Err(SensorError::MalformedPacket)
        }

        self.step_detector_latency = read_u32_le(body, 4)?;
        Ok(())
    }

    fn parse_shake_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)? as u8;
        self.shake = Shake::from_bits_truncate(value);
        Ok(())
    }

    fn parse_flip_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }
        let value = read_u16_le(body, 4)? as u8;
        self.flip = value == 1;
        Ok(())
    }

    fn parse_pickup_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)? as u8;
        self.pickup = Pickup::try_from(value).map_err(|_| SensorError::MalformedPacket)?;
        Ok(())
    }

    fn parse_stability_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)? as u8;
        self.stable = value == 1;
        Ok(())
    }

    fn parse_personal_activity_classifier(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 16 {
            return Err(SensorError::MalformedPacket)
        }

        todo!()
    }

    fn parse_sleep_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = body[4];
        self.sleep_state = SleepState::try_from(value).map_err(|_| SensorError::MalformedPacket)?;
        Ok(())
    }

    fn parse_tilt_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)?;
        self.tilt = value == 1;
        Ok(())
    }

    fn parse_pocket_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)?;
        self.in_pocket = value == 1;
        Ok(())
    }

    fn parse_circle_detector(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        let value = read_u16_le(body, 4)?;
        self.circle = value == 1;
        Ok(())
    }

    fn parse_heart_rate_monitor(&mut self, body: &[u8]) -> Result<(), SensorError<IE>> {
        if body.len() < 6 {
            return Err(SensorError::MalformedPacket)
        }

        self.heart_rate = read_u16_le(body, 4)?;
        Ok(())
    }

    fn parse_arvr_stabilized_rotation_vector(
        &mut self,
        body: &[u8]
    ) -> Result<(), SensorError<IE>> 
    {
        if body.len() < 14 {
            return Err(SensorError::MalformedPacket)
        }

        self.arvr_stabilized_rotation_vector = rotation_vector_helper::<IE, 14, 4>(body)?;

        let accuracy = read_i16_le(body, 12)?;
        self.arvr_stabilized_rotation_vector_accuracy = q_to_f32::<12>(accuracy as i32);

        Ok(())
    }

    fn parse_arvr_stabilized_game_rotation_vector(
        &mut self,
        body: &[u8]
    ) -> Result<(), SensorError<IE>> 
    {   
        if body.len() < 12 {
            return Err(SensorError::MalformedPacket)
        }

        self.arvr_stabilized_game_rotation_vector = rotation_vector_helper::<IE, 14, 4>(body)?;
        Ok(())
    }
}