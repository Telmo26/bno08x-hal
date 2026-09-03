use core::error::Error;

use bitflags::bitflags;

mod report_iterator;
pub use report_iterator::ReportIterator;

use crate::{bno08x::SensorError, common::{q_to_f32, read_i16_le, read_u16_le, read_u32_le, report_lengths::{self, BASE_TIMESTAMP_REFERENCE, TIMESTAMP_REBASE}, unsigned_q_to_f32}};

#[derive(Debug, defmt::Format)]
pub enum InputReport {
    Accelerometer([f32; 3]),
    Gyroscope([f32; 3]),
    MagneticField([f32; 3]),
    LinearAcceleration([f32; 3]),
    RotationVector {
        quaternions: [f32; 4], 
        accuracy: f32,
        confidence: u8,
    },
    Gravity([f32; 3]),
    UncalibratedGyroscope {
        values: [f32; 3],
        bias: [f32; 3],
    },
    GameRotationVector {
        quaternions: [f32; 4],
        confidence: u8
    },
    GeomagneticRotationVector {
        quaternions: [f32; 4],
        accuracy: f32,
    },
    Pressure(f32),
    AmbientLight(f32),
    Humidity(f32),
    Proximity(f32),
    Temperature(f32),
    UncalibratedMagneticField {
        values: [f32; 3],
        bias: [f32; 3]
    },
    TapDetector(u8),
    Steps {
        count: u16,
        latency: u32,
    },
    SignificantMotion(bool),
    Stability(Stability),
    RawAccelerometer {
        values: [i16; 3],
        timestamp: u32,
    },
    RawGyroscope {
        values: [i16; 3],
        temperature: u16,
        timestamp: u32,
    },
    RawMagnetometer {
        values: [i16; 3],
        timestamp: u32,
    },
    StepDetector(u32),
    Shake(Shake),
    Flip(bool),
    Pickup(Pickup),
    Stable(bool),
    SleepState(SleepState),
    Tilt(bool),
    InPocket(bool),
    Circle(bool),
    HeartRate(u16),
    ARVRStabilizedRotationVector {
        quaternions: [f32; 4],
        accuracy: f32,
    },
    ARVRStabilizedGameRotationVector([f32; 4]),
    BaseTimestampReference(u32),
    TimestampRebase(u32),
}

impl InputReport {
    pub fn len(&self) -> usize {
        use InputReport::*;
        use crate::common::report_lengths::*;
        match self {
            Accelerometer(_) => ACCELEROMETER,
            Gyroscope(_) => GYROSCOPE,
            MagneticField(_) => MAGNETIC_FIELD,
            LinearAcceleration(_) => LINEAR_ACCELERATION,
            RotationVector { .. } => ROTATION_VECTOR,
            Gravity(_) => GRAVITY,
            UncalibratedGyroscope { .. } => UNCALIBRATED_GYROSCOPE,
            GameRotationVector { .. } => GAME_ROTATION_VECTOR,
            GeomagneticRotationVector { .. } => GEOMAGNETIC_ROTATION_VECTOR,
            Pressure(_) => PRESSURE,
            AmbientLight(_) => AMBIENT_LIGHT,
            Humidity(_) => HUMIDITY,
            Proximity(_) => PROXIMITY,
            Temperature(_) => TEMPERATURE,
            UncalibratedMagneticField { .. } => UNCALIBRATED_MAGNETIC_FIELD,
            TapDetector(_) => TAP_DETECTOR,
            Steps { .. } => STEPS,
            SignificantMotion(_) => SIGNIFICANT_MOTION,
            Stability(_) => STABILITY,
            RawAccelerometer { .. } => RAW_ACCELEROMETER,
            RawGyroscope { .. } => RAW_GYROSCOPE,
            RawMagnetometer { .. } => RAW_MAGNETOMETER,
            StepDetector(_) => STEP_DETECTOR,
            Shake(_) => SHAKE,
            Flip(_) => FLIP,
            Pickup(_) => PICKUP,
            Stable(_) => STABLE,
            SleepState(_) => SLEEP_STATE,
            Tilt(_) => TILT,
            InPocket(_) => IN_POCKET,
            Circle(_) => CIRCLE,
            HeartRate(_) => HEART_RATE,
            ARVRStabilizedRotationVector { .. } => ARVR_STABILIZED_ROTATION_VECTOR,
            ARVRStabilizedGameRotationVector(_) => ARVR_STABILIZED_GAME_ROTATION_VECTOR,
            BaseTimestampReference(_) => BASE_TIMESTAMP_REFERENCE,
            TimestampRebase(_) => TIMESTAMP_REBASE
        }
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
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
    #[derive(Debug)]
    pub struct Shake: u8 {
        const X_AXIS = 0x01;
        const Y_AXIS = 0x02;
        const Z_AXIS = 0x04;
    }
}

impl defmt::Format for Shake {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{}", &self.bits())
    }
}

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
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
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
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
fn parse_vec3<IE: Error, const Q: u8, const OFFSET: usize>(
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
fn rotation_vector_helper<IE: Error, const Q: u8, const OFFSET: usize>(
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

pub(super) fn parse_input_report<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>>
{
    use super::sensor::Sensor::*;

    let sensor_report = body[0]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?;
    match sensor_report {
        Accelerometer                       => parse_accelerometer(body),
        Gyroscope                           => parse_gyroscope(body),
        MagneticField                       => parse_magnetic_field(body),
        LinearAcceleration                  => parse_linear_acceleration(body),
        RotationVector                      => parse_rotation_vector(body),
        Gravity                             => parse_gravity(body),
        UncalibratedGyroscope               => parse_uncalibrated_gyroscope(body),
        GameRotationVector                  => parse_game_rotation_vector(body),
        GeomagneticRotationVector           => parse_geomagnetic_rotation_vector(body),
        Pressure                            => parse_pressure(body),
        AmbientLight                        => parse_ambient_light(body),
        Humidity                            => parse_humidity(body),
        Proximity                           => parse_proximity(body),
        Temperature                         => parse_temperature(body),
        UncalibratedMagneticField           => parse_uncalibrated_magnetic_field(body),
        TapDetector                         => parse_tap_detector(body),
        StepCounter                         => parse_step_counter(body),
        SignificantMotion                   => parse_significant_motion(body),
        StabilityClassifier                 => parse_stability_classifier(body),
        RawAccelerometer                    => parse_raw_accelerometer(body),
        RawGyroscope                        => parse_raw_gyroscope(body),
        RawMagnetometer                     => parse_raw_magnetometer(body),
        SAR                                 => Err(SensorError::MalformedPacket),
        StepDetector                        => parse_step_detector(body),
        ShakeDetector                       => parse_shake_detector(body),
        FlipDetector                        => parse_flip_detector(body),
        PickupDetector                      => parse_pickup_detector(body),
        StabilityDetector                   => parse_stability_detector(body),
        PersonalActivityClassifier          => parse_personal_activity_classifier(body),
        SleepDetector                       => parse_sleep_detector(body),
        TiltDetector                        => parse_tilt_detector(body),
        PocketDetector                      => parse_pocket_detector(body),
        CircleDetector                      => parse_circle_detector(body),
        HeartRateMonitor                    => parse_heart_rate_monitor(body),
        ARVRStabilizedRotationVector        => parse_arvr_stabilized_rotation_vector(body),
        ARVRStabilizedGameRotationVector    => parse_arvr_stabilized_game_rotation_vector(body),
        BaseTimestampReference              => parse_base_timestamp(body),
        TimestampRebase                     => parse_timestamp_rebase(body),
    }
}

fn parse_accelerometer<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < report_lengths::ACCELEROMETER {
        return Err(SensorError::MalformedPacket)
    }
    Ok(InputReport::Accelerometer(parse_vec3::<IE, 8, 4>(body)?))
}

fn parse_gyroscope<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < report_lengths::GYROSCOPE {
        return Err(SensorError::MalformedPacket)
    }
    Ok(InputReport::Gyroscope(parse_vec3::<IE, 8, 4>(body)?))
}

fn parse_magnetic_field<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < report_lengths::MAGNETIC_FIELD {
        return Err(SensorError::MalformedPacket)
    }
    Ok(InputReport::MagneticField(parse_vec3::<IE, 4, 4>(body)?))
}

fn parse_linear_acceleration<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 10 {
        return Err(SensorError::MalformedPacket)
    }
    Ok(InputReport::LinearAcceleration(parse_vec3::<IE, 8, 4>(body)?))
}

fn parse_rotation_vector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 14 {
        return Err(SensorError::MalformedPacket)
    }
    let confidence = body[2] & 3;
    let quaternions = rotation_vector_helper::<IE, 14, 4>(body)?;

    let accuracy = read_i16_le(body, 12)?;
    let accuracy = q_to_f32::<12>(accuracy as i32);

    Ok(InputReport::RotationVector { quaternions, accuracy, confidence })
}

fn parse_gravity<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 10 {
        return Err(SensorError::MalformedPacket)
    }
    Ok(InputReport::Gravity(parse_vec3::<IE, 8, 4>(body)?))
}

fn parse_uncalibrated_gyroscope<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    let values = parse_vec3::<IE, 9, 4>(body)?;
    let bias = parse_vec3::<IE, 9, 10>(body)?;

    Ok(InputReport::UncalibratedGyroscope { values, bias })
}

fn parse_game_rotation_vector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 12 {
        return Err(SensorError::MalformedPacket)
    }
    let confidence = body[2] & 3;
    let quaternions = rotation_vector_helper::<IE, 14, 4>(body)?;


    Ok(InputReport::GameRotationVector { quaternions, confidence })
}

fn parse_geomagnetic_rotation_vector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 14 {
        return Err(SensorError::MalformedPacket)
    }

    let quaternions = rotation_vector_helper::<IE, 14, 4>(body)?;

    let accuracy = read_i16_le(body, 12)?;
    let accuracy = q_to_f32::<12>(accuracy as i32);

    Ok(InputReport::GeomagneticRotationVector { quaternions, accuracy })
}

fn parse_pressure<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 8 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u32_le(body, 4)?;
    let value = unsigned_q_to_f32::<20>(value);

    Ok(InputReport::Pressure(value))
}

fn parse_ambient_light<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 8 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u32_le(body, 4)?;
    let value = unsigned_q_to_f32::<8>(value);

    Ok(InputReport::AmbientLight(value))
}

fn parse_humidity<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_i16_le(body, 4)?;
    let value = q_to_f32::<8>(value as i32);

    Ok(InputReport::Humidity(value))
}

fn parse_proximity<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_i16_le(body, 4)?;
    let value = q_to_f32::<4>(value as i32);

    Ok(InputReport::Proximity(value))
}

fn parse_temperature<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_i16_le(body, 4)?;
    let value = q_to_f32::<7>(value as i32);

    Ok(InputReport::Temperature(value))
}

fn parse_uncalibrated_magnetic_field<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    let values = parse_vec3::<IE, 4, 4>(body)?;
    let bias = parse_vec3::<IE, 4, 10>(body)?;

    Ok(InputReport::UncalibratedMagneticField { values, bias })
}

fn parse_tap_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 5 {
        return Err(SensorError::MalformedPacket)
    }

    Ok(InputReport::TapDetector(body[4]))
}

fn parse_step_counter<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 12 {
        return Err(SensorError::MalformedPacket)
    }

    let latency = read_u32_le(body, 4)?;
    let count = read_u16_le(body, 8)?;

    Ok(InputReport::Steps { count, latency })
}

fn parse_significant_motion<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_i16_le(body, 4)?;
    Ok(InputReport::SignificantMotion(value == 1))
}

fn parse_stability_classifier<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = body[4];
    let stability = value.try_into().map_err(|_| SensorError::MalformedPacket)?;

    Ok(InputReport::Stability(stability))
}

fn parse_raw_accelerometer<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    let mut values = [0; 3];

    for i in 0..3 {
        let start = 4 + 2*i;
        values[i] = read_i16_le(body, start)?;
    }

    let timestamp = read_u32_le(body, 12)?;

    Ok(InputReport::RawAccelerometer { values, timestamp })
}

fn parse_raw_gyroscope<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    let mut values = [0; 3];
    for i in 0..3 {
        let start = 4 + 2*i;
        values[i] = read_i16_le(body, start)?;
    }

    let temperature = read_u16_le(body, 10)?;
    let timestamp = read_u32_le(body, 12)?;

    Ok(InputReport::RawGyroscope { values, temperature, timestamp })
}

fn parse_raw_magnetometer<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    let mut values = [0; 3];
    for i in 0..3 {
        let start = 4 + 2*i;
        values[i] = read_i16_le(body, start)?;
    }

    let timestamp = read_u32_le(body, 12)?;

    Ok(InputReport::RawMagnetometer { values, timestamp })
}

fn parse_step_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 5 {
        return Err(SensorError::MalformedPacket)
    }

    Ok(InputReport::StepDetector(read_u32_le(body, 4)?))
}

fn parse_shake_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)? as u8;
    Ok(InputReport::Shake(Shake::from_bits_truncate(value)))
}

fn parse_flip_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }
    let value = read_u16_le(body, 4)? as u8;
    Ok(InputReport::Flip(value == 1))
}

fn parse_pickup_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)? as u8;
    let pickup = Pickup::try_from(value).map_err(|_| SensorError::MalformedPacket)?;

    Ok(InputReport::Pickup(pickup))
}

fn parse_stability_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)? as u8;
    Ok(InputReport::Stable(value == 1))
}

fn parse_personal_activity_classifier<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 16 {
        return Err(SensorError::MalformedPacket)
    }

    todo!()
}

fn parse_sleep_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = body[4];
    let sleep_state = SleepState::try_from(value).map_err(|_| SensorError::MalformedPacket)?;

    Ok(InputReport::SleepState(sleep_state))
}

fn parse_tilt_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)?;
    Ok(InputReport::Tilt(value == 1))
}

fn parse_pocket_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)?;
    Ok(InputReport::InPocket(value == 1))
}

fn parse_circle_detector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    let value = read_u16_le(body, 4)?;
    Ok(InputReport::Circle(value == 1))
}

fn parse_heart_rate_monitor<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < 6 {
        return Err(SensorError::MalformedPacket)
    }

    Ok(InputReport::HeartRate(read_u16_le(body, 4)?))
}

fn parse_arvr_stabilized_rotation_vector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> 
{
    if body.len() < 14 {
        return Err(SensorError::MalformedPacket)
    }

    let quaternions = rotation_vector_helper::<IE, 14, 4>(body)?;

    let accuracy = read_i16_le(body, 12)?;
    let accuracy = q_to_f32::<12>(accuracy as i32);

    Ok(InputReport::ARVRStabilizedRotationVector { quaternions, accuracy })
}

fn parse_arvr_stabilized_game_rotation_vector<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> 
{   
    if body.len() < 12 {
        return Err(SensorError::MalformedPacket)
    }

    let quaternions = rotation_vector_helper::<IE, 14, 4>(body)?;
    Ok(InputReport::ARVRStabilizedGameRotationVector(quaternions))
}

fn parse_base_timestamp<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < BASE_TIMESTAMP_REFERENCE {
        return Err(SensorError::MalformedPacket)
    }

    let base_delta = read_u32_le(body, 1)?;
    Ok(InputReport::BaseTimestampReference(base_delta))
}

fn parse_timestamp_rebase<IE: Error>(body: &[u8]) -> Result<InputReport, SensorError<IE>> {
    if body.len() < TIMESTAMP_REBASE {
        return Err(SensorError::MalformedPacket)
    }

    let rebase_delta = read_u32_le(body, 1)?;
    Ok(InputReport::TimestampRebase(rebase_delta))
}