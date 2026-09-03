use bitflags::bitflags;

// Compile-time checks to ensure the values are correctly mapped
const _: () = assert!(Sensor::StabilityDetector as u8 == 0x1C);
const _: () = assert!(Sensor::HeartRateMonitor as u8 == 0x23);
const _: () = assert!(Sensor::StepCounter as u8 == 0x11);
const _: () = assert!(Sensor::ARVRStabilizedGameRotationVector as u8 == 0x29);

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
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
    BaseTimestampReference = 0xFB,
    TimestampRebase = 0xFA
}

impl From<Sensor> for u8 {
    fn from(value: Sensor) -> Self {
        value as u8
    }
}

impl TryFrom<u8> for Sensor {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0x01..=0x1C | 0x1E..=0x23 | 0x28 | 0x29 | 0xFA | 0xFB => Ok(unsafe {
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
    pub struct FeatureFlags: u8 {
        const SENSITIVITY_TYPE = 0b0000_0001;
        const SENSITIVITY_ENABLE = 0b0000_0010;
        const WAKEUP_ENABLE = 0b0000_0100;
        const ALAWYSON_ENABLE = 0b0000_1000;
    }
}

impl defmt::Format for FeatureFlags {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "{}", self.bits())
    }
}