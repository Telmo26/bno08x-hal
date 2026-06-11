use core::error::Error;

use crate::bno08x::SensorError;

pub(crate) const HEADER_SIZE: usize = 4;

#[inline(always)]
pub(crate) fn q_to_f32<const Q:u8>(input: i32) -> f32 {
    input as f32 / (1u32 << Q) as f32
}

#[inline(always)]
pub(crate) fn unsigned_q_to_f32<const Q:u8>(input: u32) -> f32 {
    input as f32 / (1u32 << Q) as f32
}

#[inline(always)]
pub(crate) fn read_u16_le<IE: Error>(buf: &[u8], offset: usize) -> Result<u16, SensorError<IE>> {
    Ok(u16::from_le_bytes(buf[offset..offset+2]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

#[inline(always)]
pub(crate) fn read_u32_le<IE: Error>(buf: &[u8], offset: usize) -> Result<u32, SensorError<IE>> {
    Ok(u32::from_le_bytes(buf[offset..offset+4]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

#[inline(always)]
pub(crate) fn read_i16_le<IE: Error>(buf: &[u8], offset: usize) -> Result<i16, SensorError<IE>> {
    Ok(i16::from_le_bytes(buf[offset..offset+2]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

pub(crate) fn parse_header(packet: &[u8]) -> usize {
    if packet.len() < HEADER_SIZE {
        return 0; // This is an invalid packet
    }

    let header = &packet[0..HEADER_SIZE];

    let length = u16::from_le_bytes([header[0], header[1] & 0x7F]);

    length as usize
}

pub mod report_lengths {
    // Standard 3-axis sensors
    pub const ACCELEROMETER: usize = 16;
    pub const GYROSCOPE: usize = 10;
    pub const MAGNETIC_FIELD: usize = 10;
    pub const LINEAR_ACCELERATION: usize = 10;
    pub const GRAVITY: usize = 10;

    // Rotation Vectors
    pub const ROTATION_VECTOR: usize = 14;
    pub const GAME_ROTATION_VECTOR: usize = 12;
    pub const GEOMAGNETIC_ROTATION_VECTOR: usize = 14;
    pub const ARVR_STABILIZED_ROTATION_VECTOR: usize = 14;
    pub const ARVR_STABILIZED_GAME_ROTATION_VECTOR: usize = 12;

    // Uncalibrated variants
    pub const UNCALIBRATED_GYROSCOPE: usize = 16;
    pub const UNCALIBRATED_MAGNETIC_FIELD: usize = 16;

    // Environmental / Singular values
    pub const PRESSURE: usize = 8;
    pub const AMBIENT_LIGHT: usize = 8;
    pub const HUMIDITY: usize = 6;
    pub const PROXIMITY: usize = 6;
    pub const TEMPERATURE: usize = 6;

    // Detectors and Classifiers
    pub const TAP_DETECTOR: usize = 5;
    pub const STEPS: usize = 12; // Step Counter
    pub const STEP_DETECTOR: usize = 8;
    pub const SIGNIFICANT_MOTION: usize = 6;
    pub const STABILITY: usize = 6;
    pub const SHAKE: usize = 6;
    pub const FLIP: usize = 6;
    pub const PICKUP: usize = 6;
    pub const STABLE: usize = 6;
    pub const SLEEP_STATE: usize = 6;
    pub const TILT: usize = 6;
    pub const IN_POCKET: usize = 6;
    pub const CIRCLE: usize = 6;
    pub const HEART_RATE: usize = 6;

    // Raw variants
    pub const RAW_ACCELEROMETER: usize = 16;
    pub const RAW_GYROSCOPE: usize = 16; 
    pub const RAW_MAGNETOMETER: usize = 16;

    // Time stamp messages
    pub const BASE_TIMESTAMP_REFERENCE: usize = 5;
    pub const TIMESTAMP_REBASE: usize = 5;
}