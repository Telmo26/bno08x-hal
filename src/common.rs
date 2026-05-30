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
pub(crate) fn read_u16_le<IE: core::fmt::Debug>(buf: &[u8], offset: usize) -> Result<u16, SensorError<IE>> {
    Ok(u16::from_le_bytes(buf[offset..offset+2]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

#[inline(always)]
pub(crate) fn read_u32_le<IE: core::fmt::Debug>(buf: &[u8], offset: usize) -> Result<u32, SensorError<IE>> {
    Ok(u32::from_le_bytes(buf[offset..offset+2]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

#[inline(always)]
pub(crate) fn read_i16_le<IE: core::fmt::Debug>(buf: &[u8], offset: usize) -> Result<i16, SensorError<IE>> {
    Ok(i16::from_le_bytes(buf[offset..offset+2]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}

#[inline(always)]
pub(crate) fn read_i32_le<IE: core::fmt::Debug>(buf: &[u8], offset: usize) -> Result<i32, SensorError<IE>> {
    Ok(i32::from_le_bytes(buf[offset..offset+4]
        .try_into()
        .map_err(|_| SensorError::MalformedPacket)?
    ))
}