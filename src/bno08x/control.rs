use core::error::Error;

use crate::{
    bno08x::{BNO08X, BnoResponse, Ready, SensorError, channel::Channel, sensor::FeatureFlags},
    common::{read_u16_le, read_u32_le},
    shtp_interface::ShtpInterface,
};

mod command;
pub use command::Command;

#[derive(Debug, defmt::Format)]
pub enum ControlResponse {
    ProductIDResponse {
        reset_cause: u8,
        software_version: (u8, u8, u16),
        software_part_number: u32,
        software_build_number: u32,
    },
    FRSWriteResponse {
        status: u8,
        word_offset: u16,
    },
    FRSReadResponse {
        data_length: u8,
        status: u8,
        word_offset: u16,
        data0: u32,
        data1: u32,
        frs_type: u16,
    },
    CommandResponse {
        command: u8,
        r: [u8; 11],
    },
    FeatureResponse {
        feature_flags: FeatureFlags,
        change_sensitivity: u16,
        report_interval: u32,
        batching_interval: u32,
        sensor_specific: u32,
    },
}

impl<I, IE> BNO08X<I, Ready>
where
    I: ShtpInterface<InterfaceError = IE>,
    IE: Error,
{
    pub(crate) fn parse_control_response(
        &mut self,
        buffer: &[u8],
    ) -> Result<ControlResponse, SensorError<IE>> {
        match buffer[0] {
            0xF8 => self.parse_product_id(buffer),
            0xF5 => self.parse_frs_write_response(buffer),
            0xF3 => self.parse_frs_read_response(buffer),
            0xF1 => self.parse_command_response(buffer),
            0xFC => self.parse_feature_response(buffer),
            _ => Err(SensorError::MalformedPacket),
        }
    }

    fn parse_product_id(&self, buffer: &[u8]) -> Result<ControlResponse, SensorError<IE>> {
        if buffer.len() < 16 {
            return Err(SensorError::MalformedPacket);
        }

        let reset_cause = buffer[1];
        let sw_major = buffer[2];
        let sw_minor = buffer[3];

        let software_part_number = read_u32_le(buffer, 4)?;
        let software_build_number = read_u32_le(buffer, 8)?;
        let sw_patch = read_u16_le(buffer, 12)?;

        Ok(ControlResponse::ProductIDResponse {
            reset_cause,
            software_version: (sw_major, sw_minor, sw_patch),
            software_part_number,
            software_build_number,
        })
    }

    fn parse_frs_write_response(&self, buffer: &[u8]) -> Result<ControlResponse, SensorError<IE>> {
        if buffer.len() < 4 {
            return Err(SensorError::MalformedPacket);
        }

        Ok(ControlResponse::FRSWriteResponse {
            status: buffer[1],
            word_offset: read_u16_le(buffer, 2)?,
        })
    }

    fn parse_frs_read_response(&self, buffer: &[u8]) -> Result<ControlResponse, SensorError<IE>> {
        if buffer.len() < 16 {
            return Err(SensorError::MalformedPacket);
        }

        Ok(ControlResponse::FRSReadResponse {
            data_length: buffer[1] >> 4,
            status: buffer[1] & 0b1111,
            word_offset: read_u16_le(buffer, 2)?,
            data0: read_u32_le(buffer, 4)?,
            data1: read_u32_le(buffer, 8)?,
            frs_type: read_u16_le(buffer, 12)?,
        })
    }

    fn parse_command_response(&self, buffer: &[u8]) -> Result<ControlResponse, SensorError<IE>> {
        if buffer.len() < 16 {
            return Err(SensorError::MalformedPacket);
        }

        let command = buffer[2] & 0x7F; // The MSB is set if the command is send autonomously
        let r = buffer[5..16].try_into().unwrap();

        Ok(ControlResponse::CommandResponse { command, r })
    }

    fn parse_feature_response(&self, buffer: &[u8]) -> Result<ControlResponse, SensorError<IE>> {
        if buffer.len() < 16 {
            return Err(SensorError::MalformedPacket);
        }

        let feature_flags = FeatureFlags::from_bits_truncate(buffer[2]);
        let change_sensitivity = read_u16_le(buffer, 3)?;
        let report_interval = read_u32_le(buffer, 5)?;
        let batching_interval = read_u32_le(buffer, 9)?;
        let sensor_specific = read_u32_le(buffer, 13)?;

        Ok(ControlResponse::FeatureResponse {
            feature_flags,
            change_sensitivity,
            report_interval,
            batching_interval,
            sensor_specific,
        })
    }

    pub async fn get_product_id(
        &mut self,
        buffer: &mut [u8],
    ) -> Result<ControlResponse, SensorError<IE>> {
        self.send_message(Channel::Control as u8, &[0xF9, 0])
            .await?;

        let response = self.read_packets(buffer).await?;

        if let BnoResponse::Control(c) = response {
            return Ok(c);
        } else {
            return Err(SensorError::MalformedPacket);
        }
    }

    pub async fn write_frs(
        &mut self,
        _length: u32,
        _frs_type: u32,
        _data: &[u32],
    ) -> Result<(), SensorError<IE>> {
        Ok(())
    }

    pub async fn send_command(
        &mut self,
        command: Command,
        parameters: [u8; 9]
    ) -> Result<(), SensorError<IE>>
    {
        let mut body = [0u8; 12];
        body[0] = 0xF2;
        body[1] = self.command_sequence_number;
        body[2] = command as u8;
        body[3..].copy_from_slice(&parameters);

        self.command_sequence_number += 1;

        self.send_message(2, &body).await
    }
}
