use core::error::Error;

use defmt::dbg;

use crate::{bno08x::{SensorError, input_report::{InputReport, parse_input_report}}, shtp_interface::ShtpInterface};

#[derive(Debug)]
pub struct ReportIterator<'a, IF, IE> 
where 
    IF: ShtpInterface<InterfaceError = IE>,
    IE: Error
{
    interface: &'a mut IF,
    buffer: &'a mut [u8],

    cursor: usize,

    bytes_read: usize,
    missing_bytes: usize,
}

impl<'a, IF, IE> ReportIterator<'a, IF, IE> 
where 
    IF: ShtpInterface<InterfaceError = IE>,
    IE: Error
{
    pub fn new(
        interface: &'a mut IF, 
        buffer: &'a mut [u8],
        bytes_read: usize,
        missing_bytes: usize
    ) -> ReportIterator<'a, IF, IE> {
        Self {
            interface,
            buffer,
            cursor: 4, // We skip the header
            bytes_read,
            missing_bytes
        }
    }

    pub async fn next(&mut self) -> Result<Option<InputReport>, SensorError<IE>> {
        if self.cursor >= self.bytes_read {
            if self.missing_bytes == 0 {
                return Ok(None)
            } else {
                self.read_continuation().await?;
            }
        }

        let report = match parse_input_report::<IE>(&self.buffer[self.cursor..self.bytes_read]) {
            Ok(report) => {
                self.cursor += report.len();
                report
            },
            Err(_) => { // This only happens if a packet is too short
                self.read_continuation().await?; // We read the continuation packet
                parse_input_report::<IE>(&self.buffer[self.cursor..self.bytes_read]).unwrap()
            }
        };

        Ok(Some(report))
    }

    async fn read_continuation(&mut self) -> Result<(), SensorError<IE>> {
        let pending_bytes = self.bytes_read - self.cursor;

        self.buffer.copy_within(
            self.cursor..self.cursor + pending_bytes, 
            0
        );

        let packet_len = self.interface
            .read_packet(&mut self.buffer[pending_bytes..])
            .await
            .map_err(|e| SensorError::InterfaceError(e))?;

        let header = &self.buffer[pending_bytes..pending_bytes + 4];
        if header[1] & 0x80 == 0 { // We must have the continuation bit
            return Err(SensorError::MalformedPacket)
        }

        // We don't actually store the header in the cargo
        self.buffer.copy_within(
            pending_bytes + 4.., 
            pending_bytes
        );

        self.bytes_read = pending_bytes + packet_len - 4;
        self.missing_bytes -= packet_len - 4; // We remove the new bytes from the expected total
        self.cursor = 0;

        Ok(())
    }
}