use core::error::Error;

use crate::{bno08x::{channel::Channel, packet_iterator::PacketIterator}, common::HEADER_SIZE, shtp_interface::ShtpInterface};

mod sensor;
mod sensor_report;
mod packet_iterator;
mod channel;

use self::{
    sensor::Sensor
};

const MAX_SIZE_SEND_MESSAGE: usize = 64;
const NB_CHANNEL: usize = 6;

#[derive(Debug)]
pub enum SensorError<IE: Error> {
    // Error originating from the communication ShtpInterface
    InterfaceError(IE),
    // Error when receiving a non-sensical packet
    MalformedPacket
}
pub enum BnoEvent<'a, IE: Error> {
    SensorData(PacketIterator<'a, IE>),
    Control,
    System
}

pub struct BNO08X<I: ShtpInterface> {
    interface: I,

    sequence_numbers: [u8; NB_CHANNEL],
    send_buffer: [u8; MAX_SIZE_SEND_MESSAGE],
}

impl<I: ShtpInterface> BNO08X<I> {
    pub fn new(interface: I) -> BNO08X<I> {
        Self {
            interface,
            sequence_numbers: [0; NB_CHANNEL],
            send_buffer: [0; MAX_SIZE_SEND_MESSAGE],
        }
    }

    pub fn free_interface(self) -> I {
        self.interface
    }
}

impl <I, IE> BNO08X<I>
where 
    I: ShtpInterface<InterfaceError = IE>,
    IE: Error
{
    async fn send_message(
        &mut self, 
        channel: u8,
        body: &[u8]
    ) -> Result<(), SensorError<IE>> {
        let length = body.len() as u16;

        let sequence_number = self.sequence_numbers[channel as usize];
        self.sequence_numbers[channel as usize] += 1;

        // Building the header
        self.send_buffer[0..2].copy_from_slice(&length.to_le_bytes());
        self.send_buffer[2] = channel;
        self.send_buffer[3] = sequence_number;
        
        // Setting the body
        self.send_buffer[HEADER_SIZE..length as usize + HEADER_SIZE].copy_from_slice(body);

        // Sending the packet
        self.interface.send_packet(&self.send_buffer[..length as usize + HEADER_SIZE])
            .await
            .map_err(|e| SensorError::InterfaceError(e))
    }

    pub async fn enable_sensor_report(
        &mut self, 
        report: Sensor,
        interval_ms: u16,
    ) -> Result<(), SensorError<IE>> {
        let interval_micro = interval_ms as u32 * 1000;

        let mut body = [0u8; 17];

        body[0] = 0xFD; // Set Feature command
        body[1] = report.into(); // Feature Report ID
        body[5..9].copy_from_slice(&interval_micro.to_le_bytes());
        
        self.send_message(2, &body).await
    }

    pub async fn read_packets<'a>(
        &'a mut self,
        buffer: &'a mut [u8; 256]
    ) -> Result<BnoEvent<'a, IE>, SensorError<IE>> 
    {
        let bytes_read = self.interface.read_packet(buffer)
            .await
            .map_err(|e| SensorError::InterfaceError(e))?;

        let header = &buffer[..4];

        let channel = Channel::try_from(header[2])
            .map_err(|_| SensorError::MalformedPacket)?;

        let value = match channel {
            Channel::Command => todo!(),
            Channel::Executable => todo!(),
            Channel::Control => todo!(),
            Channel::InputReports => {
                let packet_iter = PacketIterator::new(&mut buffer[..bytes_read]);
                BnoEvent::SensorData(packet_iter)
            },
            Channel::WakeInputReports => todo!(),
            Channel::GyroRotationVector => todo!(),
        };
        Ok(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(thiserror::Error, Debug)]
    enum MockError {}

    // A fake ShtpInterface that pretends to be the SPI/I2C bus
    struct MockInterface {
        fake_rx_data: [u8; 18],
    }

    #[maybe_async::maybe_async(AFIT)]
    impl ShtpInterface for MockInterface {
        type InterfaceError = MockError;

        async fn init(&mut self) -> Result<(), Self::InterfaceError> {
            Ok(())
        }

        async fn read_packet(&mut self, buffer: &mut [u8]) -> Result<usize, Self::InterfaceError> {
            // Simulate reading a 16-byte SHTP packet into the user's buffer
            let len = self.fake_rx_data.len();
            buffer[..len].copy_from_slice(&self.fake_rx_data);
            Ok(len)
        }

        async fn send_packet(&mut self, _data: &[u8]) -> Result<(), Self::InterfaceError> {
            Ok(())
        }
    }

    #[tokio::test]
    async fn test_rotation_vector() {
        use sensor_report::SensorReport;
        // Mock a 18-byte packet: 4 bytes SHTP header + 14 bytes Rotation Vector payload
        let mut mock_packet = [0u8; 18];
        mock_packet[0] = 18; // SHTP Length Low Byte
        mock_packet[2] = 3;  // SHTP Channel (e.g., Sensor Reports)

        mock_packet[4..18].copy_from_slice(&[
            0x05,           // Report ID
            0,              // Sequence number
            0b0000_0011,    // Status
            0,              // Delay
            0,              // i LSB
            0x20,           // i MSB
            0,              // j LSB
            0x20,           // j MSB
            0,              // k LSB
            0x20,           // k MSB
            0,              // real LSB
            0x20,           // real MSB
            0x9A,           // Accuracy LSB
            0x01            // Accuracy MSB
        ]);
        
        let mock_interface = MockInterface { fake_rx_data: mock_packet };
        let mut bno = BNO08X::new(mock_interface);
        
        let mut scratch = [0u8; 256];
        
        let response = bno.read_packets(&mut scratch)
            .await
            .unwrap();
        
        match response {
            BnoEvent::SensorData(packet_iter) => {
                for report in packet_iter {
                    match report {
                        SensorReport::RotationVector { quaternions, accuracy } => {
                            assert_eq!(quaternions, [0.5; 4]);
                            assert_eq!(accuracy, 0.10009765625);
                        }
                        _ => panic!()
                    }
                }
            }
            _ => panic!()
        }
        
        
    }
}