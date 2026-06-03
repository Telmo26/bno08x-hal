use core::error::Error;

use crate::{bno08x::{channel::Channel, report_iterator::ReportIterator, sensor::FeatureFlags}, common::{HEADER_SIZE, parse_header}, shtp_interface::ShtpInterface};

mod sensor;
mod sensor_report;
mod report_iterator;
mod channel;

use self::{
    sensor::Sensor
};

pub use {
    sensor_report::*,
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
pub enum BnoEvent<'a, IF, IE>
where 
    IF: ShtpInterface<InterfaceError = IE>,
    IE: Error
{
    SensorData(ReportIterator<'a, IF, IE>),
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

    pub async fn enable_simplified_sensor_report(
        &mut self,
        report: Sensor,
        interval_ms: u16
    ) -> Result<(), SensorError<IE>> {
        self.enable_full_sensor_report(
            report, 
            FeatureFlags::empty(), 
            0, 
            interval_ms, 
            0, 
            0
        ).await
    }

    pub async fn enable_full_sensor_report(
        &mut self, 
        report: Sensor,
        feature_flags: FeatureFlags,
        change_sensitivity: u16,
        interval_ms: u16,
        batch_interval_ms: u16,
        sensor_specific: u32,
    ) -> Result<(), SensorError<IE>> {
        let interval_micro = interval_ms as u32 * 1000;
        let batch_interval_micro = batch_interval_ms as u32 * 1000;

        let mut body = [0u8; 17];

        body[0] = 0xFD; // Set Feature command
        body[1] = report.into(); // Feature Report ID
        body[2] = feature_flags.bits();
        body[3..5].copy_from_slice(&change_sensitivity.to_le_bytes());
        body[5..9].copy_from_slice(&interval_micro.to_le_bytes());
        body[9..13].copy_from_slice(&batch_interval_micro.to_le_bytes());
        body[13..17].copy_from_slice(&sensor_specific.to_le_bytes());
        
        self.send_message(2, &body).await
    }

    pub async fn read_packets<'a>(
        &'a mut self,
        buffer: &'a mut [u8]
    ) -> Result<BnoEvent<'a, I, IE>, SensorError<IE>> 
    {
        let bytes_read = self.interface.read_packet(buffer)
            .await
            .map_err(|e| SensorError::InterfaceError(e))?;

        let header = &buffer[..4];

        let channel = Channel::try_from(header[2])
            .map_err(|_| SensorError::MalformedPacket)?;

        let missing_bytes = parse_header(header) - bytes_read;

        let value = match channel {
            Channel::Command => todo!(),
            Channel::Executable => todo!(),
            Channel::Control => todo!(),
            Channel::InputReports => {
                let packet_iter = ReportIterator::new(
                    &mut self.interface, 
                    buffer, 
                    bytes_read, 
                    missing_bytes
                );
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
    use embedded_hal_async::delay::DelayNs;

use super::*;
    #[tokio::test]
    async fn test_rotation_vector() {
        #[derive(thiserror::Error, Debug)]
        enum MockError {}

        // A fake ShtpInterface that pretends to be the SPI/I2C bus
        struct MockInterface {
            fake_rx_data: [u8; 18],
        }

        #[maybe_async::maybe_async(AFIT)]
        impl ShtpInterface for MockInterface {
            type InterfaceError = MockError;

            async fn init(&mut self, _timer: &mut impl DelayNs) -> Result<(), Self::InterfaceError> {
                Ok(())
            }

            async fn read_packet(&mut self, buffer: &mut [u8]) -> Result<usize, Self::InterfaceError> {
                // Simulate reading a 18-byte SHTP packet into the user's buffer
                let len = self.fake_rx_data.len();
                buffer[..len].copy_from_slice(&self.fake_rx_data);
                Ok(len)
            }

            async fn send_packet(&mut self, _data: &[u8]) -> Result<(), Self::InterfaceError> {
                Ok(())
            }
        }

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
        
        let mut scratch = [0u8; 18];
        
        let response = bno.read_packets(&mut scratch)
            .await
            .unwrap();
        
        match response {
            BnoEvent::SensorData(mut packet_iter) => {
                while let Some(report) = packet_iter.next().await.unwrap() {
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

    #[tokio::test]
    async fn test_two_rotation_vectors() {
        #[derive(thiserror::Error, Debug)]
        enum MockError {}

        // A fake ShtpInterface that pretends to be the SPI/I2C bus
        #[derive(Debug)]
        struct MockInterface {
            mock1: [u8; 18],
            mock2: [u8; 18],
            sent1: bool
        }

        #[maybe_async::maybe_async(AFIT)]
        impl ShtpInterface for MockInterface {
            type InterfaceError = MockError;

            async fn init(&mut self, _timer: &mut impl DelayNs) -> Result<(), Self::InterfaceError> {
                Ok(())
            }

            async fn read_packet(&mut self, buffer: &mut [u8]) -> Result<usize, Self::InterfaceError> {
                if !self.sent1 {
                    buffer[..18].copy_from_slice(&self.mock1);
                    self.sent1 = true;
                } else {
                    buffer[..18].copy_from_slice(&self.mock2);
                }

                Ok(18)
            }

            async fn send_packet(&mut self, _data: &[u8]) -> Result<(), Self::InterfaceError> {
                Ok(())
            }
        }
        use sensor_report::SensorReport;

        // Mock two rotation vector reports coming in two different packets
        let mut mock_packet1 = [0u8; 18];
        mock_packet1[0] = 18 + 14; // SHTP Length Low Byte
        mock_packet1[2] = 3;  // SHTP Channel (e.g., Sensor Reports)

        mock_packet1[4..18].copy_from_slice(&[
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

        let mut mock_packet2 = [0u8; 18];
        mock_packet2[0] = 18; // SHTP Length Low Byte
        mock_packet2[1] = 0x80; // The continuation flag
        mock_packet2[2] = 3;  // SHTP Channel (e.g., Sensor Reports)
        mock_packet2[3] = 1;  // Sequence number

        mock_packet2[4..18].copy_from_slice(&[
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

        let mock_interface = MockInterface { mock1: mock_packet1, mock2: mock_packet2, sent1: false };
        let mut bno = BNO08X::new(mock_interface);
        
        let mut buffer = [0u8; 18];
        
        let response = bno.read_packets(&mut buffer)
            .await
            .unwrap();
        
        match response {
            BnoEvent::SensorData(mut packet_iter) => {
                while let Some(report) = packet_iter.next().await.unwrap() {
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

    #[tokio::test]
    async fn test_partial_second_record() {
        #[derive(thiserror::Error, Debug)]
        enum MockError {
            #[error("Invalid read for MockInterface")]
            InvalidRead
        }

        // A fake ShtpInterface that pretends to be the SPI/I2C bus
        struct MockInterface {
            first_packet: [u8; 4 + 14 + 4],
            second_packet: [u8; 4 + 10],
            current: usize
        }

        #[maybe_async::maybe_async(AFIT)]
        impl ShtpInterface for MockInterface {
            type InterfaceError = MockError;

            async fn init(&mut self, _timer: &mut impl DelayNs) -> Result<(), Self::InterfaceError> {
                Ok(())
            }

            async fn read_packet(&mut self, buffer: &mut [u8]) -> Result<usize, Self::InterfaceError> {
                if self.current == 0 {
                    buffer[..22].copy_from_slice(&self.first_packet);
                    self.current += 1;
                    Ok(22)
                } else if self.current == 1 {
                    buffer[..14].copy_from_slice(&self.second_packet);
                    self.current += 1;
                    Ok(14)                    
                } else {
                    Err(MockError::InvalidRead)
                }
            }

            async fn send_packet(&mut self, _data: &[u8]) -> Result<(), Self::InterfaceError> {
                Ok(())
            }
        }

        let report = [
            0x05,       // Report ID
            0x00,       // Seq number
            0x03,       // Status
            0x00,       // Delay
            0x00, 0x20, // i
            0x00, 0x20, // j
            0x00, 0x20, // k
            0x00, 0x20, // real
            0x9A, 0x01, // accuracy
        ];

        let mut first_packet = [0u8; 22];
        first_packet[0] = 32;
        first_packet[1] = 0;
        first_packet[2] = 3;
        first_packet[3] = 0;

        first_packet[4..18].copy_from_slice(&report[0..14]);
        first_packet[18..22].copy_from_slice(&report[0..4]);

        let mut second_packet = [0u8; 14];
        second_packet[0] = 14;
        second_packet[1] = 0x80;
        second_packet[2] = 3;
        second_packet[3] = 1;

        second_packet[4..14].copy_from_slice(&report[4..14]);

        let iface = MockInterface { first_packet, second_packet, current: 0 };
        let mut bno = BNO08X::new(iface);

        let mut buffer = [0u8; 22];
        {
            let response = bno.read_packets(&mut buffer)
            .await
            .unwrap();
        
            match response {
                BnoEvent::SensorData(mut packet_iter) => {
                    while let Some(report) = packet_iter.next().await.unwrap() {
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
        
        assert_eq!(bno.interface.current, 2);
    }
}