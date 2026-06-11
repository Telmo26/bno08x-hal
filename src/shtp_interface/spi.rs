use core::{error::Error, fmt::Display};

use embedded_hal::digital::OutputPin;
use embedded_hal_async::{
    delay::DelayNs, digital::Wait, spi::SpiBus
};

use crate::{common::{HEADER_SIZE, parse_header}, shtp_interface::ShtpInterface};

#[derive(Debug)]
pub enum SpiError<PinE: Error> {
    PinError(PinE),
    InterruptError,
    ProtocolError
}

impl<PinE: Error> Error for SpiError<PinE> {}

impl<PinE: Error> Display for SpiError<PinE> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let string = match self {
            SpiError::PinError(_) => "Pin error in SPI interface",
            SpiError::InterruptError => "Interrupt error in SPI interface",
            SpiError::ProtocolError => "SPI protocol error",
        };
        write!(f, "{string}")
    }
}

pub struct ShtpSpi<SPI, CS, HINT, RST, WAKE> {
    spi: SPI,
    cs: CS,
    h_int: HINT,
    reset: RST,
    wake: WAKE,
}

impl <SPI, CS, HINT, RST, WAKE, PinError> ShtpSpi<SPI, CS, HINT, RST, WAKE>
where 
    SPI: SpiBus,
    CS: OutputPin<Error = PinError>,
    HINT: Wait,
    RST: OutputPin<Error = PinError>,
    WAKE: OutputPin<Error = PinError>,
    PinError: Error
{
    pub fn new(spi: SPI, cs: CS, h_int: HINT, reset: RST, wake: WAKE) -> ShtpSpi<SPI, CS, HINT, RST, WAKE> {
        let mut spi = Self {
            spi,
            cs,
            h_int,
            reset,
            wake
        };
        let _ = spi.wake.set_high();
        spi
    }

    async fn wait_for_hint(&mut self) -> Result<(), SpiError<PinError>> {
        self.h_int.wait_for_low()
            .await
            .map_err(|_| SpiError::InterruptError) 
    }

    async fn read_packet_data(&mut self, output_buffer: &mut [u8]) -> Result<usize, SpiError<PinError>> {
        let mut packet_length = parse_header(&output_buffer);

        if packet_length > HEADER_SIZE && packet_length < output_buffer.len() {
            for word in output_buffer[HEADER_SIZE..packet_length].iter_mut() {
                *word = 0;
            }

            let success = self.spi
                .read(&mut output_buffer[HEADER_SIZE..packet_length])
                .await
                .is_ok();

            if !success { packet_length = 0 }
        } else { packet_length = 0; }

        Ok(packet_length)
    }
}

#[maybe_async::maybe_async(AFIT)]
impl<SPI, CS, HINT, RST, WAKE, PinError> ShtpInterface for ShtpSpi<SPI, CS, HINT, RST, WAKE>
where 
    SPI: SpiBus,
    CS: OutputPin<Error = PinError>,
    HINT: Wait,
    RST: OutputPin<Error = PinError>,
    WAKE: OutputPin<Error = PinError>,
    PinError: Error
{
    type InterfaceError = SpiError<PinError>;

    async fn init(&mut self, delay_source: &mut impl DelayNs) -> Result<(), Self::InterfaceError> {
        // These should be set high by the user, but we make sure they are
        self.cs.set_high().map_err(SpiError::PinError)?;
        self.reset.set_high().map_err(SpiError::PinError)?;

        // We initialize the the sensor
        // See section 6.5.3 for SPI init
        self.reset.set_low().map_err(SpiError::PinError)?;
        delay_source.delay_ns(10).await;
        self.reset.set_high().map_err(SpiError::PinError)?;

        // We wait until the internal initialization is done
        delay_source.delay_ms(90).await;
        self.wait_for_hint().await
    }

    async fn read_packet(&mut self, output_buffer: &mut [u8]) -> Result<usize, Self::InterfaceError> {
        output_buffer[..HEADER_SIZE].fill(0);

        // We wait for the sensor
        self.wait_for_hint().await?;

        // We signal the beginning of the transaction
        self.cs.set_low().map_err(SpiError::PinError)?;

        // We read the header
        let success = self.spi
            .read(&mut output_buffer[..HEADER_SIZE])
            .await
            .is_ok();

        if !success {
            // We release the sensor
            self.cs.set_high().map_err(SpiError::PinError)?;
            return Err(SpiError::ProtocolError)
        }

        let packet_length = self.read_packet_data(output_buffer).await?;

        // The transaction is over
        self.cs.set_high().map_err(SpiError::PinError)?;

        Ok(packet_length)
    }

    async fn send_packet(&mut self, packet: &[u8]) -> Result<(), Self::InterfaceError> {
        self.wake.set_low().map_err(SpiError::PinError)?;

        self.wait_for_hint().await?;

        // We signal the beginning of the transaction
        self.cs.set_low().map_err(SpiError::PinError)?;

        let result = self.spi.write(packet)
            .await
            .map_err(|_| SpiError::ProtocolError);

        let result2 = self.spi.flush()
            .await
            .map_err(|_| SpiError::ProtocolError);

        // The transaction is over
        self.cs.set_high().map_err(SpiError::PinError)?;
        self.wake.set_high().map_err(SpiError::PinError)?;

        if result.is_ok() {
            result2
        } else {
            result
        }
    }
}