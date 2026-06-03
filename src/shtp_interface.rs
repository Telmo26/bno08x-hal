use embedded_hal_async::delay::DelayNs;

pub mod spi;

#[maybe_async::maybe_async(AFIT)]
pub trait ShtpInterface {
    type InterfaceError;
    
    fn init(
        &mut self,
        delay_source: &mut impl DelayNs
    ) -> impl Future<Output = Result<(), Self::InterfaceError>>;

    fn read_packet(
        &mut self, 
        output_buffer: &mut [u8]
    ) -> impl Future<Output = Result<usize, Self::InterfaceError>>;

    fn send_packet(
        &mut self, 
        packet: &[u8]
    ) -> impl Future<Output = Result<(), Self::InterfaceError>>;
}