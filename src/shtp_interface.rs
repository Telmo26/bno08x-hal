use crate::common::HEADER_SIZE;

mod spi;

#[maybe_async::maybe_async(AFIT)]
pub trait ShtpInterface {
    type InterfaceError;
    
    fn init(&mut self) -> impl Future<Output = Result<(), Self::InterfaceError>>;

    fn read_packet(
        &mut self, 
        output_buffer: &mut [u8]
    ) -> impl Future<Output = Result<usize, Self::InterfaceError>>;

    fn send_packet(
        &mut self, 
        packet: &[u8]
    ) -> impl Future<Output = Result<(), Self::InterfaceError>>;

    fn parse_header(packet: &[u8]) -> (bool, usize) {
        if packet.len() < HEADER_SIZE {
            return (false, 0); // This is an invalid packet
        }

        let header = &packet[0..HEADER_SIZE];

        let is_continuation = (header[1] & 0x80) == 1;
        let length = u16::from_le_bytes([header[0], header[1] & 0x7F]);

        (is_continuation, length as usize)
    }
}