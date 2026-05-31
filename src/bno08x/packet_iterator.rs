use core::{error::Error, marker::PhantomData};

use crate::{bno08x::sensor_report::{SensorReport, parse_input_report}};

pub struct PacketIterator<'a, IE: Error> {
    buffer: &'a mut [u8],
    cursor: usize,
    marker: PhantomData<IE>
}

impl<'a, IE: Error> Iterator for PacketIterator<'a, IE> {
    type Item = SensorReport;

    fn next(&mut self) -> Option<Self::Item> {
        if self.cursor >= self.buffer.len() {
            return None
        }

        let header = &self.buffer[self.cursor..self.cursor+4];
        self.cursor += 4;

        let report = parse_input_report::<IE>(&self.buffer[self.cursor..])
            .ok()?;
        self.cursor += report.len();
        Some(report)
    }
}

impl <'a, IE: Error> PacketIterator<'a, IE> {
    pub fn new(buffer: &'a mut [u8]) -> PacketIterator<'a, IE> {
        Self {
            buffer,
            cursor: 0,
            marker: PhantomData,
        }
    }
}