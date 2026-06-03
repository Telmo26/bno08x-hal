#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    Command = 0,
    Executable,
    Control,
    InputReports,
    WakeInputReports,
    GyroRotationVector
}

impl TryFrom<u8> for Channel {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        use Channel::*;
        match value {
            0 => Ok(Command),
            1 => Ok(Executable),
            2 => Ok(Control),
            3 => Ok(InputReports),
            4 => Ok(WakeInputReports),
            5 => Ok(GyroRotationVector),
            _ => Err(())
        }
    }
}