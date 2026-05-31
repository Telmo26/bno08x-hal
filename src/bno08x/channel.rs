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
        match value {
            0..6 => unsafe {
                // SAFETY:
                // Every value above is matched to an enum variant
                Ok(core::mem::transmute(value))
            }
            _ => Err(())
        }
    }
}