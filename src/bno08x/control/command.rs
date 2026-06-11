#[repr(u8)]
pub enum Command {
    Errors = 1,
    Counter,
    Tare,
    Initialize,
    DCD = 6,
    MECal,
    DCDSave = 9,
    Oscillator,
    ClearDCDReset,
    Calibration,
    Bootloader,
    InteractiveCalibration
}