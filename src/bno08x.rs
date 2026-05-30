use crate::{bno08x::sensor_report::{Pickup, Shake, SleepState, Stability}, common::HEADER_SIZE, interface::Interface};

mod sensor_report;

use self::{
    sensor_report::SensorReport
};

const MAX_SIZE_SEND_MESSAGE: usize = 256;
const MAX_SIZE_RECEIVE_MESSAGE: usize = 256;

const NB_CHANNEL: usize = 6;

pub enum SensorError<IE> {
    // Error originating from the communication interface
    InterfaceError(IE),
    // Error when receiving a non-sensical packet
    MalformedPacket
}

pub struct BNO08X<I: Interface> {
    interface: I,

    sequence_numbers: [u8; NB_CHANNEL],
    send_buffer: [u8; MAX_SIZE_SEND_MESSAGE],
    receive_buffer: [u8; MAX_SIZE_RECEIVE_MESSAGE],

    accelerometer: [f32; 3],

    gyroscope: [f32; 3],

    magnetic_field: [f32; 3],

    linear_acceleration: [f32; 3],

    rotation_vector: [f32; 4],
    rotation_vector_accuracy: f32,

    gravity: [f32; 3],

    uncalibrated_gyroscope: [f32; 3],
    uncalibrated_gyroscope_bias: [f32; 3],

    game_rotation_vector: [f32; 4],

    geomagnetic_rotation_vector: [f32; 4],
    geomagnetic_rotation_vector_accuracy: f32,

    pressure: f32,

    ambient_light: f32,

    humidity: f32,

    proximity: f32,

    temperature: f32,

    uncalibrated_magnetic_field: [f32; 3],
    uncalibrated_magnetic_field_bias: [f32; 3],

    tap_detector: u8,

    steps: u16,
    step_latency: u32,

    significant_motion: bool,

    stability: Stability,

    raw_accelerometer: [i16; 3],
    raw_accelerometer_timestamp: u32,

    raw_gyroscope: [i16; 3],
    raw_gyroscope_temperature: u16,
    raw_gyroscope_timestamp: u32,

    raw_magnetometer: [i16; 3],
    raw_magnetometer_timestamp: u32,

    step_detector_latency: u32,

    shake: Shake,

    flip: bool,

    pickup: Pickup,

    stable: bool,

    sleep_state: SleepState,

    tilt: bool,

    in_pocket: bool,

    circle: bool,

    heart_rate: u16,

    arvr_stabilized_rotation_vector: [f32; 4],
    arvr_stabilized_rotation_vector_accuracy: f32,

    arvr_stabilized_game_rotation_vector: [f32; 4]
}

impl<I: Interface> BNO08X<I> {
    pub fn new(interface: I) -> BNO08X<I> {
        Self {
            interface,
            sequence_numbers: [0; NB_CHANNEL],
            send_buffer: [0; MAX_SIZE_SEND_MESSAGE],
            receive_buffer: [0; MAX_SIZE_RECEIVE_MESSAGE],

            accelerometer: [0.0; 3],

            gyroscope: [0.0; 3],

            magnetic_field: [0.0; 3],

            linear_acceleration: [0.0; 3],
            
            rotation_vector: [0.0; 4],
            rotation_vector_accuracy: 0.0,

            gravity: [0.0; 3],

            uncalibrated_gyroscope: [0.0; 3],
            uncalibrated_gyroscope_bias: [0.0; 3],

            game_rotation_vector: [0.0; 4],

            geomagnetic_rotation_vector: [0.0; 4],
            geomagnetic_rotation_vector_accuracy: 0.0,

            pressure: 0.0,

            ambient_light: 0.0,

            humidity: 0.0,

            proximity: 0.0,

            temperature: 0.0,

            uncalibrated_magnetic_field: [0.0; 3],
            uncalibrated_magnetic_field_bias: [0.0; 3],

            tap_detector: 0,

            steps: 0,
            step_latency: 0,

            significant_motion: false,

            stability: Stability::Unknown,

            raw_accelerometer: [0; 3],
            raw_accelerometer_timestamp: 0,

            raw_gyroscope: [0; 3],
            raw_gyroscope_temperature: 0,
            raw_gyroscope_timestamp: 0,

            raw_magnetometer: [0; 3],
            raw_magnetometer_timestamp: 0,

            step_detector_latency: 0,

            shake: Shake::empty(),

            flip: false,

            pickup: Pickup::None,

            stable: false,

            sleep_state: SleepState::HardWake,

            tilt: false,

            in_pocket: false,

            circle: false,

            heart_rate: 0,

            arvr_stabilized_rotation_vector: [0.0; 4],
            arvr_stabilized_rotation_vector_accuracy: 0.0,

            arvr_stabilized_game_rotation_vector: [0.0; 4],
        }
    }

    pub fn free_interface(self) -> I {
        self.interface
    }
}

impl <I, IE> BNO08X<I>
where 
    I: Interface<InterfaceError = IE>,
    IE: core::fmt::Debug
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
        report: SensorReport,
        interval_ms: u16,
    ) -> Result<(), SensorError<IE>> {
        let interval_micro = interval_ms as u32 * 1000;

        let mut body = [0u8; 17];

        body[0] = 0xFD; // Set Feature command
        body[1] = report.into(); // Feature Report ID
        body[5..9].copy_from_slice(&interval_micro.to_le_bytes());
        
        self.send_message(2, &body).await
    }
}

// This is the accessor impl block
impl<I: Interface> BNO08X<I> {
    pub fn accelerometer(&self) -> &[f32; 3] {
        &self.accelerometer
    }

    pub fn gyroscope(&self) -> &[f32; 3] {
        &self.gyroscope
    }

    pub fn magnetic_field(&self) -> &[f32; 3] {
        &self.magnetic_field
    }

    pub fn linear_acceleration(&self) -> &[f32; 3] {
        &self.linear_acceleration
    }

    pub fn rotation_vector(&self) -> (&[f32; 4], f32) {
        (&self.rotation_vector, self.rotation_vector_accuracy)
    }

    pub fn gravity(&self) -> &[f32; 3] {
        &self.gravity
    }
}