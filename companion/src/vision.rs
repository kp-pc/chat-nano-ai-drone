use protocol::UniversalMsg;

/// Global Shutter Camera VIO / Optical-Flow pipeline state.
pub struct VisionPipeline {
    pub last_confidence: f32,
    pub last_features: u16,
    pub vel_body_mps: [f32; 3],
}

impl Default for VisionPipeline {
    fn default() -> Self {
        Self::new()
    }
}

impl VisionPipeline {
    pub fn new() -> Self {
        Self {
            last_confidence: 0.0,
            last_features: 0,
            vel_body_mps: [0.0; 3],
        }
    }

    pub fn ingest(&mut self, msg: &UniversalMsg) {
        if let UniversalMsg::VisionOdometry {
            vel_body_mps,
            tracked_features,
            confidence,
            ..
        } = msg
        {
            self.vel_body_mps = *vel_body_mps;
            self.last_features = *tracked_features;
            self.last_confidence = *confidence;
        }
    }
}