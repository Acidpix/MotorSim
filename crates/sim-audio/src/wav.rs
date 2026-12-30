//! 32-bit float mono WAV export at 48 kHz, through the `hound` crate.

use crate::{AudioError, OUTPUT_RATE_HZ};
use std::path::Path;

/// Writes one mono 32-bit float WAV file at 48 kHz.
///
/// # Errors
/// Returns [`AudioError::Wav`] on encoder failure.
pub fn write_mono_f32(path: &Path, samples: &[f32]) -> Result<(), AudioError> {
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: OUTPUT_RATE_HZ as u32,
        bits_per_sample: 32,
        sample_format: hound::SampleFormat::Float,
    };
    let mut w = hound::WavWriter::create(path, spec)?;
    for &s in samples {
        w.write_sample(s)?;
    }
    w.finalize()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_through_hound() {
        let path = std::env::temp_dir().join(format!("sim-audio-test-{}.wav", std::process::id()));
        let samples: Vec<f32> = (0..480).map(|n| (n as f32 * 0.01).sin() * 0.002).collect();
        write_mono_f32(&path, &samples).unwrap();
        let mut r = hound::WavReader::open(&path).unwrap();
        let spec = r.spec();
        assert_eq!((spec.sample_rate, spec.channels, spec.bits_per_sample, spec.sample_format), (48_000, 1, 32, hound::SampleFormat::Float));
        let back: Vec<f32> = r.samples::<f32>().map(|s| s.unwrap()).collect();
        assert_eq!(back, samples);
        let _ = std::fs::remove_file(&path);
    }
}
