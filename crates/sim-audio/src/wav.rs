//! 32-bit float mono WAV export at 48 kHz, through the `hound` crate.
//!
//! Files hold pressure divided by one common scale factor (the peak of the mix), so that the mix peaks at
//! full scale (1.0) and all tracks keep their relative levels. The scale is returned as
//! [`WavReport::pa_per_full_scale`]: a file value `v` corresponds to `v * pa_per_full_scale` Pa.

use crate::{AudioError, OUTPUT_RATE_HZ};
use std::path::{Path, PathBuf};

/// Result of a WAV export.
#[derive(Debug, Clone, PartialEq)]
pub struct WavReport {
    /// Pressure in Pa corresponding to full scale (1.0) in every written file. 0 for a silent mix,
    /// in which case the files contain zeros.
    pub pa_per_full_scale: f64,
    /// Paths of the written files: one per track, then the mix.
    pub files: Vec<PathBuf>,
}

/// Largest absolute sample of a buffer, as f64. 0 for an empty buffer.
pub fn peak_abs(samples: &[f32]) -> f64 {
    samples
        .iter()
        .fold(0.0f64, |m, &x| m.max(f64::from(x).abs()))
}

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

/// Turns a file-name fragment into a safe ASCII name: alphanumerics, `-` and `_` are kept, other characters
/// become `_`.
fn sanitize(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// Writes `<dir>/<basename>_<track>.wav` for every track, then `<dir>/<basename>_mix.wav`.
///
/// All files share one scale factor, the peak of `mix`, so `pa_per_full_scale` is the peak in Pa.
pub fn write_tracks(
    dir: &Path,
    basename: &str,
    tracks: &[(String, Vec<f32>)],
    mix: &[f32],
) -> Result<WavReport, AudioError> {
    let peak = peak_abs(mix);
    let pa_per_full_scale = peak;
    let scale = if peak > 0.0 { (1.0 / peak) as f32 } else { 0.0 };
    std::fs::create_dir_all(dir)?;
    let mut files = Vec::with_capacity(tracks.len() + 1);
    let scaled = |x: &[f32]| x.iter().map(|&v| v * scale).collect::<Vec<f32>>();
    for (name, samples) in tracks {
        let path = dir.join(format!("{}_{}.wav", sanitize(basename), sanitize(name)));
        write_mono_f32(&path, &scaled(samples))?;
        files.push(path);
    }
    let mix_path = dir.join(format!("{}_mix.wav", sanitize(basename)));
    write_mono_f32(&mix_path, &scaled(mix))?;
    files.push(mix_path);
    Ok(WavReport {
        pa_per_full_scale,
        files,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("sim-audio-test-{}-{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn round_trip_through_hound() {
        let dir = temp_dir("roundtrip");
        let exhaust: Vec<f32> = (0..480).map(|n| (n as f32 * 0.01).sin() * 0.002).collect();
        let intake: Vec<f32> = (0..480).map(|n| (n as f32 * 0.02).cos() * 0.001).collect();
        let mix: Vec<f32> = exhaust.iter().zip(&intake).map(|(a, b)| a + b).collect();
        let tracks = vec![
            ("exhaust".to_owned(), exhaust.clone()),
            ("intake".to_owned(), intake.clone()),
        ];
        let report = write_tracks(&dir, "run 1", &tracks, &mix).unwrap();
        let peak = peak_abs(&mix);
        assert!((report.pa_per_full_scale - peak).abs() < 1e-12);
        assert_eq!(report.files.len(), 3);

        let mut r = hound::WavReader::open(&report.files[2]).unwrap();
        let spec = r.spec();
        assert_eq!(spec.sample_rate, 48_000);
        assert_eq!(spec.channels, 1);
        assert_eq!(spec.bits_per_sample, 32);
        assert_eq!(spec.sample_format, hound::SampleFormat::Float);
        let back: Vec<f32> = r.samples::<f32>().map(|s| s.unwrap()).collect();
        assert_eq!(back.len(), mix.len());
        let scale = (1.0 / peak) as f32;
        for (b, m) in back.iter().zip(&mix) {
            assert!((b - m * scale).abs() < 1e-6);
        }
        // Peak of the mix file is full scale.
        assert!((peak_abs(&back) - 1.0).abs() < 1e-6);

        let mut r = hound::WavReader::open(&report.files[0]).unwrap();
        let back_exh: Vec<f32> = r.samples::<f32>().map(|s| s.unwrap()).collect();
        assert!((back_exh[100] - exhaust[100] * scale).abs() < 1e-6);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn silent_mix_reports_zero_scale() {
        let dir = temp_dir("silent");
        let silent = vec![0.0f32; 16];
        let report = write_tracks(&dir, "s", &[("a".to_owned(), silent.clone())], &silent).unwrap();
        assert_eq!(report.pa_per_full_scale, 0.0);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
