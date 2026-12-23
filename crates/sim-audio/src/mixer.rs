//! Named tracks with per-track gain, mute and solo, and a master gain. All signals are in Pa.
//!
//! Gains are dimensionless. The track signals are not modified by the mixer; gains, mute, solo and
//! master gain apply only to the sum returned by [`Mixer::mix`].
//!
//! The optional soft limiter is a non-physical [SE] stage (y = c tanh(x / c)). It is OFF by default,
//! and when enabled it alters the mix away from the calibrated Pa values.

use crate::AudioError;

/// One named track and its mixing state.
#[derive(Debug, Clone, PartialEq)]
pub struct MixerTrack {
    /// Track name, unique within a mixer.
    pub name: String,
    /// Linear gain, dimensionless. Default 1.
    pub gain: f64,
    /// Muted tracks are excluded from the mix.
    pub muted: bool,
    /// When any track is soloed, only soloed (and not muted) tracks are audible.
    pub soloed: bool,
}

/// Summing mixer with per-track gain, mute and solo, master gain and an optional [SE] soft limiter.
#[derive(Debug, Clone)]
pub struct Mixer {
    tracks: Vec<MixerTrack>,
    master_gain: f64,
    limiter_ceiling_pa: Option<f64>,
}

impl Mixer {
    /// Creates a mixer with one unity-gain track per name, in the given order, and no limiter.
    pub fn new<S: AsRef<str>>(names: &[S]) -> Self {
        Self {
            tracks: names
                .iter()
                .map(|n| MixerTrack {
                    name: n.as_ref().to_owned(),
                    gain: 1.0,
                    muted: false,
                    soloed: false,
                })
                .collect(),
            master_gain: 1.0,
            limiter_ceiling_pa: None,
        }
    }

    /// Tracks in mixing order.
    pub fn tracks(&self) -> &[MixerTrack] {
        &self.tracks
    }

    /// Master gain, dimensionless.
    pub fn master_gain(&self) -> f64 {
        self.master_gain
    }

    /// Sets the master gain, dimensionless.
    pub fn set_master_gain(&mut self, gain: f64) {
        self.master_gain = gain;
    }

    /// Sets the linear gain of a track.
    ///
    /// # Errors
    /// Returns [`AudioError::UnknownTrack`] if the name does not exist.
    pub fn set_gain(&mut self, name: &str, gain: f64) -> Result<(), AudioError> {
        self.track_mut(name)?.gain = gain;
        Ok(())
    }

    /// Mutes or unmutes a track.
    ///
    /// # Errors
    /// Returns [`AudioError::UnknownTrack`] if the name does not exist.
    pub fn set_mute(&mut self, name: &str, muted: bool) -> Result<(), AudioError> {
        self.track_mut(name)?.muted = muted;
        Ok(())
    }

    /// Solos or unsolos a track.
    ///
    /// # Errors
    /// Returns [`AudioError::UnknownTrack`] if the name does not exist.
    pub fn set_solo(&mut self, name: &str, soloed: bool) -> Result<(), AudioError> {
        self.track_mut(name)?.soloed = soloed;
        Ok(())
    }

    /// Enables the non-physical [SE] soft limiter with the given ceiling in Pa, or disables it with `None`.
    pub fn set_soft_limiter(&mut self, ceiling_pa: Option<f64>) {
        self.limiter_ceiling_pa = ceiling_pa;
    }

    /// Index of the named track.
    ///
    /// # Errors
    /// Returns [`AudioError::UnknownTrack`] if the name does not exist.
    pub fn index_of(&self, name: &str) -> Result<usize, AudioError> {
        self.tracks
            .iter()
            .position(|t| t.name == name)
            .ok_or_else(|| AudioError::UnknownTrack(name.to_owned()))
    }

    fn track_mut(&mut self, name: &str) -> Result<&mut MixerTrack, AudioError> {
        let i = self.index_of(name)?;
        Ok(&mut self.tracks[i])
    }

    /// Whether track `i` contributes to the mix, applying mute and solo.
    pub fn is_audible(&self, i: usize) -> bool {
        let any_solo = self.tracks.iter().any(|t| t.soloed);
        let t = &self.tracks[i];
        !t.muted && (!any_solo || t.soloed)
    }

    /// Sums the audible tracks, in Pa, given one buffer per track in mixer order.
    ///
    /// # Errors
    /// Returns [`AudioError::LengthMismatch`] if the number of buffers differs from the number of tracks,
    /// or if the buffers do not all have the same length.
    pub fn mix(&self, tracks: &[Vec<f32>]) -> Result<Vec<f32>, AudioError> {
        if tracks.len() != self.tracks.len() {
            return Err(AudioError::LengthMismatch {
                expected: self.tracks.len(),
                got: tracks.len(),
            });
        }
        let len = tracks.first().map_or(0, Vec::len);
        if let Some(bad) = tracks.iter().find(|b| b.len() != len) {
            return Err(AudioError::LengthMismatch {
                expected: len,
                got: bad.len(),
            });
        }
        let mut out = vec![0.0f32; len];
        for (i, buf) in tracks.iter().enumerate() {
            if !self.is_audible(i) {
                continue;
            }
            let g = self.tracks[i].gain * self.master_gain;
            for (o, &x) in out.iter_mut().zip(buf) {
                *o += (g * f64::from(x)) as f32;
            }
        }
        if let Some(c) = self.limiter_ceiling_pa {
            for o in &mut out {
                *o = (c * (f64::from(*o) / c).tanh()) as f32;
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn buffers() -> Vec<Vec<f32>> {
        vec![
            vec![1.0, 2.0, 3.0],
            vec![10.0, 20.0, 30.0],
            vec![100.0, 200.0, 300.0],
        ]
    }

    #[test]
    fn default_mix_is_plain_sum() {
        let m = Mixer::new(&["exhaust", "intake", "structure"]);
        assert_eq!(m.mix(&buffers()).unwrap(), vec![111.0, 222.0, 333.0]);
    }

    #[test]
    fn track_and_master_gains_apply() {
        let mut m = Mixer::new(&["exhaust", "intake", "structure"]);
        m.set_gain("intake", 0.5).unwrap();
        m.set_master_gain(2.0);
        let y = m.mix(&buffers()).unwrap();
        // (1 + 5 + 100) * 2 = 212 for the first sample.
        assert!((y[0] - 212.0).abs() < 1e-4);
        assert!((y[2] - 2.0 * (3.0 + 15.0 + 300.0)).abs() < 1e-3);
    }

    #[test]
    fn mute_removes_track() {
        let mut m = Mixer::new(&["a", "b", "c"]);
        m.set_mute("b", true).unwrap();
        assert_eq!(m.mix(&buffers()).unwrap(), vec![101.0, 202.0, 303.0]);
    }

    #[test]
    fn solo_keeps_only_soloed_tracks_and_mute_wins() {
        let mut m = Mixer::new(&["a", "b", "c"]);
        m.set_solo("a", true).unwrap();
        m.set_solo("c", true).unwrap();
        assert_eq!(m.mix(&buffers()).unwrap(), vec![101.0, 202.0, 303.0]);
        m.set_mute("c", true).unwrap();
        assert_eq!(m.mix(&buffers()).unwrap(), vec![1.0, 2.0, 3.0]);
        assert!(!m.is_audible(1));
    }

    #[test]
    fn unknown_track_is_an_error() {
        let mut m = Mixer::new(&["a"]);
        assert!(matches!(
            m.set_gain("zz", 1.0),
            Err(AudioError::UnknownTrack(_))
        ));
    }

    #[test]
    fn mismatched_buffers_are_an_error() {
        let m = Mixer::new(&["a", "b"]);
        assert!(m.mix(&[vec![1.0], vec![1.0, 2.0]]).is_err());
        assert!(m.mix(&[vec![1.0]]).is_err());
    }

    #[test]
    fn soft_limiter_is_off_by_default_and_bounds_output_when_enabled() {
        let mut m = Mixer::new(&["a"]);
        let loud = vec![vec![1000.0f32, -1000.0]];
        assert_eq!(m.mix(&loud).unwrap(), vec![1000.0, -1000.0]);
        m.set_soft_limiter(Some(10.0));
        let y = m.mix(&loud).unwrap();
        assert!(y[0] <= 10.0 && y[0] > 9.99);
        assert!((y[1] + y[0]).abs() < 1e-4);
    }
}
