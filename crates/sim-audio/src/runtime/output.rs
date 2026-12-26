//! Output backends: the real device (`cpal`) and a headless clock-driven sink for tests.

use sim_core::{t, tf};
use super::{CallbackMixer, RuntimeError};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Format of the output device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutputConfig {
    /// Device sample rate, Hz.
    pub sample_rate: u32,
    /// Device channel count.
    pub channels: usize,
}

/// Something that consumes the mixed audio at a steady clock.
///
/// The runtime first asks for the [`OutputConfig`] (to size the ring and the resampler), then hands
/// over the [`CallbackMixer`]. Dropping the returned guard stops the output.
pub trait OutputBackend: Send + 'static {
    /// Queries the device format.
    fn config(&mut self) -> Result<OutputConfig, RuntimeError>;
    /// Starts pulling audio through `mixer`. The returned guard stops the stream when dropped.
    fn start(self: Box<Self>, mixer: CallbackMixer) -> Result<Box<dyn Send>, RuntimeError>;
}

/// Headless backend: a thread drains the ring at a wall-clock-driven (optionally scaled) rate.
///
/// Used by the tests and by tools that run without an audio device.
#[derive(Debug, Clone)]
pub struct NullOutput {
    /// Simulated device rate, Hz.
    pub sample_rate: u32,
    /// Simulated channel count.
    pub channels: usize,
    /// Clock speed relative to the wall clock (1.0 = real time).
    pub speed: f64,
    /// When set, the first channel of everything the callback produced is appended here.
    pub capture: Option<Arc<Mutex<Vec<f32>>>>,
}

impl Default for NullOutput {
    fn default() -> Self {
        Self { sample_rate: 48_000, channels: 1, speed: 1.0, capture: None }
    }
}

struct NullGuard {
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl Drop for NullGuard {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

impl OutputBackend for NullOutput {
    fn config(&mut self) -> Result<OutputConfig, RuntimeError> {
        Ok(OutputConfig { sample_rate: self.sample_rate, channels: self.channels })
    }

    fn start(self: Box<Self>, mut mixer: CallbackMixer) -> Result<Box<dyn Send>, RuntimeError> {
        let stop = Arc::new(AtomicBool::new(false));
        let stop_t = Arc::clone(&stop);
        let join = std::thread::Builder::new()
            .name("pistonforge-null-audio".into())
            .spawn(move || {
                const CHUNK: usize = 1024;
                let mut buf = vec![0.0f32; CHUNK * self.channels];
                let t0 = Instant::now();
                let mut done: u64 = 0;
                while !stop_t.load(Ordering::Acquire) {
                    let due = (t0.elapsed().as_secs_f64() * self.sample_rate as f64 * self.speed) as u64;
                    while done < due {
                        let n = ((due - done) as usize).min(CHUNK);
                        mixer.process(&mut buf[..n * self.channels]);
                        if let Some(cap) = &self.capture {
                            if let Ok(mut v) = cap.lock() {
                                v.extend(buf[..n * self.channels].iter().step_by(self.channels));
                            }
                        }
                        done += n as u64;
                    }
                    sim_core::threads::sleep(Duration::from_micros(500));
                }
            })
            .map_err(|e| RuntimeError::Device(e.to_string()))?;
        Ok(Box::new(NullGuard { stop, join: Some(join) }))
    }
}

/// Real audio device through `cpal` (default output device, default configuration).
///
/// The `cpal` stream lives on a dedicated owner thread (streams are not `Send`), so the
/// [`Runtime`](super::Runtime) handle stays `Send`.
#[derive(Debug, Default)]
pub struct CpalOutput {
    config: Option<cpal::SupportedStreamConfig>,
}

impl CpalOutput {
    /// Output on the default device.
    pub fn new() -> Self {
        Self::default()
    }
}

struct CpalGuard {
    stop: Option<std::sync::mpsc::Sender<()>>,
    join: Option<JoinHandle<()>>,
}

impl Drop for CpalGuard {
    fn drop(&mut self) {
        self.stop.take();
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

fn device_err(e: impl std::fmt::Display) -> RuntimeError {
    RuntimeError::Device(e.to_string())
}

impl OutputBackend for CpalOutput {
    fn config(&mut self) -> Result<OutputConfig, RuntimeError> {
        use cpal::traits::{DeviceTrait, HostTrait};
        let device = cpal::default_host()
            .default_output_device()
            .ok_or_else(|| RuntimeError::Device(t!("no default output device").into()))?;
        let cfg = device.default_output_config().map_err(device_err)?;
        let out = OutputConfig { sample_rate: cfg.sample_rate(), channels: cfg.channels() as usize };
        self.config = Some(cfg);
        Ok(out)
    }

    fn start(mut self: Box<Self>, mixer: CallbackMixer) -> Result<Box<dyn Send>, RuntimeError> {
        if self.config.is_none() {
            self.config()?;
        }
        let (stop_tx, stop_rx) = std::sync::mpsc::channel::<()>();
        let (ready_tx, ready_rx) = std::sync::mpsc::channel::<Result<(), RuntimeError>>();
        let join = std::thread::Builder::new()
            .name("pistonforge-cpal-owner".into())
            .spawn(move || match build_stream(mixer) {
                Ok(stream) => {
                    let _ = ready_tx.send(Ok(()));
                    // Blocks until the guard drops its sender.
                    let _ = stop_rx.recv();
                    drop(stream);
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(e));
                }
            })
            .map_err(device_err)?;
        match ready_rx.recv() {
            Ok(Ok(())) => Ok(Box::new(CpalGuard { stop: Some(stop_tx), join: Some(join) })),
            Ok(Err(e)) => {
                let _ = join.join();
                Err(e)
            }
            Err(e) => Err(device_err(e)),
        }
    }
}

fn build_stream(mixer: CallbackMixer) -> Result<cpal::Stream, RuntimeError> {
    use cpal::SampleFormat;
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    let device = cpal::default_host()
        .default_output_device()
        .ok_or_else(|| RuntimeError::Device(t!("no default output device").into()))?;
    let supported = device.default_output_config().map_err(device_err)?;
    let format = supported.sample_format();
    let config: cpal::StreamConfig = supported.into();
    let stream = match format {
        SampleFormat::F32 => build::<f32>(&device, config, mixer),
        SampleFormat::I16 => build::<i16>(&device, config, mixer),
        SampleFormat::U16 => build::<u16>(&device, config, mixer),
        SampleFormat::I32 => build::<i32>(&device, config, mixer),
        other => Err(RuntimeError::Device(tf!("unsupported sample format {other}"))),
    }?;
    stream.play().map_err(device_err)?;
    Ok(stream)
}

fn build<T>(
    device: &cpal::Device,
    config: cpal::StreamConfig,
    mut mixer: CallbackMixer,
) -> Result<cpal::Stream, RuntimeError>
where
    T: cpal::SizedSample + cpal::FromSample<f32>,
{
    use cpal::traits::DeviceTrait;
    let channels = config.channels as usize;
    // Scratch buffer sized once, outside the callback; a whole number of frames.
    let chunk_len = (8192 / channels.max(1)).max(1) * channels.max(1);
    let mut scratch = vec![0.0f32; chunk_len];
    device
        .build_output_stream(
            config,
            move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
                for part in data.chunks_mut(chunk_len) {
                    let s = &mut scratch[..part.len()];
                    mixer.process(s);
                    for (o, v) in part.iter_mut().zip(s.iter()) {
                        *o = T::from_sample(*v);
                    }
                }
            },
            |err| eprintln!("audio stream error: {err}"),
            None,
        )
        .map_err(device_err)
}
