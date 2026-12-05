//! Background synthesis worker thread for offloading [`FmChip`] rendering (`std`).

use std::sync::mpsc;
use std::thread::{self, JoinHandle};
use std::vec::Vec;

use crate::util::event::{EventPlayer, RegEvent};
use crate::FmChip;

enum WorkerReq {
    Synthesize {
        events: Vec<RegEvent>,
        target_clock: u64,
        pcm_buf: Vec<(i16, i16)>,
    },
    Reset,
    Shutdown,
}

struct WorkerResp {
    pcm_buf: Vec<(i16, i16)>,
    events_buf: Vec<RegEvent>,
}

/// Runs an [`FmChip`] on a dedicated background thread using timestamped [`RegEvent`]s.
///
/// Reuses `Vec` buffers between the caller and worker to avoid per-frame allocations.
pub struct OffloadWorker<C> {
    req_tx: mpsc::Sender<WorkerReq>,
    resp_rx: mpsc::Receiver<WorkerResp>,
    handle: Option<JoinHandle<()>>,
    in_flight: bool,
    spare_pcm: Vec<(i16, i16)>,
    _marker: core::marker::PhantomData<C>,
}

impl<C: FmChip + Send + 'static> OffloadWorker<C> {
    /// Spawns a background synthesis thread owning `chip`.
    pub fn spawn(chip: C, thread_name: &str) -> std::io::Result<Self> {
        let (req_tx, req_rx) = mpsc::channel::<WorkerReq>();
        let (resp_tx, resp_rx) = mpsc::channel::<WorkerResp>();
        let handle = thread::Builder::new()
            .name(thread_name.into())
            .spawn(move || {
                let mut player = EventPlayer::with_capacity(chip, 1024);
                while let Ok(req) = req_rx.recv() {
                    match req {
                        WorkerReq::Synthesize {
                            mut events,
                            target_clock,
                            mut pcm_buf,
                        } => {
                            player.extend(events.drain(..));
                            pcm_buf.clear();
                            player.render_until(target_clock, &mut pcm_buf);
                            if resp_tx
                                .send(WorkerResp {
                                    pcm_buf,
                                    events_buf: events,
                                })
                                .is_err()
                            {
                                break;
                            }
                        }
                        WorkerReq::Reset => {
                            player.reset();
                            if resp_tx
                                .send(WorkerResp {
                                    pcm_buf: Vec::new(),
                                    events_buf: Vec::new(),
                                })
                                .is_err()
                            {
                                break;
                            }
                        }
                        WorkerReq::Shutdown => break,
                    }
                }
            })?;

        Ok(Self {
            req_tx,
            resp_rx,
            handle: Some(handle),
            in_flight: false,
            spare_pcm: Vec::with_capacity(2048),
            _marker: core::marker::PhantomData,
        })
    }

    /// Submits a batch of register events and requests rendering up to `target_clock`.
    ///
    /// Takes ownership of `events`'s backing storage and returns it on [`Self::collect`].
    pub fn submit(&mut self, events: &mut Vec<RegEvent>, target_clock: u64) -> bool {
        if self.in_flight {
            return false;
        }
        let sent_events = core::mem::take(events);
        let pcm_buf = core::mem::take(&mut self.spare_pcm);
        if self
            .req_tx
            .send(WorkerReq::Synthesize {
                events: sent_events,
                target_clock,
                pcm_buf,
            })
            .is_ok()
        {
            self.in_flight = true;
            true
        } else {
            false
        }
    }

    /// Waits for the in-flight render batch to complete, restoring `events_buf` capacity and
    /// returning the rendered stereo samples.
    pub fn collect<'a>(&'a mut self, events_buf: &mut Vec<RegEvent>) -> Option<&'a [(i16, i16)]> {
        if !self.in_flight {
            return None;
        }
        self.in_flight = false;
        let resp = self.resp_rx.recv().ok()?;
        *events_buf = resp.events_buf;
        self.spare_pcm = resp.pcm_buf;
        Some(&self.spare_pcm)
    }

    /// Resets the worker's chip and event queue synchronously.
    pub fn reset(&mut self, events_buf: &mut Vec<RegEvent>) {
        if self.in_flight {
            let _ = self.collect(events_buf);
        }
        if self.req_tx.send(WorkerReq::Reset).is_ok() {
            let _ = self.resp_rx.recv();
        }
    }
}

impl<C> Drop for OffloadWorker<C> {
    fn drop(&mut self) {
        let _ = self.req_tx.send(WorkerReq::Shutdown);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(all(test, feature = "opm"))]
mod tests {
    use super::*;
    use crate::opm::Opm;

    #[test]
    fn offload_worker_renders_non_silent_audio() {
        let mut worker = OffloadWorker::spawn(Opm::new(), "fmpack-test").unwrap();
        let mut events = std::vec![
            RegEvent::port0(0, 0x20, 0xC7),
            RegEvent::port0(0, 0x28, 0x4A),
            RegEvent::port0(0, 0x40, 0x01),
            RegEvent::port0(0, 0x60, 0x00),
            RegEvent::port0(0, 0x80, 0x1F),
            RegEvent::port0(0, 0x08, 0x08),
        ];
        assert!(worker.submit(&mut events, 128));
        let pcm = worker.collect(&mut events).unwrap();
        assert_eq!(pcm.len(), 128);
        assert!(pcm.iter().any(|&(l, r)| l != 0 && l == r));
    }
}
