//! The host's monotonic clock, which only the computation time reads (SimulationStatus.storeData's
//! `System.nanoTime() - simulationStartWallTime`). In WASM the host supplies it (`performance.now()`, engine-astra/ts/
//! kernel.ts); a native build reads `std::time::Instant`. No figure of the flight depends on it.

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "astra")]
unsafe extern "C" {
    /// Milliseconds on the host's monotonic clock, from any origin.
    fn astra_now_ms() -> f64;
}

/// Milliseconds on a monotonic clock, from an origin of the host's choosing.
#[cfg(target_arch = "wasm32")]
pub fn now_ms() -> f64 {
    // SAFETY: the import takes nothing and returns a number.
    unsafe { astra_now_ms() }
}

/// Milliseconds on a monotonic clock, from the first reading in the process.
#[cfg(not(target_arch = "wasm32"))]
pub fn now_ms() -> f64 {
    use std::sync::OnceLock;
    use std::time::Instant;
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    ORIGIN.get_or_init(Instant::now).elapsed().as_secs_f64() * 1000.0
}

#[cfg(test)]
mod tests {
    use super::now_ms;

    #[test]
    fn the_clock_never_runs_backward() {
        let mut last = now_ms();
        assert!(last.is_finite() && last >= 0.0);
        for _ in 0..1000 {
            let now = now_ms();
            assert!(now >= last);
            last = now;
        }
    }
}
