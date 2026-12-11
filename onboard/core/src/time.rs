//! Time helpers. Times are µs since boot as `u64` throughout the crate.

/// Whether at least `ms` milliseconds separate `since_us` and `now_us`.
pub(crate) fn held_for(now_us: u64, since_us: u64, ms: u32) -> bool {
    now_us.saturating_sub(since_us) >= u64::from(ms).saturating_mul(1000)
}

/// `time_us` as the 32-bit wrapping millisecond count used on the wire.
pub(crate) fn wire_ms(time_us: u64) -> u32 {
    let ms = time_us.checked_div(1000).unwrap_or(0);
    u32::try_from(ms & u64::from(u32::MAX)).unwrap_or(0)
}
