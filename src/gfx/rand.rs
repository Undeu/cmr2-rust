use std::cell::Cell;
use std::time::{SystemTime, UNIX_EPOCH};

const DEFAULT_SEED: u64 = 0x9E37_79B9_7F4A_7C15;

fn initial_seed() -> u64 {
    let time_mix = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(DEFAULT_SEED, |d| {
            d.as_nanos() as u64 ^ ((d.as_nanos() >> 64) as u64)
        });
    let pid_mix = u64::from(std::process::id()).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let mut x = time_mix ^ pid_mix ^ DEFAULT_SEED;
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

thread_local! {
    static STATE: Cell<u64> = Cell::new(initial_seed());
}

#[cfg(test)]
pub fn srand(seed: u64) {
    STATE.with(|cell| cell.set(seed));
}

fn next_u64() -> u64 {
    STATE.with(|cell| {
        let mut x = cell.get().wrapping_add(0x9E37_79B9_7F4A_7C15);
        cell.set(x);
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^ (x >> 31)
    })
}

pub fn rand() -> u32 {
    (next_u64() >> 32) as u32
}

pub trait RandomRange {
    fn gen_range(low: Self, high: Self) -> Self;
}

impl RandomRange for f32 {
    fn gen_range(low: Self, high: Self) -> Self {
        if high <= low {
            return low;
        }
        // 24 bits of mantissa in [0.0, 1.0)
        let unit = ((next_u64() >> 40) as f32) * (1.0 / ((1u32 << 24) as f32));
        low + (high - low) * unit
    }
}

impl RandomRange for usize {
    fn gen_range(low: Self, high: Self) -> Self {
        if high <= low {
            return low;
        }
        let span = (high - low) as u64;
        low + (next_u64() % span) as usize
    }
}

impl RandomRange for i32 {
    fn gen_range(low: Self, high: Self) -> Self {
        if high <= low {
            return low;
        }
        let span = (i64::from(high) - i64::from(low)) as u64;
        (i64::from(low) + (next_u64() % span) as i64) as i32
    }
}

impl RandomRange for u32 {
    fn gen_range(low: Self, high: Self) -> Self {
        if high <= low {
            return low;
        }
        let span = u64::from(high - low);
        low + (next_u64() % span) as u32
    }
}

pub fn gen_range<T: RandomRange>(low: T, high: T) -> T {
    T::gen_range(low, high)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn srand_is_deterministic_and_ranges_stay_in_bounds() {
        srand(42);
        let a = (rand(), gen_range(0.0_f32, 1.0), gen_range(-10_i32, 10));
        srand(42);
        let b = (rand(), gen_range(0.0_f32, 1.0), gen_range(-10_i32, 10));
        assert_eq!(a, b);

        for _ in 0..100 {
            let f = gen_range(-2.5_f32, 5.5);
            assert!((-2.5..5.5).contains(&f));
            let u = gen_range(3_usize, 11);
            assert!((3..11).contains(&u));
            let i = gen_range(-5_i32, 5);
            assert!((-5..5).contains(&i));
            let v = gen_range(10_u32, 20);
            assert!((10..20).contains(&v));
        }
    }
}
