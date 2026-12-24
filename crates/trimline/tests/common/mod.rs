//! What several tests need.

#![allow(dead_code, reason = "not every test needs all of it")]

use std::f64::consts::PI;

use trimline::nalgebra::SVector;

/// Almost half a turn, in rad.
const LONGEST: f64 = PI - 1.5e-3;

/// Noise that looks random but is the same every time.
pub(crate) struct Rng(pub(crate) u64);

impl Rng {
    /// Uniform from 0 to 1.
    pub(crate) fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }

    /// Standard normal, as the sum of twelve uniform numbers.
    pub(crate) fn normal(&mut self) -> f64 {
        (0..12).map(|_| self.uniform()).sum::<f64>() - 6.0
    }

    /// Of a given length, in any direction.
    pub(crate) fn vector<const N: usize>(&mut self, length: f64) -> SVector<f64, N> {
        SVector::<f64, N>::from_fn(|_, _| self.normal()).normalize() * length
    }

    /// From tiny to almost half a turn.
    pub(crate) fn angle(&mut self) -> f64 {
        match (self.uniform() * 8.0) as u32 {
            0 => 0.0,
            1 => 10_f64.powf(-12.0 * self.uniform()),
            // Close to where the formulas change.
            2 => 0.5 + 1e-3 * self.normal(),
            3 => LONGEST,
            _ => LONGEST * self.uniform(),
        }
    }
}
