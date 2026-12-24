//! Hands a controller its readings with timestamps, as Surf does.
#![allow(dead_code, reason = "not every test needs all of it")]

use skeg::{Controller, Elapsed, real::Real};

/// In µs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Sample<T> {
    pub(crate) at: u64,
    pub(crate) value: T,
    give_or_take: u64,
}

impl<T> Sample<T> {
    pub(crate) const fn new(at: u64, value: T) -> Self {
        Self {
            at,
            value,
            give_or_take: 0,
        }
    }

    pub(crate) fn map<U>(self, f: impl FnOnce(T) -> U) -> Sample<U> {
        Sample {
            at: self.at,
            value: f(self.value),
            give_or_take: self.give_or_take,
        }
    }

    pub(crate) const fn give_or_take(mut self, micros: u64) -> Self {
        self.give_or_take = micros;
        self
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Timed<C> {
    controller: C,
    last: Option<u64>,
}

impl<C: Controller<Scalar: Real>> Timed<C> {
    pub(crate) const fn new(controller: C) -> Self {
        Self {
            controller,
            last: None,
        }
    }

    /// Leaves out what is older than the last one.
    pub(crate) fn ride(&mut self, input: Sample<C::Input>) -> Option<Sample<C::Output>> {
        let seconds = |micros: u64| skeg::real::real::<C::Scalar>(micros as f64 * 1e-6);
        let since = input.at.checked_sub(self.last.unwrap_or(input.at))?;
        let time = Elapsed {
            since_last: seconds(since),
            give_or_take: seconds(input.give_or_take),
        };
        let output = self.controller.step(&input.value, time)?;
        self.last = Some(input.at);
        Some(Sample::new(input.at, output))
    }

    /// The time counts from here.
    pub(crate) const fn start_at(&mut self, at: u64) {
        self.last = Some(at);
    }

    pub(crate) const fn controller(&self) -> &C {
        &self.controller
    }

    pub(crate) const fn controller_mut(&mut self) -> &mut C {
        &mut self.controller
    }
}
