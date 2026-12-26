//! What gets judged, and under which conditions. The report and the tests use the same.

use trimline::navigation::{Navigator, Noise};

use crate::{
    receiver::Receiver,
    trial::{Candidate, FromNothing, Outages, ReceiverOnly, Scenario, Unfiltered},
};

/// Satellites all the time, and a cheap receiver.
pub const CHEAP: Scenario = Scenario {
    name: "cheap receiver",
    receiver: Receiver::CHEAP,
    outages: None,
    settle: 5.0,
};

/// The receiver is almost perfect, so this shows what the motion sensor and the filter do wrong.
pub const PRECISE: Scenario = Scenario {
    name: "precise receiver",
    receiver: Receiver::PRECISE,
    outages: None,
    settle: 5.0,
};

/// How far it drifts in 5 seconds without satellites. The hardest of them, and the one that says most about inertial navigation.
pub const OUTAGE: Scenario = Scenario {
    name: "5 s without satellites",
    receiver: Receiver::PRECISE,
    outages: Some(Outages {
        first: 6.0,
        length: 5.0,
        every: 9.0,
    }),
    settle: 5.0,
};

/// All of them.
pub const SCENARIOS: [Scenario; 3] = [CHEAP, PRECISE, OUTAGE];

/// Goes straight on from the last fix.
pub const RECEIVER: Candidate = Candidate {
    name: "receiver only",
    start: |_| Box::<ReceiverOnly>::default(),
};

/// The smallest navigator.
pub const FIFTEEN: Candidate = Candidate {
    name: "15 errors",
    start: |begin| {
        Box::new(Navigator::<f32, 15>::new(
            Noise::default(),
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// With the scales of both sensors.
pub const TWENTY_ONE: Candidate = Candidate {
    name: "21 errors",
    start: |begin| {
        Box::new(Navigator::<f32, 21>::new(
            Noise::default(),
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// With the skews too.
pub const TWENTY_SEVEN: Candidate = Candidate {
    name: "27 errors",
    start: |begin| {
        Box::new(Navigator::<f32, 27>::new(
            Noise::default(),
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// The same, but nobody tells it where up and north are.
pub const ALIGNED: Candidate = Candidate {
    name: "27, aligned in flight",
    start: |_| Box::<FromNothing<27>>::default(),
};

/// The same with the noise of a datasheet, a few times larger. This was the default until these flights were looked at.
pub const DATASHEET: Candidate = Candidate {
    name: "27, noise of a datasheet",
    start: |begin| {
        let noise = Noise {
            gyro: 0.000_5,
            accel: 0.01,
            ..Noise::default()
        };
        Box::new(Navigator::<f32, 27>::new(
            noise,
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// The same as [`TWENTY_SEVEN`], with the filter of the accelerometer undone.
pub const UNFILTERED: Candidate = Candidate {
    name: "27, accelerometer unfiltered",
    start: |begin| {
        let navigator =
            Navigator::<f32, 27>::new(Noise::default(), begin.state, &begin.uncertainty);
        // What Betaflight does unless somebody changes it.
        Box::new(Unfiltered::new(navigator, 10.0))
    },
};

/// All of them. [`TWENTY_SEVEN`] is what the others are compared with.
pub const CANDIDATES: [Candidate; 7] = [
    RECEIVER,
    FIFTEEN,
    TWENTY_ONE,
    TWENTY_SEVEN,
    ALIGNED,
    DATASHEET,
    UNFILTERED,
];
