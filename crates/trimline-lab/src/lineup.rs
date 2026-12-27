//! What gets judged, and under which conditions. The report and the tests use the same.

use trimline::navigation::{LearningNavigator, Navigator, Noise};

use crate::{
    receiver::Receiver,
    trial::{
        Airborne, Barometric, Begin, Candidate, Estimator, FromNothing, Misled, Outages,
        ReceiverOnly, Scenario, Unfiltered,
    },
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

/// The same for longer. Only the longer flights have this.
pub const LONG_OUTAGE: Scenario = Scenario {
    name: "15 s without satellites",
    receiver: Receiver::PRECISE,
    outages: Some(Outages {
        first: 10.0,
        length: 15.0,
        every: 25.0,
    }),
    settle: 5.0,
};

/// All of them.
pub const SCENARIOS: [Scenario; 4] = [CHEAP, PRECISE, OUTAGE, LONG_OUTAGE];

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

/// Finds out the noise by itself.
pub const LEARNING: Candidate = Candidate {
    name: "27, learns the noise",
    start: |begin| {
        Box::new(LearningNavigator::<f32, 27>::new(
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// The same for a small chip.
pub const LEARNING_FIFTEEN: Candidate = Candidate {
    name: "15, learns the noise",
    start: |begin| {
        Box::new(LearningNavigator::<f32, 15>::new(
            begin.state,
            &begin.uncertainty,
        ))
    },
};

/// Feels the resistance of the air as well.
pub const AIR: Candidate = Candidate {
    name: "18, feels the air",
    start: |begin| {
        let navigator =
            Navigator::<f32, 18>::new(Noise::default(), begin.state, &begin.uncertainty);
        Box::new(Airborne::new(navigator))
    },
};

/// The same, and learns the noise.
pub const LEARNING_AIR: Candidate = Candidate {
    name: "18, learns and feels the air",
    start: |begin| {
        let navigator = LearningNavigator::<f32, 18>::new(begin.state, &begin.uncertainty);
        Box::new(Airborne::new(navigator))
    },
};

/// The same with all errors of the sensor.
pub const LEARNING_AIR_THIRTY: Candidate = Candidate {
    name: "30, learns and feels the air",
    start: |begin| {
        let navigator = LearningNavigator::<f32, 30>::new(begin.state, &begin.uncertainty);
        Box::new(Airborne::new(navigator))
    },
};

/// 15 errors, and that of a barometer.
pub const PRESSED: Candidate = Candidate {
    name: "16, barometer",
    start: |begin| {
        let navigator =
            Navigator::<f32, 16>::new(Noise::default(), begin.state, &begin.uncertainty);
        Box::new(Barometric(navigator))
    },
};

/// The same, and it learns the noise.
pub const LEARNING_PRESSED: Candidate = Candidate {
    name: "16, learns, barometer",
    start: |begin| {
        let navigator = LearningNavigator::<f32, 16, 10>::new(begin.state, &begin.uncertainty);
        Box::new(Barometric(navigator))
    },
};

/// It learns, feels the air, and has a barometer.
pub const LEARNING_AIR_PRESSED: Candidate = Candidate {
    name: "19, learns, air and barometer",
    start: |begin| {
        let navigator = LearningNavigator::<f32, 19, 10>::new(begin.state, &begin.uncertainty);
        Box::new(Airborne::new(Barometric(navigator)))
    },
};

/// The same with all errors of the sensor.
pub const LEARNING_AIR_PRESSED_THIRTY_ONE: Candidate = Candidate {
    name: "31, learns, air and barometer",
    start: |begin| {
        let navigator = LearningNavigator::<f32, 31, 10>::new(begin.state, &begin.uncertainty);
        Box::new(Airborne::new(Barometric(navigator)))
    },
};

/// Everything is wrong by this factor: the noise of the motion sensor, and what the receiver claims.
fn fixed(begin: &Begin, wrong: f32) -> Box<dyn Estimator> {
    let usual = Noise::default();
    let noise = Noise {
        gyro: usual.gyro * wrong,
        accel: usual.accel * wrong,
        ..usual
    };
    let navigator = Navigator::<f32, 27>::new(noise, begin.state, &begin.uncertainty);
    Box::new(Misled(navigator, wrong))
}

/// The same, but it learns.
fn learning(begin: &Begin, wrong: f32) -> Box<dyn Estimator> {
    let cautious = Noise::cautious();
    let guess = Noise {
        gyro: cautious.gyro * wrong,
        accel: cautious.accel * wrong,
        ..cautious
    };
    let navigator = LearningNavigator::<f32, 27>::new(begin.state, &begin.uncertainty);
    Box::new(Misled(navigator.with_noise(guess), wrong))
}

/// Someone stated a tenth of the noise that there is.
pub const TOO_SURE: Candidate = Candidate {
    name: "27, told a tenth of the noise",
    start: |begin| fixed(begin, 0.1),
};

/// The same, but it learns.
pub const TOO_SURE_LEARNING: Candidate = Candidate {
    name: "27, told a tenth, learns",
    start: |begin| learning(begin, 0.1),
};

/// Someone stated ten times the noise that there is.
pub const TOO_CAREFUL: Candidate = Candidate {
    name: "27, told ten times the noise",
    start: |begin| fixed(begin, 10.0),
};

/// The same, but it learns.
pub const TOO_CAREFUL_LEARNING: Candidate = Candidate {
    name: "27, told ten times, learns",
    start: |begin| learning(begin, 10.0),
};

/// All of them. [`TWENTY_SEVEN`] is what the others are compared with.
pub const CANDIDATES: [Candidate; 20] = [
    RECEIVER,
    FIFTEEN,
    TWENTY_ONE,
    TWENTY_SEVEN,
    ALIGNED,
    DATASHEET,
    UNFILTERED,
    LEARNING_FIFTEEN,
    LEARNING,
    AIR,
    LEARNING_AIR,
    LEARNING_AIR_THIRTY,
    PRESSED,
    LEARNING_PRESSED,
    LEARNING_AIR_PRESSED,
    LEARNING_AIR_PRESSED_THIRTY_ONE,
    TOO_SURE,
    TOO_SURE_LEARNING,
    TOO_CAREFUL,
    TOO_CAREFUL_LEARNING,
];
