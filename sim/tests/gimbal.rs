//! The example with riders does what it says.

#[path = "../examples/gimbal/rig.rs"]
mod rig;

/// The worst tilt of the base and the platform once everything sways, in degrees.
fn worst(motors_on: bool) -> [f64; 2] {
    let moments = rig::run(12, motors_on);
    let late = moments.iter().filter(|moment| moment.time > 4.0);
    let mut all = [0.0_f64; 2];
    for moment in late {
        assert!((moment.platform - moment.believed).abs() < 1.0);
        all = [all[0].max(moment.base), all[1].max(moment.platform)];
    }
    all
}

#[test]
fn it_stays_level_while_the_base_sways() {
    let [base, platform] = worst(true);
    assert!(base > 15.0 && platform < 1.0, "{base} {platform}");
    let [_, without] = worst(false);
    assert!(without > 5.0, "{without}");
}
