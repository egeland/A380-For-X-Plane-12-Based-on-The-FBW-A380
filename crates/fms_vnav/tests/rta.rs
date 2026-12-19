use fms_vnav::rta::{search, RtaSearch};

/// Eta in seconds as a function of cruise mach, decreasing in speed.
fn eta_of(mut eta: impl FnMut(f64) -> f64) -> impl FnMut(f64) -> f64 {
    move |m| eta(m)
}

#[test]
fn the_search_converges_on_the_speed_that_meets_the_rta() {
    // A plausible profile: 2 h at M 0.78, 1.8 h at M 0.89, linear in between.
    let mut eta = eta_of(|m| 3600. * (1.8 + 0.2 * (0.89 - m) / 0.11));
    // Want 1.9 h from present.
    let target = 3600. * 1.9;
    match search(target, 0.78, 0.89, &mut eta) {
        RtaSearch::Speed(m) => assert!((eta(m) - target).abs() < 12., "mach {m} gives eta {}", eta(m)),
        RtaSearch::Infeasible => panic!("the RTA is reachable"),
    }
}

#[test]
fn an_rta_faster_than_the_fastest_speed_is_infeasible() {
    let mut eta = eta_of(|m| 3600. * (1.8 + 0.2 * (0.89 - m) / 0.11));
    // Even at M 0.89 the arrival is 1.8 h away, so 1 h is out of reach.
    assert_eq!(search(3600., 0.78, 0.89, &mut eta), RtaSearch::Infeasible);
}

#[test]
fn an_rta_slower_than_the_slowest_speed_flies_the_slowest_speed() {
    let mut eta = eta_of(|m| 3600. * (1.8 + 0.2 * (0.89 - m) / 0.11));
    // At M 0.78 the arrival is already 2 h away: the slowest speed is the answer.
    assert_eq!(search(3600. * 3., 0.78, 0.89, &mut eta), RtaSearch::Speed(0.78));
}
