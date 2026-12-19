//! RTA speed search: the closed loop that finds the cruise speed meeting a
//! required time of arrival. The driver reruns its predictions for each
//! candidate speed through the `eta` callback; `search` only owns the
//! bisection and the feasibility rules.

/// The outcome of the search: the cruise mach to fly, or the admission that
/// even the fastest permitted speed cannot make the required time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RtaSearch {
    Speed(f64),
    Infeasible,
}

/// Within this many seconds the predicted ETA counts as meeting the RTA
/// (the real FMS accepts a small tolerance rather than chasing the exact second).
const ETA_TOLERANCE_S: f64 = 10.;
/// Bisection ends when the speed bracket is narrower than this mach.
const MACH_TOLERANCE: f64 = 0.001;

/// Bisect a cruise speed in `[lo, hi]` (mach, `lo` slowest) so that the
/// predicted eta at the RTA waypoint meets `target_seconds_from_present`.
/// `eta` must be decreasing in speed; it may mutate state (the driver's
/// predictions rerun for every candidate).
///
/// Late beyond the fastest speed: infeasible. Early even at the slowest
/// speed: fly the slowest speed, arriving ahead of the RTA.
pub fn search<F: FnMut(f64) -> f64>(target_seconds_from_present: f64, lo: f64, hi: f64, mut eta: F) -> RtaSearch {
    if !(target_seconds_from_present.is_finite() && lo.is_finite() && hi.is_finite() && lo <= hi) {
        return RtaSearch::Infeasible;
    }
    let late_at_fastest = eta(hi);
    if !late_at_fastest.is_finite() || late_at_fastest > target_seconds_from_present + ETA_TOLERANCE_S {
        return RtaSearch::Infeasible;
    }
    if eta(lo) <= target_seconds_from_present {
        return RtaSearch::Speed(lo);
    }
    let (mut lo, mut hi) = (lo, hi);
    while hi - lo > MACH_TOLERANCE {
        let mid = (lo + hi) / 2.;
        if eta(mid) <= target_seconds_from_present {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    RtaSearch::Speed(hi)
}
