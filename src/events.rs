//! Notifications: what a robot tells operators and the rest of the fleet.
//!
//! * [`Event`] is one structured notification (battery low, dead end, needs
//!   assistance, ...) with a [`Severity`], a readable message and a JSON line
//!   for a log shipper, MQTT bridge or webhook.
//! * [`Notifier`] is the sink interface; [`MinSeverity`] and [`Throttle`]
//!   compose in front of any sink so a pager only gets critical alerts and a
//!   robot stuck in a loop does not send the same alert every 100 ms.
//! * [`Blackboard`] is the fleet's shared memory: obstacles and dead ends one
//!   robot found are posted there so the others plan around them before they
//!   get there, and chargers are claimed so two robots do not race for one dock.

use crate::geometry::{Obstacle, Vec2};
use crate::recovery::RecoveryAction;

/// Importance of an event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Severity {
    /// routine progress
    Info,
    /// the robot handled something unusual by itself
    Warning,
    /// a person has to act
    Critical,
}

impl Severity {
    /// Lower-case name.
    pub fn as_str(self) -> &'static str {
        match self {
            Severity::Info => "info",
            Severity::Warning => "warning",
            Severity::Critical => "critical",
        }
    }
}

/// What happened.
#[derive(Debug, Clone, PartialEq)]
pub enum EventKind {
    /// mission accepted
    MissionStarted {
        /// number of goals
        goals: usize,
    },
    /// goal reached
    GoalReached {
        /// goal index
        goal: usize,
    },
    /// goal abandoned (unreachable or recovery exhausted)
    GoalSkipped {
        /// goal index
        goal: usize,
    },
    /// the energy margin to get home is used up
    BatteryLow {
        /// state of charge 0..=1
        soc: f64,
    },
    /// on the way to a charger
    ReturningToCharger {
        /// charger index
        charger: usize,
        /// path length [m]
        distance_m: f64,
    },
    /// docked and charging
    Docked {
        /// charger index
        charger: usize,
    },
    /// charging finished
    Charged {
        /// state of charge 0..=1
        soc: f64,
    },
    /// back to work after charging or recovery
    Resumed {
        /// goal index
        goal: usize,
    },
    /// an obstacle not on the map blocks the planned path
    PathBlocked {
        /// where
        at: Vec2,
    },
    /// the only way on is back the way the robot came
    DeadEnd {
        /// where
        at: Vec2,
        /// distance to reverse before the robot can turn [m]
        backout_m: f64,
    },
    /// no progress for a while
    Stuck {
        /// where
        at: Vec2,
        /// for how long [s]
        for_s: f64,
    },
    /// a recovery behaviour started
    Recovery {
        /// behaviour
        action: RecoveryAction,
        /// attempt since the last success
        attempt: usize,
    },
    /// detoured around another robot blocking the way
    GivingWay {
        /// the robot given way to
        to: usize,
    },
    /// replanned around something another robot reported
    Rerouted {
        /// robot that posted the report
        reported_by: usize,
    },
    /// an operator has to help
    NeedsAssistance {
        /// where
        at: Vec2,
        /// why
        reason: &'static str,
    },
    /// all goals handled
    MissionComplete {
        /// goals reached
        reached: usize,
        /// goals skipped
        skipped: usize,
    },
}

impl EventKind {
    /// Stable snake_case identifier.
    pub fn key(&self) -> &'static str {
        match self {
            EventKind::MissionStarted { .. } => "mission_started",
            EventKind::GoalReached { .. } => "goal_reached",
            EventKind::GoalSkipped { .. } => "goal_skipped",
            EventKind::BatteryLow { .. } => "battery_low",
            EventKind::ReturningToCharger { .. } => "returning_to_charger",
            EventKind::Docked { .. } => "docked",
            EventKind::Charged { .. } => "charged",
            EventKind::Resumed { .. } => "resumed",
            EventKind::PathBlocked { .. } => "path_blocked",
            EventKind::DeadEnd { .. } => "dead_end",
            EventKind::Stuck { .. } => "stuck",
            EventKind::Recovery { .. } => "recovery",
            EventKind::GivingWay { .. } => "giving_way",
            EventKind::Rerouted { .. } => "rerouted",
            EventKind::NeedsAssistance { .. } => "needs_assistance",
            EventKind::MissionComplete { .. } => "mission_complete",
        }
    }
    /// Default severity.
    pub fn severity(&self) -> Severity {
        match self {
            EventKind::NeedsAssistance { .. } => Severity::Critical,
            EventKind::BatteryLow { .. }
            | EventKind::GoalSkipped { .. }
            | EventKind::PathBlocked { .. }
            | EventKind::DeadEnd { .. }
            | EventKind::Stuck { .. }
            | EventKind::Recovery { .. } => Severity::Warning,
            _ => Severity::Info,
        }
    }
    /// Location, when the event has one.
    pub fn at(&self) -> Option<Vec2> {
        match self {
            EventKind::PathBlocked { at }
            | EventKind::DeadEnd { at, .. }
            | EventKind::Stuck { at, .. }
            | EventKind::NeedsAssistance { at, .. } => Some(*at),
            _ => None,
        }
    }
}

/// A notification from one robot.
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    /// time [s]
    pub t_s: f64,
    /// robot id
    pub robot: usize,
    /// what happened
    pub kind: EventKind,
}

impl Event {
    /// Severity of the event.
    pub fn severity(&self) -> Severity {
        self.kind.severity()
    }
    /// Human-readable one-liner.
    pub fn message(&self) -> String {
        let at = |p: &Vec2| format!("({:.1}, {:.1})", p.x, p.y);
        let body = match &self.kind {
            EventKind::MissionStarted { goals } => format!("mission started, {goals} goals"),
            EventKind::GoalReached { goal } => format!("reached goal {goal}"),
            EventKind::GoalSkipped { goal } => format!("skipped goal {goal}"),
            EventKind::BatteryLow { soc } => format!("battery {:.0}%, returning to charge", soc * 100.0),
            EventKind::ReturningToCharger { charger, distance_m } => {
                format!("heading to charger {charger}, {distance_m:.1} m")
            }
            EventKind::Docked { charger } => format!("docked at charger {charger}"),
            EventKind::Charged { soc } => format!("charged to {:.0}%", soc * 100.0),
            EventKind::Resumed { goal } => format!("resuming at goal {goal}"),
            EventKind::PathBlocked { at: p } => format!("path blocked at {}", at(p)),
            EventKind::DeadEnd { at: p, backout_m } => {
                format!("dead end at {}, backing out {backout_m:.1} m", at(p))
            }
            EventKind::Stuck { at: p, for_s } => format!("no progress for {for_s:.0} s at {}", at(p)),
            EventKind::Recovery { action, attempt } => format!("recovery #{attempt}: {}", action.label()),
            EventKind::GivingWay { to } => format!("giving way to robot {to}"),
            EventKind::Rerouted { reported_by } => format!("rerouted, area reported by robot {reported_by}"),
            EventKind::NeedsAssistance { at: p, reason } => format!("needs assistance at {}: {reason}", at(p)),
            EventKind::MissionComplete { reached, skipped } => {
                format!("mission complete, {reached} reached, {skipped} skipped")
            }
        };
        format!(
            "[{:7.1}s] robot {} {}: {body}",
            self.t_s,
            self.robot,
            self.severity().as_str()
        )
    }
    /// One JSON object (no trailing newline), for log shippers and webhooks.
    pub fn to_json(&self) -> String {
        let mut s = format!(
            "{{\"t_s\":{:.2},\"robot\":{},\"severity\":\"{}\",\"kind\":\"{}\"",
            self.t_s,
            self.robot,
            self.severity().as_str(),
            self.kind.key()
        );
        if let Some(p) = self.kind.at() {
            s += &format!(",\"x\":{:.3},\"y\":{:.3}", p.x, p.y);
        }
        s += &format!(",\"message\":\"{}\"}}", json_escape(&self.message()));
        s
    }
}

fn json_escape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '"' => o += "\\\"",
            '\\' => o += "\\\\",
            '\n' => o += "\\n",
            c if (c as u32) < 0x20 => o += &format!("\\u{:04x}", c as u32),
            c => o.push(c),
        }
    }
    o
}

/// Receives events.
pub trait Notifier {
    /// Called once per event.
    fn notify(&mut self, e: &Event);
}

impl Notifier for Vec<Event> {
    fn notify(&mut self, e: &Event) {
        self.push(e.clone());
    }
}

/// Adapter turning a closure into a [`Notifier`].
pub struct Callback<F: FnMut(&Event)>(pub F);

impl<F: FnMut(&Event)> Notifier for Callback<F> {
    fn notify(&mut self, e: &Event) {
        (self.0)(e)
    }
}

/// Forwards only events at or above `min`.
pub struct MinSeverity<N: Notifier> {
    /// lowest severity forwarded
    pub min: Severity,
    /// wrapped sink
    pub inner: N,
}

impl<N: Notifier> Notifier for MinSeverity<N> {
    fn notify(&mut self, e: &Event) {
        if e.severity() >= self.min {
            self.inner.notify(e);
        }
    }
}

/// Drops repeats of the same kind from the same robot within `interval_s`
/// (critical events always pass).
pub struct Throttle<N: Notifier> {
    /// suppression interval [s]
    pub interval_s: f64,
    /// wrapped sink
    pub inner: N,
    last: Vec<(usize, &'static str, f64)>,
}

impl<N: Notifier> Throttle<N> {
    /// Throttle in front of `inner`.
    pub fn new(inner: N, interval_s: f64) -> Self {
        Self {
            interval_s,
            inner,
            last: Vec::new(),
        }
    }
}

impl<N: Notifier> Notifier for Throttle<N> {
    fn notify(&mut self, e: &Event) {
        let key = e.kind.key();
        let slot = self.last.iter_mut().find(|(r, k, _)| *r == e.robot && *k == key);
        let pass = e.severity() == Severity::Critical || slot.as_ref().is_none_or(|s| e.t_s - s.2 >= self.interval_s);
        if pass {
            match slot {
                Some(s) => s.2 = e.t_s,
                None => self.last.push((e.robot, key, e.t_s)),
            }
            self.inner.notify(e);
        }
    }
}

/// Why something was posted to the blackboard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportReason {
    /// seen by a range sensor
    Seen,
    /// found by contact / no progress (invisible to sensors: glass, low objects)
    Contact,
}

/// An obstacle posted by one robot for the others.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AreaReport {
    /// the obstacle
    pub obstacle: Obstacle,
    /// reporting robot
    pub reported_by: usize,
    /// time posted [s]
    pub t_s: f64,
    /// how it was found
    pub reason: ReportReason,
}

/// Shared fleet memory.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Blackboard {
    /// reports in posting order (index = version)
    pub reports: Vec<AreaReport>,
    /// robot holding each charger, if any
    pub charger_claims: Vec<Option<usize>>,
}

impl Blackboard {
    /// Blackboard for `n_chargers` chargers.
    pub fn new(n_chargers: usize) -> Self {
        Self {
            reports: Vec::new(),
            charger_claims: vec![None; n_chargers],
        }
    }
    /// Posts a report.
    pub fn post(&mut self, r: AreaReport) {
        self.reports.push(r);
    }
    /// Reports posted at or after version `since` (index into `reports`).
    pub fn since(&self, since: usize) -> &[AreaReport] {
        &self.reports[since.min(self.reports.len())..]
    }
    /// Claims charger `i` for `robot`; false if someone else holds it.
    pub fn claim_charger(&mut self, i: usize, robot: usize) -> bool {
        match self.charger_claims[i] {
            Some(r) if r != robot => false,
            _ => {
                self.charger_claims[i] = Some(robot);
                true
            }
        }
    }
    /// Releases every charger `robot` holds.
    pub fn release_chargers(&mut self, robot: usize) {
        for c in &mut self.charger_claims {
            if *c == Some(robot) {
                *c = None;
            }
        }
    }
    /// Chargers free for `robot` (unclaimed or claimed by it).
    pub fn free_chargers(&self, robot: usize) -> Vec<usize> {
        (0..self.charger_claims.len())
            .filter(|&i| self.charger_claims[i].is_none_or(|r| r == robot))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(t: f64, kind: EventKind) -> Event {
        Event { t_s: t, robot: 1, kind }
    }

    #[test]
    fn json_and_message() {
        let e = ev(
            12.0,
            EventKind::DeadEnd {
                at: Vec2::new(3.0, 4.5),
                backout_m: 2.0,
            },
        );
        let j = e.to_json();
        assert!(j.starts_with("{\"t_s\":12.00,\"robot\":1,\"severity\":\"warning\",\"kind\":\"dead_end\""));
        assert!(j.contains("\"x\":3.000,\"y\":4.500"));
        assert!(j.ends_with("\"}"));
        assert!(e.message().contains("dead end at (3.0, 4.5)"));
        assert_eq!(json_escape("a\"b\\\n"), "a\\\"b\\\\\\n");
    }

    #[test]
    fn filters_compose() {
        let mut pager = MinSeverity {
            min: Severity::Warning,
            inner: Throttle::new(Vec::new(), 10.0),
        };
        let stuck = |t| {
            ev(
                t,
                EventKind::Stuck {
                    at: Vec2::default(),
                    for_s: 3.0,
                },
            )
        };
        pager.notify(&ev(0.0, EventKind::GoalReached { goal: 0 }));
        pager.notify(&stuck(1.0));
        pager.notify(&stuck(5.0));
        pager.notify(&stuck(11.5));
        let help = ev(
            12.0,
            EventKind::NeedsAssistance {
                at: Vec2::default(),
                reason: "x",
            },
        );
        pager.notify(&help);
        pager.notify(&Event { t_s: 12.5, ..help });
        let got: Vec<f64> = pager.inner.inner.iter().map(|e| e.t_s).collect();
        assert_eq!(got, vec![1.0, 11.5, 12.0, 12.5]);
    }

    #[test]
    fn charger_claims() {
        let mut b = Blackboard::new(2);
        assert!(b.claim_charger(0, 7));
        assert!(!b.claim_charger(0, 8));
        assert_eq!(b.free_chargers(8), vec![1]);
        assert_eq!(b.free_chargers(7), vec![0, 1]);
        b.release_chargers(7);
        assert!(b.claim_charger(0, 8));
    }
}
