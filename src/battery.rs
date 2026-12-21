//! Battery model and the return-to-charger decision.
//!
//! The question an autonomous robot has to answer at every step is not "is the
//! battery low?" but "if I keep working, can I still get back to a charger?".
//! [`ReturnPolicy`] answers it from the path distance to the nearest charger
//! (see [`crate::grid::distance_field`]) with a safety factor and a reserve, and
//! also looks one leg ahead so the robot does not start a job it cannot finish.

/// Energy model of a mobile robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryModel {
    /// usable capacity [Wh]
    pub capacity_wh: f64,
    /// energy used per metre driven [Wh/m]
    pub drive_wh_per_m: f64,
    /// constant draw of computers and sensors [W]
    pub idle_w: f64,
    /// charging power at the dock [W]
    pub charge_w: f64,
}

impl Default for BatteryModel {
    /// A small indoor AMR: 400 Wh, 1 Wh per metre, 30 W idle, 200 W charging.
    fn default() -> Self {
        Self {
            capacity_wh: 400.0,
            drive_wh_per_m: 1.0,
            idle_w: 30.0,
            charge_w: 200.0,
        }
    }
}

/// Battery state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Battery {
    /// model
    pub model: BatteryModel,
    /// stored energy [Wh]
    pub charge_wh: f64,
}

impl Battery {
    /// Battery at state of charge `soc` (0..=1).
    pub fn new(model: BatteryModel, soc: f64) -> Self {
        Self {
            model,
            charge_wh: model.capacity_wh * soc.clamp(0.0, 1.0),
        }
    }
    /// State of charge 0..=1.
    pub fn soc(&self) -> f64 {
        self.charge_wh / self.model.capacity_wh
    }
    /// True when no energy is left.
    pub fn is_empty(&self) -> bool {
        self.charge_wh <= 0.0
    }
    /// Spends energy for driving `dist_m` and idling for `dt_s`.
    pub fn consume(&mut self, dist_m: f64, dt_s: f64) {
        let used = dist_m.abs() * self.model.drive_wh_per_m + self.model.idle_w * dt_s / 3600.0;
        self.charge_wh = (self.charge_wh - used).max(0.0);
    }
    /// Charges for `dt_s` at the dock.
    pub fn charge(&mut self, dt_s: f64) {
        self.charge_wh = (self.charge_wh + self.model.charge_w * dt_s / 3600.0).min(self.model.capacity_wh);
    }
    /// Seconds of charging needed to reach `soc`.
    pub fn time_to_soc_s(&self, soc: f64) -> f64 {
        ((soc * self.model.capacity_wh - self.charge_wh).max(0.0) / self.model.charge_w) * 3600.0
    }
}

/// Outcome of an energy check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnergyCheck {
    /// enough energy to keep working
    Ok,
    /// head to a charger now (the margin to get home is used up)
    ReturnNow,
    /// below the critical level: go home whatever happens, notify an operator
    Critical,
}

/// When to break off work and go charging.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReturnPolicy {
    /// state of charge that must remain on arrival at the charger
    pub reserve_soc: f64,
    /// multiplier on the energy to reach the charger (detours, replanning, slip)
    pub safety_factor: f64,
    /// absolute floor: below this, always return and raise a critical alert
    pub critical_soc: f64,
    /// leave the charger again once this state of charge is reached
    pub resume_soc: f64,
}

impl Default for ReturnPolicy {
    fn default() -> Self {
        Self {
            reserve_soc: 0.10,
            safety_factor: 1.3,
            critical_soc: 0.05,
            resume_soc: 0.95,
        }
    }
}

impl ReturnPolicy {
    /// Energy [Wh] that has to stay in the battery when the robot is
    /// `dist_home_m` (path length) from the nearest charger.
    pub fn required_wh(&self, model: &BatteryModel, dist_home_m: f64) -> f64 {
        dist_home_m * model.drive_wh_per_m * self.safety_factor + self.reserve_soc * model.capacity_wh
    }
    /// Continuous check, run every control step.
    pub fn check(&self, battery: &Battery, dist_home_m: f64) -> EnergyCheck {
        if battery.soc() <= self.critical_soc {
            EnergyCheck::Critical
        } else if battery.charge_wh <= self.required_wh(&battery.model, dist_home_m) {
            EnergyCheck::ReturnNow
        } else {
            EnergyCheck::Ok
        }
    }
    /// Look-ahead check before committing to a leg of `leg_m` that ends
    /// `home_after_m` from the nearest charger: can the robot do the leg and
    /// still make it home with the reserve?
    pub fn can_afford(&self, battery: &Battery, leg_m: f64, home_after_m: f64) -> bool {
        let leg = leg_m * battery.model.drive_wh_per_m * self.safety_factor;
        battery.charge_wh - leg > self.required_wh(&battery.model, home_after_m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn return_threshold_grows_with_distance_home() {
        let m = BatteryModel::default();
        let p = ReturnPolicy::default();
        let b = Battery::new(m, 0.2); // 80 Wh
        assert_eq!(p.check(&b, 10.0), EnergyCheck::Ok); // needs 13 + 40
        assert_eq!(p.check(&b, 40.0), EnergyCheck::ReturnNow); // needs 52 + 40
        assert_eq!(p.check(&Battery::new(m, 0.04), 0.0), EnergyCheck::Critical);
        assert!(p.can_afford(&b, 10.0, 10.0));
        assert!(!p.can_afford(&b, 20.0, 15.0));
    }

    #[test]
    fn consume_and_charge() {
        let mut b = Battery::new(BatteryModel::default(), 0.5);
        b.consume(10.0, 3600.0);
        assert!((b.charge_wh - (200.0 - 10.0 - 30.0)).abs() < 1e-9);
        let t = b.time_to_soc_s(1.0);
        b.charge(t);
        assert!((b.soc() - 1.0).abs() < 1e-9);
    }
}
