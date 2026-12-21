//! Unattended fleet operation on the console: two robots work through their
//! goals on [`scenes::ops_floor`], go charging when their energy budget says
//! so, back out of a blocked aisle, recover from an invisible glass partition
//! and tell each other (and the operator) what they found.
//!
//! ```bash
//! cargo run --release --example fleet_ops           # operator console
//! cargo run --release --example fleet_ops -- --json # one JSON object per event
//! ```

use robo_planning::events::{Callback, Event, MinSeverity, Severity, Throttle};
use robo_planning::scenes;

fn main() {
    let json = std::env::args().any(|a| a == "--json");
    let mut f = scenes::ops_demo();
    if json {
        f.add_sink(Box::new(Callback(|e: &Event| println!("{}", e.to_json()))));
    } else {
        f.add_sink(Box::new(Callback(|e: &Event| println!("{}", e.message()))));
        // what a pager would get: warnings and up, one per kind per robot per 30 s
        f.add_sink(Box::new(MinSeverity {
            min: Severity::Warning,
            inner: Throttle::new(Callback(|e: &Event| println!("    PAGER> {}", e.message())), 30.0),
        }));
    }
    let ok = f.run(900.0);
    if !json {
        println!();
        for r in &f.robots {
            println!(
                "robot {}: {:?}, {} reached, {} skipped, {:.0} m driven, battery {:.0}%",
                r.id,
                r.mode,
                r.reached(),
                r.skipped(),
                r.odometer_m,
                r.battery.soc() * 100.0
            );
        }
        println!("all finished: {ok} at t = {:.1} s", f.t_s);
    }
}
