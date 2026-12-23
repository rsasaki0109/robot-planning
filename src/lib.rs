//! # robo-planning
//!
//! Motion planning algorithms grouped by the kind of robot and task they fit.
//!
//! | Robot / task | Module | Algorithms |
//! |---|---|---|
//! | Holonomic / differential drive on a map | [`grid`] | Dijkstra, A*, weighted A*, Theta* |
//! | Any configuration space | [`sampling`] | RRT, RRT*, RRT-Connect, PRM, shortcut smoothing |
//! | Car-like (minimum turning radius) | [`dubins`], [`hybrid_astar`] | Dubins curves, Hybrid A* |
//! | Planar serial arm | [`arm`] | FK, analytic/numeric IK, joint-space collision checking |
//! | Spatial 6-axis arm | [`arm3d`] | DH kinematics, recursive Newton-Euler dynamics, IK, 3D collision checking, PD / computed-torque simulation |
//! | Differential drive, reactive | [`dwa`] | Dynamic Window Approach |
//! | Unattended operation (any mobile robot) | [`mission`], [`battery`], [`recovery`], [`events`] | return-to-charger by path-distance energy budget, dead-end back-out, stuck detection + recovery ladder, fleet notifications and shared obstacle reports |
//! | All | [`trajectory`] | cubic spline, quintic polynomial, trapezoidal profile, path time-parameterisation |
//!
//! The crate has no dependencies, is deterministic (all randomness comes from a
//! seeded [`rng::Rng`]) and needs no renderer; [`svg`] writes plain SVG figures.

pub mod arm;
pub mod arm3d;
pub mod battery;
pub mod coverage;
pub mod dispatch;
pub mod docking;
pub mod dubins;
pub mod dwa;
pub mod events;
pub mod geometry;
pub mod grid;
pub mod hybrid_astar;
pub mod mission;
pub mod multi_robot;
pub mod people;
pub mod recovery;
pub mod reeds_shepp;
#[cfg(feature = "render")]
pub mod render;
pub mod rng;
pub mod sampling;
pub mod scenes;
pub mod svg;
pub mod tour;
pub mod trajectory;

pub use geometry::{Map2D, Obstacle, Pose2, Vec2};
