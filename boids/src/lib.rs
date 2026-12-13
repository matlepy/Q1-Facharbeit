//! A small 3D boids simulation built with [macroquad].
//!
//! The simulation uses the three classic boids rules:
//!
//! - **Cohesion**: move towards the center of nearby boids.
//! - **Alignment**: move in the average direction of nearby boids.
//! - **Separation**: keep a small distance from nearby boids.
//!
//! A boundary keeps the boids inside the visible area.
//!
//! # Structure
//!
//! - [`boid`]: the [`Boid`](crate::boid::Boid) type and its steering rules.
//! - [`boundary`]: the [`Boundary`](crate::boundary::Boundary) trait and two cube boundaries.
//! - [`config`]: the [`Parameters`](crate::config::parameters::Parameters) for the simulation.
//! - [`simulation`]: the [`Simulation`](crate::simulation::Simulation).
//! - [`debug_tools`]: the [`WarningHandler`](crate::debug_tools::warning_handler::WarningHandler).
//!
//! # Example
//!
//! ```no_run
//! use boids::boundary::wrapping::WrappingCube;
//! use boids::config::parameters::Parameters;
//! use boids::debug_tools::warning_handler::WarningHandler;
//! use boids::simulation::Simulation;
//! use macroquad::prelude::vec3;
//!
//! let boundary = WrappingCube::new(vec3(-100.0, -100.0, -100.0), 200.0);
//! let handler = WarningHandler::new(false);
//! let mut simulation = Simulation::new(boundary, Parameters::default(), &handler);
//!
//! simulation.step();
//! ```
//!
//! Run the crate with `cargo run --release` to start the interactive simulation.

#![warn(missing_docs)]
#![warn(rustdoc::broken_intra_doc_links)]

pub mod boid;
pub mod boundary;
pub mod config;
pub mod debug_tools;
pub mod simulation;
