// SPDX-License-Identifier: LGPL-3.0-or-later
//! The errors of the simulator.

/// Why an operation failed. The text is what the user gets to see.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The simulation cannot do what was asked.
    #[error("{0}")]
    Simulation(String),
    /// An id that refers to nothing.
    #[error("{0}")]
    NotFound(String),
    /// A value that is not allowed, e.g. an invalid polygon or a model parameter out of range.
    #[error("{0}")]
    InvalidValue(String),
    /// An object of the wrong type, e.g. a state that belongs to another model.
    #[error("{0}")]
    InvalidType(String),
    /// A check that should never fail: if it does, it is a bug in JuPedSim, not in the caller's
    /// input. The bindings do not raise it as a `SimulationError`, so catching those does not hide
    /// bugs.
    #[error("{0}")]
    Internal(String),
    /// The state of an agent was accessed as the state of another model.
    #[error("bad_variant_access")]
    WrongStateType,
    /// An error from outside of the simulator, e.g. raised by a model written in Python or by
    /// CGAL. Passed through unchanged.
    #[error(transparent)]
    External(Box<dyn std::error::Error + Send + Sync>),
}

impl Error {
    /// Whether this is a problem with the input or the use of the simulation, i.e. what was a
    /// `SimulationError` or one of its subclasses in C++.
    pub fn is_simulation_error(&self) -> bool {
        matches!(
            self,
            Self::Simulation(_) | Self::NotFound(_) | Self::InvalidValue(_) | Self::InvalidType(_)
        )
    }
}

impl From<cgal_glue::Error> for Error {
    fn from(error: cgal_glue::Error) -> Self {
        Self::External(Box::new(error))
    }
}

pub type Result<T> = std::result::Result<T, Error>;
