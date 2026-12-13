// SPDX-License-Identifier: LGPL-3.0-or-later
//! Type-safe ids.

/// Defines an id type: a `u64` that cannot be mixed up with other ids.
///
/// ```
/// simulator::unique_id! {
///     /// Identifies a `MyType`.
///     pub struct MyId;
/// }
/// let first = MyId::unique();
/// assert_eq!(first.get(), 1);
/// assert_ne!(first, MyId::unique());
/// assert_ne!(first, MyId::INVALID);
/// assert_eq!(MyId::from(7).to_string(), "7");
/// ```
///
/// Every id type has its own process-wide counter, so ids of one type are unique within the
/// process. Drawing an id is thread safe.
#[macro_export]
macro_rules! unique_id {
    ($(#[$attribute:meta])* $visibility:vis struct $name:ident;) => {
        $(#[$attribute])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
        $visibility struct $name(u64);

        impl $name {
            /// The id of nothing. Never handed out by [`Self::unique`].
            pub const INVALID: Self = Self(0);

            /// The next free id, starting from 1.
            #[allow(dead_code)]
            pub fn unique() -> Self {
                static LAST_ID: ::std::sync::atomic::AtomicU64 =
                    ::std::sync::atomic::AtomicU64::new(0);
                Self(1 + LAST_ID.fetch_add(1, ::std::sync::atomic::Ordering::Relaxed))
            }

            #[allow(dead_code)]
            pub const fn get(self) -> u64 {
                self.0
            }
        }

        impl From<u64> for $name {
            fn from(id: u64) -> Self {
                Self(id)
            }
        }

        impl ::std::fmt::Display for $name {
            fn fmt(&self, f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
                ::std::fmt::Display::fmt(&self.0, f)
            }
        }
    };
}
