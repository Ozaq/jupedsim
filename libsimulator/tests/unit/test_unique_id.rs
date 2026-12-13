// SPDX-License-Identifier: LGPL-3.0-or-later
use std::{collections::HashSet, thread};

use simulator::unique_id;

// Every test has its own type, as the tests run in parallel and the counters are per type.

#[test]
fn can_be_constructed_from_underlying_type() {
    unique_id! { struct Id; }
    let first_sentinel = Id::unique();
    let a = Id::from(666);
    let b = Id::from(667);
    let second_sentinel = Id::unique();
    assert_ne!(a, b);
    assert_eq!(a.get(), 666);
    assert_eq!(b.get(), 667);
    assert_eq!(first_sentinel.get() + 1, second_sentinel.get());
}

#[test]
fn default_constructed_ids_are_not_identical() {
    unique_id! { struct Id; }
    let [first, second, third] = [Id::unique(), Id::unique(), Id::unique()];
    assert_ne!(first, second);
    assert_ne!(first, third);
    assert_ne!(second, third);
}

#[test]
fn can_compare_less_than() {
    unique_id! { struct Id; }
    let [id1, id2] = [Id::unique(), Id::unique()];
    assert!(id1 < id2);
    assert!(!(id2 < id1));
}

#[test]
fn can_compare_greater_than() {
    unique_id! { struct Id; }
    let [id1, id2] = [Id::unique(), Id::unique()];
    assert!(id2 > id1);
    assert!(!(id1 > id2));
}

#[test]
fn can_compare_less_or_equal() {
    unique_id! { struct Id; }
    let [id1, id2] = [Id::unique(), Id::unique()];
    assert!(id1 <= id2);
    assert!(id1 <= Id::from(id1.get()));
    assert!(!(id2 <= id1));
}

#[test]
fn can_compare_greater_or_equal() {
    unique_id! { struct Id; }
    let [id1, id2] = [Id::unique(), Id::unique()];
    assert!(id2 > id1);
    assert!(id2 >= Id::from(id2.get()));
    assert!(!(id1 >= id2));
}

#[test]
fn can_be_moved_and_copied() {
    unique_id! { struct Id; }
    let first = Id::unique();
    let copy_of_first = first;
    let second = Id::unique();
    assert_ne!(first, second);
    assert_ne!(copy_of_first, second);
    assert_eq!(first, copy_of_first);
}

#[test]
fn can_be_formatted() {
    unique_id! { struct Id; }
    assert_eq!(Id::unique().to_string(), "1");
}

#[test]
fn can_be_hashed() {
    unique_id! { struct Id; }
    let ids = HashSet::from([Id::unique(), Id::unique()]);
    assert_eq!(ids.len(), 2);
}

#[test]
fn invalid_value_is_not_first_id() {
    unique_id! { struct Id; }
    assert_ne!(Id::INVALID, Id::unique());
}

#[test]
fn invalid_value_compares_to_itself() {
    unique_id! { struct Id; }
    assert_eq!(Id::INVALID, Id::from(0));
}

/// Not in the C++ suite.
#[test]
fn ids_drawn_by_several_threads_are_unique() {
    unique_id! { struct Id; }
    let threads: Vec<_> = (0..4)
        .map(|_| thread::spawn(|| (0..1000).map(|_| Id::unique()).collect::<Vec<_>>()))
        .collect();
    let ids: HashSet<Id> = threads
        .into_iter()
        .flat_map(|thread| thread.join().unwrap())
        .collect();
    assert_eq!(ids.len(), 4000);
}
