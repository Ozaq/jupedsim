// SPDX-License-Identifier: LGPL-3.0-or-later
use std::collections::BTreeSet;

use simulator::{
    kernel::Point,
    neighborhood_search::{Located, NeighborhoodSearch},
};

/// Stands in for an agent: of a stored value the grid only ever asks where it is in plan, and
/// building a real one would need a geometry this test has no use for.
struct ValueWithPos(f64, f64, i32);

impl Located for ValueWithPos {
    fn xy(&self) -> Point {
        Point::new(self.0, self.1)
    }
}

/// The values of the items within `radius` of the origin.
fn values_in_range(items: &[ValueWithPos], radius: f64) -> BTreeSet<i32> {
    let mut neighborhood = NeighborhoodSearch::new(3.0);
    neighborhood.update(items);
    neighborhood
        .in_range(items, Point::ORIGIN, radius)
        .into_iter()
        .map(|item| item.2)
        .collect()
}

#[test]
fn returns_empty_on_empty() {
    assert_eq!(values_in_range(&[], 10.0), BTreeSet::new());
}

#[test]
fn returns_one_value_in_range() {
    let items = [ValueWithPos(0., 0., 1)];
    assert_eq!(values_in_range(&items, 10.0), BTreeSet::from([1]));
}

#[test]
fn returns_multiple_values_in_range() {
    let items = [ValueWithPos(0., 0., 1), ValueWithPos(0., 0., 0)];
    assert_eq!(values_in_range(&items, 10.0), BTreeSet::from([0, 1]));
}

#[test]
fn returns_values_from_different_internal_grid_cells() {
    let items = [
        ValueWithPos(0., 0., 1),
        ValueWithPos(-3., 0., 0),
        ValueWithPos(4., 4., 6),
    ];
    assert_eq!(values_in_range(&items, 10.0), BTreeSet::from([0, 1, 6]));
}

#[test]
fn rejectes_values_in_grid_cells_too_far_away() {
    let items = [
        ValueWithPos(0., 0., 1),
        ValueWithPos(-3., 0., 0),
        ValueWithPos(4., 4., 6),
        ValueWithPos(10., 10., 7),
    ];
    assert_eq!(values_in_range(&items, 10.0), BTreeSet::from([0, 1, 6]));
}

#[test]
fn rejects_values_from_selected_grid_thatare_too_far_away() {
    let items = [
        ValueWithPos(0., 0., 1),
        ValueWithPos(0.5, 0.5, 2),
        ValueWithPos(0.4, 0.4, 3),
    ];
    let radius = 0.41 * 2.0_f64.sqrt();
    assert_eq!(values_in_range(&items, radius), BTreeSet::from([1, 3]));
}

#[test]
fn returns_value_exactly_distance_away_from_query_point() {
    let items = [ValueWithPos(1., 0., 1)];
    assert_eq!(values_in_range(&items, 1.0), BTreeSet::from([1]));
}

/// Not in the C++ suite. Models sum over neighbors, so their order decides the last bits.
#[test]
fn order_is_by_column_row_and_then_position_in_the_slice() {
    let items = [
        ValueWithPos(4., 4., 0),
        ValueWithPos(1., 1., 1),
        ValueWithPos(4., -4., 2),
        ValueWithPos(-4., 4., 3),
        ValueWithPos(-1., -1., 4),
    ];
    let mut neighborhood = NeighborhoodSearch::new(3.0);
    neighborhood.update(&items);
    let in_order = |items: &[ValueWithPos], neighborhood: &NeighborhoodSearch| -> Vec<i32> {
        let found: Vec<i32> = neighborhood
            .in_range(items, Point::ORIGIN, 6.0)
            .into_iter()
            .map(|item| item.2)
            .collect();
        let mut visited = Vec::new();
        let result = neighborhood.try_for_each_in_range(items, Point::ORIGIN, 6.0, |item| {
            visited.push(item.2);
            Ok::<_, ()>(())
        });
        assert_eq!((result, &visited), (Ok(()), &found));
        found
    };
    assert_eq!(in_order(&items, &neighborhood), [3, 1, 4, 2, 0]);

    // Adding one gives the same as building the grid anew.
    let mut items = Vec::from(items);
    items.push(ValueWithPos(0., 0., 5));
    neighborhood.add_last(&items);
    assert_eq!(in_order(&items, &neighborhood), [3, 1, 4, 5, 2, 0]);
    neighborhood.update(&items);
    assert_eq!(in_order(&items, &neighborhood), [3, 1, 4, 5, 2, 0]);
}

/// Not in the C++ suite, where such a search practically does not return.
#[test]
fn a_search_without_limit_visits_the_same_cells_in_the_same_order() {
    let items = [
        ValueWithPos(400., 4., 0),
        ValueWithPos(1., 1., 1),
        ValueWithPos(400., -4., 2),
        ValueWithPos(-4., 4e5, 3),
        ValueWithPos(-1., -1., 4),
    ];
    let mut neighborhood = NeighborhoodSearch::new(3.0);
    neighborhood.update(&items);
    let found = |radius: f64| -> Vec<i32> {
        let items = neighborhood.in_range(&items, Point::new(-1.0, 0.0), radius);
        items.into_iter().map(|item| item.2).collect()
    };
    assert_eq!(found(180.0), [1, 4]);
    assert_eq!(found(200.0), [1, 4]);
    assert_eq!(found(402.0), [1, 4, 2, 0]);
    for radius in [5e5, 1e9, 1e300, f64::INFINITY] {
        assert_eq!(found(radius), [3, 1, 4, 2, 0], "{radius}");
    }
    assert_eq!(found(f64::NAN), []);
}

/// Adds items one by one in an order that inserts new columns and rows everywhere.
#[test]
fn adding_items_one_by_one_gives_the_same_grid_as_building_it() {
    let items: Vec<ValueWithPos> = (0..300)
        .map(|i| {
            let (x, y) = ((i * 37) % 101, (i * 53) % 89);
            ValueWithPos(f64::from(x) / 4.0 - 12.0, f64::from(y) / 4.0 - 11.0, i)
        })
        .collect();
    let mut added = NeighborhoodSearch::new(2.2);
    let mut built = NeighborhoodSearch::new(2.2);
    for count in 1..=items.len() {
        let items = &items[..count];
        added.add_last(items);
        built.update(items);
        for center in [Point::ORIGIN, Point::new(7.0, -3.0)] {
            let found = |search: &NeighborhoodSearch| -> Vec<i32> {
                let items = search.in_range(items, center, 5.0);
                items.into_iter().map(|item| item.2).collect()
            };
            assert_eq!(found(&added), found(&built), "{count}");
        }
    }
}
