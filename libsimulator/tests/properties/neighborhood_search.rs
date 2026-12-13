// SPDX-License-Identifier: LGPL-3.0-or-later
use proptest::prelude::*;
use simulator::{
    kernel::Point,
    neighborhood_search::{Located, NeighborhoodSearch},
};

use crate::common::config;

#[derive(Clone, Copy, Debug)]
struct Item {
    id: usize,
    x: f64,
    y: f64,
}

impl Located for Item {
    fn xy(&self) -> Point {
        Point::new(self.x, self.y)
    }
}

fn cell_sizes() -> impl Strategy<Value = f64> {
    prop::sample::select(vec![0.25, 0.5, 0.7, 1.0, 2.0, 3.0, 4.0])
}

/// Positions in the range of a building. Many lie on a cell boundary of some of the sizes above.
fn coordinates() -> impl Strategy<Value = f64> {
    prop_oneof![
        3 => (-60_i32..=60).prop_map(|k| f64::from(k) / 4.0),
        2 => -15.0..15.0,
        1 => Just(-0.0),
    ]
}

fn radii() -> impl Strategy<Value = f64> {
    prop_oneof![
        4 => 0.0..12.0,
        2 => (0_u32..=40).prop_map(|k| f64::from(k) / 2.0),
        1 => -5.0..0.0,
        // Far more cells than the grid has to walk through.
        1 => 15.0..40.0,
        1 => prop::sample::select(vec![1e6, 1e300, f64::INFINITY, f64::NAN, 0.0]),
    ]
}

fn items() -> impl Strategy<Value = Vec<Item>> {
    prop::collection::vec((coordinates(), coordinates()), 0..60).prop_map(|positions| {
        positions
            .into_iter()
            .enumerate()
            .map(|(id, (x, y))| Item { id, x, y })
            .collect()
    })
}

/// Cells are cut where the coordinate divided by the cell size turns into a whole number, and the
/// cell of zero is twice as wide as the others.
fn cell(cell_size: f64, item: &Item) -> (i32, i32) {
    ((item.x / cell_size) as i32, (item.y / cell_size) as i32)
}

/// The items within `radius`, in the order of the cells that a walk over the grid visits, which
/// is by cell and, within a cell, by their order in `items`.
///
/// A negative radius is squared, and the walk looks at no cell if it is a cell size long or more,
/// and at the cell of the position only if it is shorter, as in the C++ version.
fn brute_force(cell_size: f64, items: &[Item], center: Point, radius: f64) -> Vec<usize> {
    let center_cell = cell(
        cell_size,
        &Item {
            id: 0,
            x: center.x,
            y: center.y,
        },
    );
    let mut found: Vec<_> = items
        .iter()
        .filter(|item| {
            let (dx, dy) = (item.x - center.x, item.y - center.y);
            let reached = radius >= 0.0
                || ((radius / cell_size).ceil() as i32 == 0
                    && cell(cell_size, item) == center_cell);
            reached && dx * dx + dy * dy <= radius * radius
        })
        .collect();
    found.sort_by_key(|item| (cell(cell_size, item), item.id));
    found.into_iter().map(|item| item.id).collect()
}

fn ids(found: Vec<&Item>) -> Vec<usize> {
    found.into_iter().map(|item| item.id).collect()
}

proptest! {
    #![proptest_config(config(1_000))]

    #[test]
    fn finds_what_brute_force_finds_in_the_same_order(
        cell_size in cell_sizes(),
        items in items(),
        (x, y) in (coordinates(), coordinates()),
        radius in radii(),
    ) {
        let center = Point::new(x, y);
        let mut grid = NeighborhoodSearch::new(cell_size);
        grid.update(&items);
        prop_assert_eq!(
            ids(grid.in_range(&items, center, radius)),
            brute_force(cell_size, &items, center, radius)
        );
    }

    /// The agent that is added last joins the grid like one that was there at the update.
    #[test]
    fn adding_one_by_one_is_the_same_as_building_at_once(
        cell_size in cell_sizes(),
        items in items(),
        (x, y) in (coordinates(), coordinates()),
        radius in radii(),
    ) {
        let center = Point::new(x, y);
        let mut built = NeighborhoodSearch::new(cell_size);
        built.update(&items);
        let mut added = NeighborhoodSearch::new(cell_size);
        for count in 1..=items.len() {
            added.add_last(&items[..count]);
        }
        prop_assert_eq!(
            ids(added.in_range(&items, center, radius)),
            ids(built.in_range(&items, center, radius))
        );
    }

    /// An update only sorts what is in another cell than before.
    #[test]
    fn updating_after_some_moved_is_the_same_as_building_anew(
        cell_size in cell_sizes(),
        mut items in items(),
        steps in prop::collection::vec(
            prop::collection::vec((any::<prop::sample::Index>(), coordinates(), coordinates()), 0..8),
            1..4,
        ),
        removed in prop_oneof![3 => Just(0_usize), 1 => 1_usize..5],
        (x, y) in (coordinates(), coordinates()),
        radius in radii(),
    ) {
        let center = Point::new(x, y);
        let mut updated = NeighborhoodSearch::new(cell_size);
        updated.update(&items);
        for moves in steps {
            for (index, x, y) in moves {
                if !items.is_empty() {
                    let index = index.index(items.len());
                    (items[index].x, items[index].y) = (x, y);
                }
            }
            items.drain(..removed.min(items.len()));
            updated.update(&items);
            let mut built = NeighborhoodSearch::new(cell_size);
            built.update(&items);
            prop_assert_eq!(
                ids(updated.in_range(&items, center, radius)),
                ids(built.in_range(&items, center, radius))
            );
        }
    }

    #[test]
    fn stops_at_the_first_failure(
        cell_size in cell_sizes(),
        items in items(),
        (x, y) in (coordinates(), coordinates()),
        radius in radii(),
        failing in 0_usize..20,
    ) {
        let center = Point::new(x, y);
        let mut grid = NeighborhoodSearch::new(cell_size);
        grid.update(&items);
        let all = ids(grid.in_range(&items, center, radius));
        let mut visited = Vec::new();
        let result = grid.try_for_each_in_range(&items, center, radius, |item| {
            visited.push(item.id);
            if visited.len() > failing { Err(item.id) } else { Ok(()) }
        });
        match all.get(failing) {
            Some(&id) => {
                prop_assert_eq!(result, Err(id));
                prop_assert_eq!(visited, all[..=failing].to_vec());
            }
            None => {
                prop_assert_eq!(result, Ok(()));
                prop_assert_eq!(visited, all);
            }
        }
    }
}
