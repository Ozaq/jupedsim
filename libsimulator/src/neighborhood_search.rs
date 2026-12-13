// SPDX-License-Identifier: LGPL-3.0-or-later

use std::convert::Infallible;

use crate::{
    generic_agent::GenericAgent,
    kernel::{Point, distance_squared},
};

/// What a [`NeighborhoodSearch`] can index: it only ever asks where a value is in plan.
pub trait Located {
    fn xy(&self) -> Point;
}

impl Located for GenericAgent {
    fn xy(&self) -> Point {
        self.location.xy()
    }
}

/// An item with its position next to it, so that a search only touches the items it finds.
#[derive(Clone, Copy, Debug)]
struct Entry {
    position: Point,
    row: i32,
    /// Of the item in the slice the grid was built from.
    index: u32,
}

/// The entries of one column of cells reach from `start` to that of the next column.
#[derive(Clone, Copy, Debug)]
struct Column {
    x: i32,
    start: usize,
}

/// Finds the values near a position, with a grid over the (x, y)-plane.
///
/// Holds indices into the slice of values it got built from, not the values. Every query takes the
/// same slice again. After values moved, or any but the last one was removed, the grid has to be
/// rebuilt with [`Self::update`].
#[derive(Clone, Debug)]
pub struct NeighborhoodSearch {
    cell_size: f64,
    /// Sorted by column, row and index: what a search visits in a column lies side by side.
    entries: Vec<Entry>,
    /// The columns that hold items, sorted.
    columns: Vec<Column>,
    /// Only used by `update`, which reuses its memory.
    unsorted: Vec<(i32, Entry)>,
}

impl NeighborhoodSearch {
    pub fn new(cell_size: f64) -> Self {
        Self {
            cell_size,
            entries: Vec::new(),
            columns: Vec::new(),
            unsorted: Vec::new(),
        }
    }

    /// The column of cells and, within it, the entry of an item.
    fn entry(&self, index: usize, position: Point) -> (i32, Entry) {
        let entry = Entry {
            position,
            row: self.cell_coordinate(position.y),
            index: index as u32,
        };
        (self.cell_coordinate(position.x), entry)
    }

    fn cell_coordinate(&self, coordinate: f64) -> i32 {
        // Rounds towards zero.
        (coordinate / self.cell_size) as i32
    }

    /// Adds the last one of `items`, which got appended since the last update or addition.
    pub fn add_last(&mut self, items: &[impl Located]) {
        let Some(item) = items.last() else {
            return;
        };
        let (x, entry) = self.entry(items.len() - 1, item.xy());
        let column = self.columns.partition_point(|column| column.x < x);
        if self.columns.get(column).is_none_or(|found| found.x != x) {
            let start = self.start_of(column);
            self.columns.insert(column, Column { x, start });
        }
        let rows = self.start_of(column)..self.start_of(column + 1);
        let before = self.entries[rows.clone()].partition_point(|other| other.row <= entry.row);
        self.entries.insert(rows.start + before, entry);
        for later in &mut self.columns[column + 1..] {
            later.start += 1;
        }
    }

    /// Builds the grid anew from `items`.
    pub fn update(&mut self, items: &[impl Located]) {
        let mut unsorted = std::mem::take(&mut self.unsorted);
        unsorted.clear();
        let entries = items.iter().enumerate();
        unsorted.extend(entries.map(|(index, item)| self.entry(index, item.xy())));
        unsorted.sort_unstable_by_key(|(x, entry)| (*x, entry.row, entry.index));

        self.columns.clear();
        self.entries.clear();
        for &(x, entry) in &unsorted {
            if self.columns.last().is_none_or(|column| column.x != x) {
                let start = self.entries.len();
                self.columns.push(Column { x, start });
            }
            self.entries.push(entry);
        }
        self.unsorted = unsorted;
    }

    /// Where the entries of a column start; for the one after the last column, where they end.
    fn start_of(&self, column: usize) -> usize {
        self.columns
            .get(column)
            .map_or(self.entries.len(), |column| column.start)
    }

    /// The items within `radius` of `position`, in an order that depends only on where they are
    /// and on their order in `items`. `items` has to be what the grid was built from.
    pub fn in_range<'a, T: Located>(
        &self,
        items: &'a [T],
        position: Point,
        radius: f64,
    ) -> Vec<&'a T> {
        let mut found = Vec::new();
        let Ok(()) = self.try_for_each_in_range(items, position, radius, |item| {
            found.push(item);
            Ok::<_, Infallible>(())
        });
        found
    }

    /// Calls `visit` with the items of [`Self::in_range`], in the same order, until it fails.
    pub fn try_for_each_in_range<'a, T: Located, E>(
        &self,
        items: &'a [T],
        position: Point,
        radius: f64,
        mut visit: impl FnMut(&'a T) -> Result<(), E>,
    ) -> Result<(), E> {
        let reach = (radius / self.cell_size).ceil() as i32;
        let cells_around = |coordinate: f64| {
            let center = self.cell_coordinate(coordinate);
            center.saturating_sub(reach)..=center.saturating_add(reach)
        };
        let (columns, rows) = (cells_around(position.x), cells_around(position.y));
        let radius_squared = radius * radius;

        let first = self.columns.partition_point(|c| c.x < *columns.start());
        for (number, column) in self.columns.iter().enumerate().skip(first) {
            if column.x > *columns.end() {
                break;
            }
            let entries = &self.entries[column.start..self.start_of(number + 1)];
            let first = entries.partition_point(|entry| entry.row < *rows.start());
            for entry in &entries[first..] {
                if entry.row > *rows.end() {
                    break;
                }
                if distance_squared(entry.position, position) <= radius_squared {
                    visit(&items[entry.index as usize])?;
                }
            }
        }
        Ok(())
    }
}
