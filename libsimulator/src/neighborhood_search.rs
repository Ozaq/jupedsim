// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    collections::HashMap,
    convert::Infallible,
    hash::{BuildHasherDefault, Hasher},
};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct Grid2DIndex {
    idx: i32,
    idy: i32,
}

/// Mixes the two coordinates of a cell. The default hasher withstands chosen keys, which nobody
/// chooses here, and is several times slower.
#[derive(Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        // The table uses the highest and the lowest bits.
        self.0 ^ (self.0 >> 32)
    }

    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_i32(i32::from(byte));
        }
    }

    fn write_i32(&mut self, value: i32) {
        self.0 = (self.0.rotate_left(5) ^ u64::from(value.cast_unsigned()))
            .wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

type Grid = HashMap<Grid2DIndex, Vec<usize>, BuildHasherDefault<CellHasher>>;

/// Finds the values near a position, with a grid over the (x, y)-plane.
///
/// Holds indices into the slice of values it got built from, not the values. Every query takes the
/// same slice again. After values moved, or any but the last one was removed, the grid has to be
/// rebuilt with [`Self::update`].
#[derive(Clone, Debug)]
pub struct NeighborhoodSearch {
    cell_size: f64,
    grid: Grid,
}

impl NeighborhoodSearch {
    pub fn new(cell_size: f64) -> Self {
        Self {
            cell_size,
            grid: Grid::default(),
        }
    }

    fn cell_of(&self, position: Point) -> Grid2DIndex {
        // Rounds towards zero.
        Grid2DIndex {
            idx: (position.x / self.cell_size) as i32,
            idy: (position.y / self.cell_size) as i32,
        }
    }

    /// Adds the last one of `items`, which got appended since the last update or addition.
    pub fn add_last(&mut self, items: &[impl Located]) {
        if let Some(item) = items.last() {
            let cell = self.cell_of(item.xy());
            self.grid.entry(cell).or_default().push(items.len() - 1);
        }
    }

    /// Builds the grid anew from `items`.
    pub fn update(&mut self, items: &[impl Located]) {
        self.grid.clear();
        for (index, item) in items.iter().enumerate() {
            let cell = self.cell_of(item.xy());
            self.grid.entry(cell).or_default().push(index);
        }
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
        let center = self.cell_of(position);
        let offset = (radius / self.cell_size).ceil() as i32;
        let radius_squared = radius * radius;
        let mut visit_cell = |cell: &[usize]| -> Result<(), E> {
            for &index in cell {
                let item = &items[index];
                if distance_squared(item.xy(), position) <= radius_squared {
                    visit(item)?;
                }
            }
            Ok(())
        };

        if offset > Self::MAX_OFFSET_TO_WALK {
            return self
                .occupied_cells_in_range(center, offset)
                .into_iter()
                .try_for_each(visit_cell);
        }
        for idx in center.idx.wrapping_sub(offset)..=center.idx.wrapping_add(offset) {
            for idy in center.idy.wrapping_sub(offset)..=center.idy.wrapping_add(offset) {
                if let Some(cell) = self.grid.get(&Grid2DIndex { idx, idy }) {
                    visit_cell(cell)?;
                }
            }
        }
        Ok(())
    }

    /// Searches that reach further than this many cells do not look up every cell in reach, most of
    /// which are empty: there are up to 2^64 of them.
    const MAX_OFFSET_TO_WALK: i32 = 64;

    /// The cells that hold items and are at most `offset` away from `center` along x and along y,
    /// in the order in which a walk over all cells finds them.
    fn occupied_cells_in_range(&self, center: Grid2DIndex, offset: i32) -> Vec<&[usize]> {
        let reach = offset.unsigned_abs();
        let mut cells: Vec<_> = self
            .grid
            .iter()
            .filter(|(cell, _)| {
                cell.idx.abs_diff(center.idx) <= reach && cell.idy.abs_diff(center.idy) <= reach
            })
            .collect();
        cells.sort_unstable_by_key(|(cell, _)| (cell.idx, cell.idy));
        cells.into_iter().map(|(_, items)| &**items).collect()
    }
}
