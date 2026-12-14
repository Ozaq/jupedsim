// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Barrier;

use cgal_glue::{
    ShortestPathTree, Surface, SurfaceBuilder,
    polygon::is_simple,
    surface::{NONE, Point3},
};

fn point(x: f64, y: f64, z: f64) -> Point3 {
    Point3 { x, y, z }
}

fn surface(points: &[Point3], faces: &[[u32; 3]]) -> Surface {
    let mut builder = SurfaceBuilder::new();
    for (index, &p) in points.iter().enumerate() {
        assert_eq!(builder.add_vertex(p).unwrap(), index as u32);
    }
    for (index, &f) in faces.iter().enumerate() {
        assert_eq!(builder.add_face(f).unwrap(), Some(index as u32));
    }
    builder.build().unwrap()
}

/// The unit square at height `z` from two triangles.
fn square(z: f64) -> ([Point3; 4], [[u32; 3]; 2]) {
    (
        [
            point(0., 0., z),
            point(1., 0., z),
            point(1., 1., z),
            point(0., 1., z),
        ],
        [[0, 1, 2], [0, 2, 3]],
    )
}

#[test]
fn halfedge_tables_describe_the_mesh() {
    let (points, faces) = square(2.0);
    let tables = surface(&points, &faces).halfedge_tables().unwrap();

    assert_eq!(tables.points, points);
    assert_eq!(tables.face_halfedge.len(), 2);
    // Five edges, four of them on the border.
    assert_eq!(tables.halfedge_target.len(), 10);
    let border = tables.halfedge_face.iter().filter(|&&f| f == NONE).count();
    assert_eq!(border, 4);

    for (face, vertices) in faces.iter().enumerate() {
        let mut halfedge = tables.face_halfedge[face];
        let mut around = vec![];
        for _ in 0..3 {
            assert_eq!(tables.halfedge_face[halfedge as usize], face as u32);
            around.push(tables.halfedge_target[halfedge as usize]);
            halfedge = tables.halfedge_next[halfedge as usize];
        }
        assert_eq!(halfedge, tables.face_halfedge[face], "three corners");
        let mut expected = vertices.to_vec();
        around.sort_unstable();
        expected.sort_unstable();
        assert_eq!(around, expected);
    }
    for (halfedge, &next) in (0..).zip(&tables.halfedge_next) {
        assert_eq!(tables.halfedge_prev[next as usize], halfedge);
        let source = tables.halfedge_target[halfedge as usize ^ 1];
        let prev = tables.halfedge_prev[halfedge as usize];
        assert_eq!(tables.halfedge_target[prev as usize], source);
    }
    for (vertex, &halfedge) in (0..).zip(&tables.vertex_halfedge) {
        assert_eq!(tables.halfedge_target[halfedge as usize], vertex);
        assert_eq!(
            tables.halfedge_face[halfedge as usize], NONE,
            "border first"
        );
    }
}

#[test]
fn a_face_that_does_not_fit_is_rejected() {
    let (points, _) = square(0.0);
    let mut builder = SurfaceBuilder::new();
    for p in points {
        builder.add_vertex(p).unwrap();
    }
    assert_eq!(builder.add_face([0, 1, 2]).unwrap(), Some(0));
    // The halfedge from 0 to 1 is taken: wrong winding.
    assert_eq!(builder.add_face([0, 1, 3]).unwrap(), None);
    assert_eq!(builder.add_face([0, 2, 3]).unwrap(), Some(1));
    let tables = builder.build().unwrap().halfedge_tables().unwrap();
    assert_eq!(tables.face_halfedge.len(), 2);
}

#[test]
fn exceptions_arrive_as_errors() {
    let mut builder = SurfaceBuilder::new();
    let error = builder.add_face([0, 1, 2]).unwrap_err();
    assert_eq!(error.to_string(), "Unknown vertex of a face.");

    let wall = surface(
        &[point(0., 0., 0.), point(1., 0., 0.), point(0.5, 0., 1.)],
        &[[0, 1, 2]],
    );
    let error = wall.first_hit_below(point(0.5, 0., 2.)).unwrap_err();
    assert_eq!(error.to_string(), "Vertical face hit by a vertical line.");
}

#[test]
fn vertical_queries_find_the_storeys() {
    let (mut points, mut faces) = (vec![], vec![]);
    for z in [0.0, 3.0] {
        let (p, f) = square(z);
        let first = points.len() as u32;
        points.extend(p);
        faces.extend(f.map(|face| face.map(|v| v + first)));
    }
    let storeys = surface(&points, &faces);

    let hit = |z| storeys.first_hit_below(point(0.75, 0.25, z)).unwrap();
    assert_eq!(hit(-0.5), None);
    let lower = hit(2.9).unwrap();
    assert_eq!((lower.face, lower.point), (0, point(0.75, 0.25, 0.0)));
    let upper = hit(3.0).unwrap();
    assert_eq!((upper.face, upper.point), (2, point(0.75, 0.25, 3.0)));
    assert_eq!(
        storeys.first_hit_below(point(2.0, 0.25, 9.0)).unwrap(),
        None
    );

    let mut faces: Vec<u32> = storeys
        .faces_on_vertical_line(0.25, 0.75)
        .unwrap()
        .iter()
        .map(|hit| hit.face)
        .collect();
    faces.sort_unstable();
    assert_eq!(faces, [1, 3]);
    assert!(storeys.faces_on_vertical_line(2.0, 0.0).unwrap().is_empty());
}

#[test]
fn a_surface_can_be_shared_between_threads() {
    let (points, faces) = square(0.0);
    let shared = surface(&points, &faces);
    let clone = shared.clone();
    let face = std::thread::spawn(move || clone.first_hit_below(point(0.5, 0.25, 1.0)))
        .join()
        .unwrap()
        .unwrap()
        .unwrap()
        .face;
    assert_eq!(face, 0);
    assert_eq!(shared.halfedge_tables().unwrap().points.len(), 4);
}

/// A flat `n` x `n` grid of unit squares, each of two triangles.
fn grid(n: u32) -> Surface {
    let mut builder = SurfaceBuilder::new();
    for y in 0..=n {
        for x in 0..=n {
            builder
                .add_vertex(point(f64::from(x), f64::from(y), 0.))
                .unwrap();
        }
    }
    let at = |x, y| y * (n + 1) + x;
    for y in 0..n {
        for x in 0..n {
            let (a, b, c, d) = (at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y + 1));
            builder.add_face([a, b, c]).unwrap().unwrap();
            builder.add_face([a, c, d]).unwrap().unwrap();
        }
    }
    builder.build().unwrap()
}

/// What CGAL builds when it is first asked, e.g. the search tree for the nearest point, is built
/// under a lock. So threads that all ask first, at the same moment, must neither race nor differ.
#[test]
fn threads_that_query_a_new_surface_at_once_agree() {
    const THREADS: usize = 4;
    const SIZE: u32 = 40;
    let target = point(2.5, 3.25, 0.);
    let source = point(f64::from(SIZE) - 1.5, f64::from(SIZE) - 2.5, 0.);
    let query = |surface: &Surface| {
        let mut tree = ShortestPathTree::new(surface, target).unwrap();
        let path = tree.trace(source).unwrap();
        let hit = surface.first_hit_below(point(7.5, 8.25, 1.)).unwrap();
        let mut line = surface.faces_on_vertical_line(9.5, 4.25).unwrap();
        line.sort_by_key(|hit| hit.face);
        (path, hit, line)
    };
    let expected = query(&grid(SIZE));
    assert!(expected.0.len() >= 2 && expected.1.is_some() && !expected.2.is_empty());
    for _ in 0..8 {
        let surface = grid(SIZE);
        let start = Barrier::new(THREADS);
        std::thread::scope(|scope| {
            let threads: Vec<_> = (0..THREADS)
                .map(|_| {
                    scope.spawn(|| {
                        start.wait();
                        query(&surface)
                    })
                })
                .collect();
            for thread in threads {
                assert_eq!(thread.join().unwrap(), expected);
            }
        });
    }
}

#[test]
fn an_empty_surface_is_hit_nowhere() {
    let empty = SurfaceBuilder::new().build().unwrap();
    assert_eq!(empty.first_hit_below(point(0., 0., 0.)).unwrap(), None);
    assert!(empty.faces_on_vertical_line(0., 0.).unwrap().is_empty());
}

#[test]
fn simple_and_not_simple_rings() {
    assert!(is_simple(&[[0., 0.], [1., 0.], [1., 1.], [0., 1.]]).unwrap());
    assert!(!is_simple(&[[0., 0.], [1., 1.], [1., 0.], [0., 1.]]).unwrap());
    // Repeated point.
    assert!(!is_simple(&[[0., 0.], [1., 0.], [1., 0.], [0., 1.]]).unwrap());
}
