// SPDX-License-Identifier: LGPL-3.0-or-later
use cgal_glue::{
    ShortestPathTree, Surface, SurfaceBuilder,
    edge_clearance::find_edge_clearance_violation,
    mesh_processing::{connected_components, first_self_intersection, reversed, triangulate_faces},
    polygon::{PolygonContact, Rings, RingsCheck, clip, contact, make_valid},
    shortest_path::Simplex,
    surface::Point3,
    triangulation::triangulate,
    visibility::{Scene, Seam, Segment, visible_wall_parts},
};

fn surface(points: &[[f64; 3]], faces: &[&[u32]]) -> Surface {
    let mut builder = SurfaceBuilder::new();
    for &[x, y, z] in points {
        builder.add_vertex(Point3 { x, y, z }).unwrap();
    }
    for face in faces {
        builder.add_polygon(face).unwrap().unwrap();
    }
    triangulate_faces(&mut builder).unwrap();
    builder.build().unwrap()
}

fn square(x: f64, y: f64, size: f64) -> [[f64; 2]; 4] {
    [[x, y], [x + size, y], [x + size, y + size], [x, y + size]]
}

#[test]
fn rings_give_back_what_was_pushed() {
    let rings: Rings = [square(0., 0., 1.).to_vec(), vec![[2., 3.]]]
        .into_iter()
        .collect();
    assert_eq!(rings.sizes, [4, 1]);
    let rings: Vec<_> = rings.iter().map(<[_]>::to_vec).collect();
    assert_eq!(rings, [square(0., 0., 1.).to_vec(), vec![[2., 3.]]]);
}

#[test]
fn make_valid_winds_the_rings() {
    let mut clockwise = square(0., 0., 10.);
    clockwise.reverse();
    let hole = square(2., 2., 1.);
    let mut polygon: Rings = [clockwise, hole].into_iter().collect();
    assert_eq!(make_valid(&mut polygon).unwrap(), RingsCheck::Valid);
    let rings: Vec<_> = polygon.iter().collect();
    // The first point stays.
    assert_eq!(rings[0], [[0., 10.], [0., 0.], [10., 0.], [10., 10.]]);
    assert_eq!(rings[1], [[2., 2.], [2., 3.], [3., 3.], [3., 2.]]);
}

#[test]
fn make_valid_finds_bad_rings() {
    let check = |rings: Vec<[[f64; 2]; 4]>| {
        let mut rings: Rings = rings.into_iter().collect();
        make_valid(&mut rings).unwrap()
    };
    let bow_tie = [[0., 0.], [1., 1.], [1., 0.], [0., 1.]];
    assert_eq!(check(vec![bow_tie]), RingsCheck::RingNotSimple);
    let outside = vec![square(0., 0., 1.), square(2., 2., 1.)];
    assert_eq!(check(outside), RingsCheck::HolesMisplaced);
}

#[test]
fn contact_is_exact() {
    let polygon = |x, y| Rings::from_iter([square(x, y, 1.)]);
    let a = polygon(0., 0.);
    let contact = |b| contact(&a, &b).unwrap();
    assert_eq!(contact(polygon(0.5, 0.5)), PolygonContact::Overlapping);
    assert_eq!(contact(polygon(1., 0.)), PolygonContact::Touching);
    let just_apart = polygon(1.0_f64.next_up(), 0.);
    assert_eq!(contact(just_apart), PolygonContact::Apart);
}

#[test]
fn clip_gives_the_pieces() {
    let hole = {
        let mut hole = [[4., -1.], [6., -1.], [6., 11.], [4., 11.]];
        hole.reverse();
        hole
    };
    let polygon = Rings::from_iter([square(-5., -5., 20.), hole]);
    let pieces = clip(&polygon, &Rings::from_iter([square(0., 0., 10.)])).unwrap();
    assert_eq!(pieces.sizes, [4, 4]);
    let nothing = clip(&polygon, &Rings::from_iter([square(50., 0., 1.)])).unwrap();
    assert!(nothing.sizes.is_empty());
}

#[test]
fn triangulation_covers_a_polygon_with_a_hole() {
    let mut hole = square(1., 1., 1.);
    hole.reverse();
    let polygon = Rings::from_iter([square(0., 0., 3.), hole]);
    let triangles = triangulate(&polygon).unwrap().unwrap();
    assert_eq!(triangles.len(), 8);
    let points = polygon.coordinates.as_chunks::<2>().0;
    let area: f64 = triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| points[i as usize]);
            ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2.
        })
        .sum();
    assert_eq!(area, 8.0);
}

#[test]
fn edge_clearance_names_the_vertex() {
    let polygon = Rings::from_iter([vec![[0., 0.], [4., 0.], [4., 4.], [2., 0.1], [0., 4.]]]);
    let find = |dist| find_edge_clearance_violation(&polygon, dist).unwrap();
    assert_eq!(find(0.2), Some([2., 0.1]));
    assert_eq!(find(0.05), None);
}

#[test]
fn surfaces_are_checked_as_a_whole() {
    let points = [
        [0., 0., 0.],
        [4., 0., 0.],
        [4., 4., 0.],
        [0., 4., 0.],
        // through the square
        [1., 1., -1.],
        [2., 1., 1.],
        [1., 2., 1.],
    ];
    let flat = surface(&points, &[&[0, 1, 2, 3]]);
    assert_eq!(flat.halfedge_tables().unwrap().face_halfedge.len(), 2);
    assert_eq!(first_self_intersection(&flat).unwrap(), None);
    assert_eq!(connected_components(&flat).unwrap().count, 1);

    let pierced = surface(&points, &[&[0, 1, 2, 3], &[4, 5, 6]]);
    assert!(first_self_intersection(&pierced).unwrap().is_some());
    let components = connected_components(&pierced).unwrap();
    assert_eq!(components.count, 2);
    assert_eq!(components.component_of.len(), 3);
}

#[test]
fn reversed_turns_the_faces() {
    let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let up = surface(&points, &[&[0, 1, 2]]);
    let corners = |surface: &Surface| {
        let tables = surface.halfedge_tables().unwrap();
        let h = tables.face_halfedge[0] as usize;
        let next = tables.halfedge_next[h] as usize;
        (tables.halfedge_target[h] + 3 - tables.halfedge_target[next]) % 3
    };
    assert_ne!(corners(&up), corners(&reversed(&up).unwrap()));
}

#[test]
fn polygons_that_are_not_triangles_do_not_build() {
    let mut builder = SurfaceBuilder::new();
    for [x, y] in square(0., 0., 1.) {
        builder.add_vertex(Point3 { x, y, z: 0. }).unwrap();
    }
    builder.add_polygon(&[0, 1, 2, 3]).unwrap().unwrap();
    assert!(builder.build().is_err());
}

#[test]
fn shortest_path_turns_at_the_corner() {
    // An L around (1, 1), which is vertex 3.
    let points = [
        [0., 0., 0.],
        [3., 0., 0.],
        [3., 1., 0.],
        [1., 1., 0.],
        [1., 3., 0.],
        [0., 3., 0.],
    ];
    let l = surface(&points, &[&[0, 1, 2, 3], &[0, 3, 4, 5]]);
    let point = |x, y| Point3 { x, y, z: 0. };
    let mut tree = ShortestPathTree::new(&l, point(0.5, 2.5)).unwrap();
    let path = tree.trace(point(2.5, 0.5)).unwrap();
    let ends = (path.first().unwrap().point, path.last().unwrap().point);
    assert_eq!(ends, (point(2.5, 0.5), point(0.5, 2.5)));
    let mut turns = path.iter().filter(|p| p.on == Simplex::Vertex);
    assert_eq!(turns.next().unwrap().index, 3);
}

#[test]
fn seams_let_through_what_lies_behind() {
    let segment = |x1, y1, x2, y2| Segment { x1, y1, x2, y2 };
    let seam = segment(1., -1., 1., 1.);
    let reversed = segment(1., 1., 1., -1.);
    let scene = Scene {
        walls: vec![segment(2., -9., 2., 9.)],
        wall_ends: vec![0, 1],
        seams: vec![
            Seam {
                segment: seam,
                neighbor: 1,
            },
            Seam {
                segment: reversed,
                neighbor: 0,
            },
        ],
        seam_ends: vec![1, 2],
    };
    let parts = visible_wall_parts(&scene, [0., 0.], 0, 100.).unwrap();
    assert_eq!(parts.len(), 1);
    let y = |t: f64| -9. + 18. * t;
    let (low, high) = (
        parts[0].from.min(parts[0].to),
        parts[0].from.max(parts[0].to),
    );
    assert!((y(low) + 2.).abs() < 1e-9 && (y(high) - 2.).abs() < 1e-9);
    assert!(
        visible_wall_parts(&scene, [0., 0.], 0, 0.5)
            .unwrap()
            .is_empty()
    );
    for bad in [f64::INFINITY, f64::NAN] {
        assert!(visible_wall_parts(&scene, [0., 0.], 0, bad).is_err());
        assert!(visible_wall_parts(&scene, [bad, 0.], 0, 1.).is_err());
    }
}
