// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite. The reference vectors compare the circulation order to CGAL.
use cgal_glue::{Surface, SurfaceBuilder};
use simulator::{
    kernel::{Point, Point3},
    surface_mesh::{EdgeId, FaceId, SurfaceMesh, VertexId},
};

/// A square of four triangles around its centre, vertex 4.
fn fan() -> Surface {
    let mut builder = SurfaceBuilder::new();
    for (x, y) in [(0., 0.), (2., 0.), (2., 2.), (0., 2.), (1., 1.)] {
        builder.add_vertex(Point3 { x, y, z: 3.0 }).unwrap();
    }
    for corner in 0..4 {
        builder.add_face([corner, (corner + 1) % 4, 4]).unwrap();
    }
    builder.build().unwrap()
}

#[test]
fn counts_and_positions() {
    let mesh = SurfaceMesh::new(&fan()).unwrap();
    assert_eq!(mesh.vertex_count(), 5);
    assert_eq!(mesh.edge_count(), 8);
    assert_eq!(mesh.halfedge_count(), 16);
    assert_eq!(mesh.face_count(), 4);
    assert_eq!(mesh.vertices().last(), Some(VertexId(4)));
    assert_eq!(mesh.edges().last(), Some(EdgeId(7)));
    assert_eq!(mesh.faces().last(), Some(FaceId(3)));
    assert_eq!(mesh.point(VertexId(1)).z, 3.0);
    assert_eq!(mesh.point_xy(VertexId(1)), Point::new(2.0, 0.0));
}

#[test]
fn circulating_visits_every_neighbour_once() {
    let mesh = SurfaceMesh::new(&fan()).unwrap();
    for face in mesh.faces() {
        let around: Vec<_> = mesh
            .halfedges_around_face(mesh.face_halfedge(face))
            .collect();
        assert_eq!(around.len(), 3);
        assert!(around.iter().all(|&h| mesh.face(h) == Some(face)));
        assert_eq!(
            around.iter().map(|&h| mesh.target(h)).collect::<Vec<_>>(),
            mesh.face_vertices(face)
        );
        for h in around {
            assert_eq!(mesh.prev(mesh.next(h)), h);
            assert_eq!(h.edge().halfedge(0).opposite(), h.edge().halfedge(1));
        }
    }

    let centre = mesh.vertex_halfedge(VertexId(4)).unwrap();
    let mut faces: Vec<_> = mesh.faces_around_target(centre).flatten().collect();
    faces.sort();
    assert_eq!(faces, mesh.faces().collect::<Vec<_>>());

    let corner = mesh.vertex_halfedge(VertexId(0)).unwrap();
    assert!(mesh.is_border(corner));
    let faces: Vec<_> = mesh.faces_around_target(corner).collect();
    assert_eq!(faces.len(), 3);
    assert_eq!(faces.iter().filter(|face| face.is_none()).count(), 1);
    assert_eq!(mesh.edges().filter(|&e| mesh.is_border_edge(e)).count(), 4);
}
