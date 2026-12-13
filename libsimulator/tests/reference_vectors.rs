// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compares the primitives to the C++ version, bit for bit.
//!
//! `data/reference_vectors.txt` was written by `scripts/rust_port/reference_vectors.sh`. Set
//! `JPS_REFERENCE_VECTORS` to the path of another output to compare that instead.

use std::{
    collections::BTreeMap,
    env, fs,
    io::{BufRead, BufReader, Cursor},
    str::SplitN,
};

use cgal_glue::{SurfaceBuilder, surface::FaceHit};
use simulator::{
    aabb::Aabb,
    ellipse::Ellipse,
    fmt::{FmtDouble, FmtFixed},
    geometric_functions::intersects,
    kernel::{Point, Point3, Vector, distance, distance_squared, midpoint},
    line_segment::LineSegment,
    mathematics::{
        almost_equal, c_cbrt, clamp, hermite_interp, max, min, mollify_e0, sigmoid, sign,
    },
    operational_models::agent_rng::AgentRngSeeder,
    polygon::{PolyWithHoles, Polygon, as_wkt},
    predicates::{Orientation, collinear, coplanar, orientation},
    surface_mesh::{SurfaceMesh, VertexId},
};

/// The fields of a line: first the inputs are read, then the results are checked.
struct Case<'a> {
    rest: SplitN<'a, char>,
    mismatches: Vec<String>,
}

impl<'a> Case<'a> {
    fn new(fields: &'a str) -> Self {
        Self {
            rest: fields.splitn(usize::MAX, ' '),
            mismatches: vec![],
        }
    }

    fn field(&mut self) -> &'a str {
        self.rest.next().expect("another field")
    }

    /// All remaining fields.
    fn text(&mut self) -> String {
        self.rest.by_ref().collect::<Vec<_>>().join(" ")
    }

    fn double(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.field(), 16).expect("bits"))
    }

    fn doubles<const N: usize>(&mut self) -> [f64; N] {
        std::array::from_fn(|_| self.double())
    }

    fn integer<T: std::str::FromStr<Err: std::fmt::Debug>>(&mut self) -> T {
        self.field().parse().expect("an integer")
    }

    fn vector(&mut self) -> Vector {
        let [x, y] = self.doubles();
        Vector::new(x, y)
    }

    fn point(&mut self) -> Point {
        let [x, y] = self.doubles();
        Point::new(x, y)
    }

    fn point3(&mut self) -> Point3 {
        let [x, y, z] = self.doubles();
        Point3 { x, y, z }
    }

    fn segment(&mut self) -> LineSegment {
        LineSegment::new(self.point(), self.point())
    }

    fn check(&mut self, what: &str, actual: f64) {
        let expected = self.double();
        let same = actual.to_bits() == expected.to_bits() || actual.is_nan() && expected.is_nan();
        if !same {
            self.mismatches
                .push(format!("{what}: {actual:e} instead of {expected:e}"));
        }
    }

    fn check_vector(&mut self, what: &str, actual: Vector) {
        self.check(what, actual.x);
        self.check(what, actual.y);
    }

    fn check_point(&mut self, what: &str, actual: Point) {
        self.check(what, actual.x);
        self.check(what, actual.y);
    }

    fn check_integer(&mut self, what: &str, actual: impl Into<i128>) {
        let (expected, actual) = (self.integer::<i128>(), actual.into());
        if actual != expected {
            self.mismatches
                .push(format!("{what}: {actual} instead of {expected}"));
        }
    }

    fn check_text(&mut self, what: &str, actual: &str) {
        let expected = self.text();
        if actual != expected {
            self.mismatches
                .push(format!("{what}: {actual:?} instead of {expected:?}"));
        }
    }

    fn finish(mut self) -> Vec<String> {
        assert_eq!(self.rest.next(), None, "everything was compared");
        self.mismatches
    }
}

fn check_vector(case: &mut Case) {
    let (a, b, f) = (case.vector(), case.vector(), case.double());
    case.check_vector("a + b", a + b);
    case.check_vector("a - b", a - b);
    case.check_vector("-a", -a);
    case.check_vector("a * f", a * f);
    case.check_vector("a / f", a / f);
    case.check_vector("guarded_division", a.guarded_division(f).unwrap());
    let (norm, direction) = a.norm_and_normalized();
    case.check("norm_and_normalized", norm);
    case.check_vector("norm_and_normalized", direction);
    case.check_vector("normalized", a.normalized());
    case.check("norm", a.norm());
    case.check("norm_square", a.norm_square());
    case.check("scalar_product", a.scalar_product(b));
    case.check("cross_product", a.cross_product(b));
    case.check_vector("rotate", a.rotate(b.x, b.y));
    case.check_vector("rotate90_deg", a.rotate90_deg());
    case.check_integer("is_zero_length", a.is_zero_length());
    case.check_integer("is_unit_length", a.is_unit_length());
}

fn check_point(case: &mut Case) {
    let (p, q, a) = (case.point(), case.point(), case.vector());
    let [c, s] = case.doubles();
    case.check_vector("p - q", p - q);
    case.check_point("p + a", p + a);
    case.check_point("p - a", p - a);
    case.check_point("midpoint", midpoint(p, q));
    case.check("distance", distance(p, q));
    case.check("distance_squared", distance_squared(p, q));
    case.check_integer("p < q", p < q);
    case.check_vector("to ellipse", p.transform_to_ellipse_coordinates(q, c, s));
    case.check_point(
        "to cartesian",
        a.transform_to_cartesian_coordinates(p, c, s),
    );
}

fn check_segment(case: &mut Case) {
    let (segment, p, v) = (case.segment(), case.point(), case.vector());
    case.check_vector("normal_vec", segment.normal_vec());
    case.check("normal_comp", segment.normal_comp(v));
    case.check_point("shortest_point", segment.shortest_point(p));
    case.check("dist_to", segment.dist_to(p));
    case.check("length_square", segment.length_square());
}

fn check_intersects(case: &mut Case) {
    let (a, b) = (case.segment(), case.segment());
    case.check_integer("intersects", intersects(a, b));
}

fn check_orientation(case: &mut Case) {
    let turn = orientation(case.point(), case.point(), case.point());
    let turn = match turn {
        Orientation::Clockwise => -1,
        Orientation::Collinear => 0,
        Orientation::Counterclockwise => 1,
    };
    case.check_integer("orientation", turn);
}

fn check_aabb(case: &mut Case) {
    let aabb = Aabb::new(case.point(), case.point());
    let (segment, p) = (case.segment(), case.point());
    case.check_integer("inside", aabb.inside(p));
    case.check_integer("intersects", aabb.intersects(segment));
}

fn check_space(case: &mut Case) {
    let [p, q, r, s] = std::array::from_fn(|_| case.point3());
    case.check_integer("coplanar", coplanar(p, q, r, s));
    case.check_integer("collinear", collinear(p, q, r));
}

fn check_ellipse(case: &mut Case) {
    let mut ellipse = || {
        let [av, amin, bmax, bmin] = case.doubles();
        Ellipse {
            av,
            amin,
            bmax,
            bmin,
        }
    };
    let (e1, e2) = (ellipse(), ellipse());
    let (c1, c2) = (case.point(), case.point());
    let (o1, o2) = (case.vector(), case.vector());
    let [scale1, scale2, speed1, speed2] = case.doubles();
    case.check("get_ea", e1.get_ea(speed1));
    case.check("get_eb", e1.get_eb(scale1));
    case.check_point(
        "point_on_ellipse",
        e1.point_on_ellipse(c2 - c1, scale1, c1, speed1, o1),
    );
    case.check(
        "effective_distance_to_ellipse",
        e1.effective_distance_to_ellipse(&e2, c1, c2, scale1, scale2, speed1, speed2, o1, o2),
    );
}

fn check_math(case: &mut Case) {
    let [a, b, c] = case.doubles();
    case.check_integer("almost_equal", almost_equal(a, b, 1e-6));
    case.check("sign", sign(a));
    case.check("sigmoid", sigmoid(a, b, c));
    let (real, imaginary) = c_cbrt((a, b));
    case.check("c_cbrt real", real);
    case.check("c_cbrt imaginary", imaginary);
    case.check("min", min(a, b));
    case.check("max", max(a, b));
    case.check("clamp", clamp(c, min(a, b), max(a, b)));
}

fn check_hermite(case: &mut Case) {
    let [t, x1, x2, y1, y2, dy1, dy2] = case.doubles();
    case.check(
        "hermite_interp",
        hermite_interp(t, x1, x2, y1, y2, dy1, dy2),
    );
}

fn check_mollify(case: &mut Case) {
    let (target, dt, delay) = (case.vector(), case.double(), case.integer());
    let e0 = case.vector();
    case.check_vector("mollify_e0", mollify_e0(target, dt, delay, e0));
}

fn check_polygon(case: &mut Case) {
    let corner_count: usize = case.integer();
    let corners: Vec<_> = (0..corner_count).map(|_| case.point()).collect();
    let polygon = Polygon::new(&corners);
    let query_count: usize = case.integer();
    let polygon = match polygon {
        Ok(polygon) if query_count > 0 => polygon,
        Ok(_) => return case.check_text("Polygon::new", "accepted"),
        Err(error) => return case.check_text("Polygon::new", &error.to_string()),
    };
    let queries: Vec<_> = (0..query_count).map(|_| case.point()).collect();
    for q in queries {
        case.check_integer("is_inside", polygon.is_inside(q));
    }
    case.check_integer("is_convex", polygon.is_convex());
    case.check_point("centroid", polygon.centroid());
    let (centre, radius) = polygon.containing_circle();
    case.check_point("containing_circle", centre);
    case.check("containing_circle", radius);
    let polygon = PolyWithHoles {
        outer: polygon.into_ring(),
        holes: vec![],
    };
    case.check_text("as_wkt", &as_wkt(&polygon).unwrap());
}

fn check_rng(case: &mut Case) {
    let mut seeder = AgentRngSeeder::new(case.integer());
    seeder.next_stream();
    let mut rng = seeder.next_stream();
    for _ in 0..4 {
        case.check_integer("draw", rng.draw());
    }
    let [low, high] = case.doubles();
    let (first, last) = (case.integer(), case.integer());
    for _ in 0..4 {
        case.check("uniform_real", rng.uniform_real(low, high));
        case.check_integer("uniform_int", rng.uniform_int(first, last));
    }
}

fn check_fmt(case: &mut Case) {
    let value = FmtDouble(case.double()).to_string();
    case.check_text("FmtDouble", &value);
}

fn check_fixed(case: &mut Case) {
    let value = FmtFixed(case.double()).to_string();
    case.check_text("FmtFixed", &value);
}

fn check_mesh(case: &mut Case) {
    let mut builder = SurfaceBuilder::new();
    let vertex_count: usize = case.integer();
    for _ in 0..vertex_count {
        builder.add_vertex(case.point3()).unwrap();
    }
    let triangle_count: usize = case.integer();
    for _ in 0..triangle_count {
        let triangle = std::array::from_fn(|_| case.integer());
        let face = builder.add_face(triangle).unwrap();
        case.check_integer("add_face", face.is_some());
    }
    let surface = builder.build().unwrap();
    let mesh = SurfaceMesh::new(&surface).unwrap();

    case.check_integer("face_count", mesh.face_count() as u64);
    for f in mesh.faces() {
        case.check_integer("face", f.0);
        for v in mesh.face_vertices(f) {
            case.check_integer("face_vertices", v.0);
        }
        for h in mesh.halfedges_around_face(mesh.face_halfedge(f)) {
            case.check_integer("halfedges_around_face", h.0);
        }
    }
    case.check_integer("edge_count", mesh.edge_count() as u64);
    for e in mesh.edges() {
        case.check_integer("edge", e.0);
        for side in [0, 1] {
            let h = e.halfedge(side);
            case.check_integer("halfedge", h.0);
            case.check_integer("source", mesh.source(h).0);
            case.check_integer("target", mesh.target(h).0);
            case.check_integer("face", mesh.face(h).map_or(-1, |f| i64::from(f.0)));
            case.check_integer("next", mesh.next(h).0);
            case.check_integer("prev", mesh.prev(h).0);
            case.check_integer("opposite", h.opposite().0);
        }
        case.check_integer("is_border_edge", mesh.is_border_edge(e));
    }
    for v in mesh.vertices() {
        case.check_integer("vertex", v.0);
        let Some(start) = mesh.vertex_halfedge(VertexId(v.0)) else {
            case.check_integer("vertex_halfedge", -1);
            continue;
        };
        case.check_integer("vertex_halfedge", start.0);
        let faces: Vec<_> = mesh.faces_around_target(start).collect();
        case.check_integer("faces_around_target", faces.len() as u64);
        for f in faces {
            case.check_integer("faces_around_target", f.map_or(-1, |f| i64::from(f.0)));
        }
    }

    let check_hit = |case: &mut Case, what: &str, hit: FaceHit| {
        case.check_integer(what, hit.face);
        case.check(what, hit.point.x);
        case.check(what, hit.point.y);
        case.check(what, hit.point.z);
    };
    for _ in 0..case.integer() {
        let p = case.point3();
        let hit = surface.first_hit_below(p).unwrap();
        case.check_integer("first_hit_below", hit.is_some());
        if let Some(hit) = hit {
            check_hit(case, "first_hit_below", hit);
        }
        let hits = surface.faces_on_vertical_line(p.x, p.y).unwrap();
        case.check_integer("faces_on_vertical_line", hits.len() as u64);
        for hit in hits {
            check_hit(case, "faces_on_vertical_line", hit);
        }
    }
}

#[test]
#[cfg_attr(
    not(all(target_os = "macos", target_arch = "aarch64")),
    ignore = "the results depend on the math library and were recorded on an arm64 Mac; \
              set JPS_REFERENCE_VECTORS to a recording of this system"
)]
fn primitives_give_the_same_bits_as_the_cpp_version() {
    let lines: Box<dyn BufRead> = match env::var_os("JPS_REFERENCE_VECTORS") {
        Some(path) => Box::new(BufReader::new(fs::File::open(path).unwrap())),
        None => Box::new(Cursor::new(include_str!("data/reference_vectors.txt"))),
    };

    let mut compared = BTreeMap::new();
    let mut differing = BTreeMap::new();
    for line in lines.lines() {
        let line = line.unwrap();
        let (name, fields) = line.split_once(' ').expect("a name and fields");
        let check = match name {
            "vector" => check_vector,
            "point" => check_point,
            "segment" => check_segment,
            "intersects" => check_intersects,
            "orientation" => check_orientation,
            "aabb" => check_aabb,
            "space" => check_space,
            "ellipse" => check_ellipse,
            "math" => check_math,
            "hermite" => check_hermite,
            "mollify" => check_mollify,
            "polygon" => check_polygon,
            "rng" => check_rng,
            "fmt" => check_fmt,
            "fixed" => check_fixed,
            "mesh" => check_mesh,
            _ => panic!("unknown case {name}"),
        };
        let mut case = Case::new(fields);
        check(&mut case);
        let mismatches = case.finish();
        *compared.entry(name.to_owned()).or_insert(0) += 1;
        if !mismatches.is_empty() {
            let count = differing.entry(name.to_owned()).or_insert(0);
            *count += 1;
            if *count <= 3 {
                eprintln!("{line}\n    {}", mismatches.join("\n    "));
            }
        }
    }
    println!("compared: {compared:?}");
    assert_eq!(differing, BTreeMap::new(), "of {compared:?}");
    assert_eq!(
        compared.len(),
        16,
        "every kind of case occurs: {compared:?}"
    );
}
