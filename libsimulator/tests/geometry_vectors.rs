// SPDX-License-Identifier: LGPL-3.0-or-later
//! Compares the geometry to the C++ version, bit for bit.
//!
//! `data/geometry_vectors.txt` was written by `scripts/rust_port/geometry_vectors.sh`. Set
//! `JPS_GEOMETRY_VECTORS` to the path of another output to compare that instead.

use std::{
    collections::BTreeMap,
    env, fmt, fs,
    io::{BufRead, BufReader, Cursor},
    str::SplitWhitespace,
    sync::Arc,
};

use simulator::{
    error::{Error, Result},
    geometry::{
        FaceLocation, Geometry, GeometryBuilder, Location, RegionId, Walk,
        boundary_index::{BoundaryIndex, NaiveBoundaryIndex},
        projected_boundary::{is_projection_strictly_simple, region_boundary},
        segment_grid::{SegmentGrid, cells_from_line_segment},
        split_into_regions,
        validation::{PolygonMesh, find_clearance_violation, normalise_and_validate_mesh},
    },
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Polygon, Ring},
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

/// The inputs of a command.
struct Inputs<'a>(SplitWhitespace<'a>);

impl Inputs<'_> {
    fn integer(&mut self) -> usize {
        self.0.next().unwrap().parse().unwrap()
    }

    fn region(&mut self) -> RegionId {
        RegionId(self.integer())
    }

    fn double(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.0.next().unwrap(), 16).unwrap())
    }

    fn vector(&mut self) -> Vector {
        Vector::new(self.double(), self.double())
    }

    fn point(&mut self) -> Point {
        Point::new(self.double(), self.double())
    }

    fn point3(&mut self) -> Point3 {
        Point3 {
            x: self.double(),
            y: self.double(),
            z: self.double(),
        }
    }

    fn segment(&mut self) -> LineSegment {
        LineSegment::new(self.point(), self.point())
    }

    fn list<T>(&mut self, mut item: impl FnMut(&mut Self) -> T) -> Vec<T> {
        (0..self.integer()).map(|_| item(self)).collect()
    }

    fn ring(&mut self) -> Ring {
        self.list(Self::point)
    }

    fn name(&mut self) -> &str {
        self.0.next().unwrap().trim_matches('\'')
    }
}

/// The answer to a command: words separated by spaces.
#[derive(Default)]
struct Words(String);

impl Words {
    fn word(&mut self, word: impl fmt::Display) {
        use fmt::Write;
        let separator = if self.0.is_empty() { "" } else { " " };
        write!(self.0, "{separator}{word}").unwrap();
    }

    fn double(&mut self, value: f64) {
        // The bits of a NaN say nothing.
        let canonical = if value.is_nan() { f64::NAN } else { value };
        self.word(format_args!("{:x}", canonical.to_bits()));
    }

    fn point(&mut self, p: Point) {
        self.double(p.x);
        self.double(p.y);
    }

    fn point3(&mut self, p: Point3) {
        self.double(p.x);
        self.double(p.y);
        self.double(p.z);
    }

    fn segment(&mut self, s: LineSegment) {
        self.point(s.p1);
        self.point(s.p2);
    }

    fn segments(&mut self, segments: &[LineSegment]) {
        self.word(segments.len());
        for &s in segments {
            self.segment(s);
        }
    }

    fn ring(&mut self, ring: &[Point]) {
        self.word(ring.len());
        for &p in ring {
            self.point(p);
        }
    }

    fn location(&mut self, location: &Location) {
        self.point(location.xy());
        self.double(location.z());
        self.word(location.region());
    }

    fn hit(&mut self, hit: Option<FaceLocation>) {
        match hit {
            None => self.word("none"),
            Some(hit) => {
                self.word(hit.face.index());
                self.point3(hit.point);
            }
        }
    }
}

fn describe(error: &Error) -> String {
    let kind = match error {
        Error::Simulation(_) => "Simulation",
        Error::NotFound(_) => "NotFound",
        Error::InvalidValue(_) => "InvalidValue",
        Error::InvalidType(_) => "InvalidType",
        Error::Internal(_) => "Internal",
        Error::OutOfMemory(_) | Error::WrongStateType | Error::External(_) => "External",
    };
    format!("{kind}: {error}").replace('\n', "|")
}

/// What the commands of a case build on.
#[derive(Default)]
struct Case {
    builder: GeometryBuilder,
    geometry: Option<Arc<Geometry>>,
    naive: Option<NaiveBoundaryIndex>,
    engine: Option<SurfaceMeshShortestPathRoutingEngine>,
    who: Option<Location>,
    other: Option<Location>,
    grid: SegmentGrid,
}

impl Case {
    fn geometry(&self) -> &Arc<Geometry> {
        self.geometry.as_ref().expect("a geometry")
    }

    fn set_geometry(&mut self, geometry: Arc<Geometry>, words: &mut Words) -> Result<()> {
        words.word(geometry.region_count());
        let index = NaiveBoundaryIndex::new(geometry.mesh(), geometry.region_split())?;
        self.naive = Some(index);
        self.geometry = Some(geometry);
        Ok(())
    }

    fn who(&self) -> &Location {
        self.who.as_ref().expect("a location")
    }

    fn run(&mut self, command: &str, inputs: &mut Inputs, words: &mut Words) -> Result<()> {
        match command {
            "region" => {
                let height = inputs.double();
                let polygon = PolyWithHoles {
                    outer: inputs.ring(),
                    holes: inputs.list(Inputs::ring),
                };
                words.word(self.builder.add_region(&polygon, height, inputs.name())?);
            }
            "connect" => {
                let (a, from) = (inputs.region(), inputs.segment());
                let (b, to) = (inputs.region(), inputs.segment());
                let name = inputs.name();
                words.word(self.builder.connect_regions(a, from, b, to, name)?);
            }
            "build" => {
                let geometry = self.builder.build()?;
                self.set_geometry(geometry, words)?;
            }
            "mesh" => {
                let mesh = PolygonMesh {
                    vertices: inputs.list(Inputs::point3),
                    faces: inputs.list(|i| i.list(|i| i.integer() as u32)),
                };
                let geometry = Geometry::new(normalise_and_validate_mesh(&mesh)?)?;
                self.set_geometry(geometry, words)?;
            }
            "engine" => {
                let geometry = Arc::clone(self.geometry());
                let engine = SurfaceMeshShortestPathRoutingEngine::new(geometry, inputs.double());
                self.engine = Some(engine?);
            }
            "grid" => {
                self.grid = SegmentGrid::new(inputs.list(Inputs::segment));
                words.word(self.grid.segments().len());
            }
            "cells" => {
                for cell in cells_from_line_segment(inputs.segment()) {
                    words.word(cell.x);
                    words.word(cell.y);
                }
            }
            "crosses" => words.word(u8::from(self.grid.intersects_any(inputs.segment()))),
            "around" => {
                let (p, radius) = (inputs.point(), inputs.double());
                for near in self.grid.line_segments_in_distance_to(radius, p) {
                    words.segment(near);
                }
                words.word("|");
                let mut candidates = self.grid.line_segments_in_approx_distance_to(p).to_vec();
                candidates.sort_by(|a, b| a.partial_cmp(b).unwrap());
                words.segments(&candidates);
            }
            "apart" => {
                let dist = inputs.double();
                match find_clearance_violation(inputs.list(Inputs::point3), dist)? {
                    None => words.word("none"),
                    Some((p, q)) => {
                        words.point3(p);
                        words.point3(q);
                    }
                }
            }
            _ => self.ask(command, inputs, words)?,
        }
        Ok(())
    }

    /// The commands that need a geometry.
    fn ask(&mut self, command: &str, inputs: &mut Inputs, words: &mut Words) -> Result<()> {
        let geometry = Arc::clone(self.geometry());
        let mesh = geometry.mesh();
        match command {
            "vertices" => geometry.vertices().iter().for_each(|&p| words.point3(p)),
            "triangles" => {
                for corner in geometry.triangles().into_iter().flatten() {
                    words.word(corner);
                }
            }
            "halfedges" => {
                for h in mesh.halfedges() {
                    words.word(mesh.target(h).index());
                    words.word(mesh.next(h).index());
                    words.word(u8::from(mesh.is_border(h)));
                }
                for v in mesh.vertices() {
                    match mesh.vertex_halfedge(v) {
                        Some(h) => words.word(h.index()),
                        None => words.word(-1),
                    }
                }
            }
            "regions" => {
                words.word(mesh.face_count());
                mesh.faces().for_each(|f| words.word(geometry.region_of(f)));
            }
            "normals" => {
                for c in mesh.faces().flat_map(|f| mesh.face_normal(f)) {
                    words.double(c);
                }
            }
            "polygon" => {
                let polygon = geometry.polygon(inputs.region())?;
                words.ring(&polygon.outer);
                words.word(polygon.holes.len());
                polygon.holes.iter().for_each(|hole| words.ring(hole));
            }
            "seams" => {
                for (id, region) in geometry
                    .region_ids()
                    .zip(geometry.region_graph_2d().unwrap())
                {
                    words.word("|");
                    words.word(geometry.region_name(id));
                    words.ring(&region.polygon.outer);
                    for (other, seam) in &region.seams {
                        words.word(other);
                        words.word(seam.ring);
                        words.word(seam.index);
                    }
                }
            }
            "split" => {
                let split = split_into_regions(mesh);
                words.word(split.count);
                words.word(split.region.len());
                split.region.iter().for_each(|region| words.word(region));
            }
            "boundary" => {
                let every = inputs.integer();
                let boundary = region_boundary(mesh, |f| every == 1 || f.index() % every != 0);
                words.word(u8::from(is_projection_strictly_simple(mesh, &boundary)));
                boundary.iter().for_each(|h| words.word(h.index()));
            }
            "near_z" => {
                let (xy, z, tolerance) = (inputs.point(), inputs.double(), inputs.double());
                words.hit(geometry.locate_near_z(xy, z, tolerance)?);
            }
            "below" => words.hit(geometry.face_below(inputs.point3())?),
            "who" => {
                self.who = None;
                let who = geometry.get_location(inputs.point(), inputs.region())?;
                words.location(&who);
                self.who = Some(who);
            }
            "other" => {
                self.other = None;
                let other = geometry.get_location(inputs.point(), inputs.region())?;
                words.location(&other);
                self.other = Some(other);
            }
            "clearance" => words.double(geometry.clearance(self.who())?),
            "walls" => {
                let walls = geometry.line_segments_in_range(self.who(), inputs.double())?;
                words.segments(&walls);
            }
            "naive" => {
                let index = self.naive.as_ref().expect("an index");
                words.segments(&index.query(self.who(), inputs.double())?);
            }
            "along" => {
                let is_clear = geometry.no_geometry_along(self.who(), inputs.vector())?;
                words.word(u8::from(is_clear));
            }
            "between" => {
                let (who, other) = (self.who(), self.other.as_ref().expect("a location"));
                for (a, b) in [(who, other), (other, who)] {
                    words.word(u8::from(geometry.no_geometry_between(a, b)?));
                }
            }
            "walk" | "probe" => match self.who().walk_on_surface(&geometry, inputs.vector())? {
                Walk::Arrived(location) => {
                    words.location(&location);
                    if command == "walk" {
                        self.who = Some(location);
                    }
                }
                Walk::Blocked(wall) => {
                    words.word("wall");
                    words.segment(wall);
                }
            },
            "path" => {
                let engine = self.engine.as_mut().expect("an engine");
                let path = engine.get_shortest_path(inputs.point3(), inputs.point3())?;
                words.word(path.len());
                path.into_iter().for_each(|p| words.point3(p));
            }
            "orientation" => {
                let (who, other) = (self.who.unwrap(), self.other.unwrap());
                let engine = self.engine.as_mut().expect("an engine");
                let heading = engine.get_orientation(&who, &other)?;
                words.double(heading.x);
                words.double(heading.y);
            }
            "clip" => {
                let region = inputs.region();
                let area = Polygon::new(&inputs.ring())?;
                for piece in geometry.clip_to_region(&area, region)? {
                    words.word(piece.region_id);
                    words.ring(&piece.polygon);
                }
            }
            _ => panic!("unknown command {command}"),
        }
        Ok(())
    }
}

/// FNV-1a
fn hash(text: &str) -> String {
    let hash = text.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3)
    });
    format!("#{hash:x}")
}

/// Looking for walls along a way or within a distance that is not finite is an error, other than in
/// the C++ version.
fn is_rejected(question: &str) -> bool {
    let (command, inputs) = question.split_once(' ').unwrap_or((question, ""));
    matches!(command, "walls" | "along")
        && inputs
            .split_whitespace()
            .any(|word| !f64::from_bits(u64::from_str_radix(word, 16).unwrap()).is_finite())
}

#[test]
#[cfg_attr(
    not(all(target_os = "macos", target_arch = "aarch64")),
    ignore = "the results depend on the math library and were recorded on an arm64 Mac; \
              set JPS_GEOMETRY_VECTORS to a recording of this system"
)]
fn geometry_gives_the_same_bits_as_the_cpp_version() {
    let lines: Box<dyn BufRead> = match env::var_os("JPS_GEOMETRY_VECTORS") {
        Some(path) => Box::new(BufReader::new(fs::File::open(path).unwrap())),
        None => Box::new(Cursor::new(include_str!("data/geometry_vectors.txt"))),
    };

    let mut case = Case::default();
    let mut title = String::new();
    let mut compared = BTreeMap::new();
    let mut differing = BTreeMap::new();
    // What the C++ version could not answer.
    let mut unanswered: BTreeMap<_, usize> = BTreeMap::new();
    for line in lines.lines() {
        let line = line.unwrap();
        let (question, expected) = line.split_once(" =>").expect("a question and its answer");
        let expected = expected.strip_prefix(' ').unwrap_or(expected);
        let (command, inputs) = question.split_once(' ').unwrap_or((question, ""));
        if command == "case" {
            case = Case::default();
            title = question.to_owned();
            continue;
        }
        let mut words = Words::default();
        let mut inputs = Inputs(inputs.split_whitespace());
        let full = match case.run(command, &mut inputs, &mut words) {
            Ok(()) => words.0,
            Err(error) => describe(&error),
        };
        assert_eq!(inputs.0.next(), None, "{title}: {line}");
        if is_rejected(question) {
            // The C++ version crashes, hangs or gives an answer that means nothing.
            assert!(
                full.starts_with("InvalidValue: "),
                "{title}: {line}\n{full}"
            );
            *unanswered.entry(format!("{command} rejected")).or_default() += 1;
            continue;
        }
        if expected.starts_with('!') {
            // Crashes and hangs are only recorded on request, see --wild.
            let is_own_recording = env::var_os("JPS_GEOMETRY_VECTORS").is_none();
            assert!(!is_own_recording || expected == "!undefined", "{line}");
            let key = format!(
                "{command} {expected} -> {}",
                full.split(' ').next().unwrap()
            );
            *unanswered.entry(key).or_default() += 1;
            continue;
        }
        *compared.entry(command.to_owned()).or_insert(0) += 1;
        let is_same = if expected.starts_with('#') {
            hash(&full) == expected
        } else {
            full == expected
        };
        if !is_same {
            let count = differing.entry(command.to_owned()).or_insert(0);
            *count += 1;
            if *count <= 3 {
                eprintln!("{title}: {line}\n    Rust: {full}");
            }
        }
    }
    println!("compared: {compared:?}\nunanswered: {unanswered:#?}");
    assert_eq!(differing, BTreeMap::new(), "of {compared:?}");
}
