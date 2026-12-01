//! Right wing of a long-range twin-aisle airliner in the class of the
//! Boeing 787-8, with its complete set of moving surfaces.
//!
//! The planform is an approximation from publicly quoted figures (semi-span,
//! leading-edge sweep, trailing-edge kink behind the engine); it is not
//! manufacturer data. World axes: x aft, y up, z outboard; z = 0 is the
//! aircraft centreline, the wing root sits at the side of body.

use super::dropped_hinge_flap::{dropped_hinge_flap, trailing_edge, DroppedHingeFlapParams, Spanwise, SupportSpec};
use super::geometry::{identity16, line_sweep, SweptFrame, DEG};
use super::hinged_surface::{hinged_surface, Drive, HingedSurfaceParams, Tracks};
use crate::compose::{merge_definitions, prefix_definition};
use crate::definition::{BodyDef, MechanismDefinition, SystemDef};
use crate::visual::{beam_mesh, loft_mesh, Point2, Point3, Style};
use crate::Error;

#[derive(Clone, Debug, PartialEq)]
pub struct WidebodyWingParams {
    pub name: String,
    pub description: String,
    /// Spanwise stations: side of body, trailing-edge kink, tip.
    pub root: f64,
    pub kink: f64,
    pub tip: f64,
    pub leading_edge_sweep: f64,
    /// Trailing-edge sweep inboard and outboard of the kink.
    pub trailing_edge_sweep_inboard: f64,
    pub trailing_edge_sweep_outboard: f64,
    /// Chord at the side of body.
    pub root_chord: f64,
    /// Thickness-to-chord ratio at root and tip.
    pub thickness_root: f64,
    pub thickness_tip: f64,
    /// Engine centreline station.
    pub engine_station: f64,
}

impl Default for WidebodyWingParams {
    fn default() -> Self {
        WidebodyWingParams {
            name: "Widebody Wing (787-class)".into(),
            description: "Right wing of a 787-class twin-aisle airliner (approximate public planform) with all moving surfaces: \
                inboard Krueger flap and six slats on the leading edge; dropped-hinge inboard and outboard flaps (two \
                supports each, split panels, driven rotary actuators), flaperon behind the engine and outboard aileron on \
                the trailing edge; seven spoilers. Drive groups move each kind of surface together."
                .into(),
            root: 3.0,
            kink: 10.0,
            tip: 30.0,
            leading_edge_sweep: 32.2 * DEG,
            trailing_edge_sweep_inboard: 5.0 * DEG,
            trailing_edge_sweep_outboard: 21.0 * DEG,
            root_chord: 10.5,
            thickness_root: 0.13,
            thickness_tip: 0.09,
            engine_station: 9.6,
        }
    }
}

/// Normalised airfoil (x/c, y/c per unit thickness ratio), convex, counter-clockwise from the trailing edge.
#[rustfmt::skip]
const AIRFOIL: [Point2; 10] = [
    [1.0, 0.0], [0.95, 0.09], [0.5, 0.46], [0.15, 0.5], [0.02, 0.23], [0.0, 0.0],
    [0.02, -0.15], [0.15, -0.35], [0.5, -0.31], [0.95, -0.04],
];

const WING: &str = "#64748b";
const ENGINE: &str = "#475569";
const SLAT: &str = "#a5b4fc";
const SPOILER: &str = "#e2e8f0";
const AILERON: &str = "#bae6fd";

/// Wing planform and section helpers.
struct Planform<'a>(&'a WidebodyWingParams);

impl Planform<'_> {
    fn le(&self, z: f64) -> f64 {
        (z - self.0.root) * self.0.leading_edge_sweep.tan()
    }
    fn te(&self, z: f64) -> f64 {
        let p = self.0;
        if z <= p.kink {
            p.root_chord + (z - p.root) * p.trailing_edge_sweep_inboard.tan()
        } else {
            let te_kink = p.root_chord + (p.kink - p.root) * p.trailing_edge_sweep_inboard.tan();
            te_kink + (z - p.kink) * p.trailing_edge_sweep_outboard.tan()
        }
    }
    fn chord(&self, z: f64) -> f64 {
        self.te(z) - self.le(z)
    }
    fn tc(&self, z: f64) -> f64 {
        let p = self.0;
        p.thickness_root + (p.thickness_tip - p.thickness_root) * (z - p.root) / (p.tip - p.root)
    }
    /// Upper (`upper`) or lower surface height at chord fraction f, linearly interpolated.
    fn surface(&self, f: f64, z: f64, upper: bool) -> f64 {
        let mut pts: Vec<Point2> = AIRFOIL.iter().copied().filter(|&[_, y]| if upper { y >= 0.0 } else { y <= 0.0 }).collect();
        pts.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let i = pts.iter().position(|&[x, _]| x >= f).map_or(1, |i| i.max(1));
        let ([x0, y0], [x1, y1]) = (pts[i - 1], pts[i]);
        (y0 + (y1 - y0) * (f - x0) / (x1 - x0)) * self.tc(z) * self.chord(z)
    }
    /// World point at chord fraction f and height y on station z.
    fn at(&self, f: f64, y: f64, z: f64) -> Point3 {
        [self.le(z) + f * self.chord(z), y, z]
    }
    /// Streamwise section of the fixed wing between chord fractions f0 and f1.
    fn section(&self, z: f64, f0: f64, f1: f64) -> Vec<Point3> {
        AIRFOIL.iter().map(|&[x, y]| [self.le(z) + (f0 + x * (f1 - f0)) * self.chord(z), y * self.tc(z) * self.chord(z), z]).collect()
    }
}

/// Fixed structure: wing box, engine nacelle and pylon (representation only).
fn wing_structure(p: &WidebodyWingParams, w: &Planform) -> MechanismDefinition {
    let wing_box = |z0: f64, z1: f64| loft_mesh(&w.section(z0, 0.12, 0.7), &w.section(z1, 0.12, 0.7), Style::color(WING));
    let ze = p.engine_station;
    let nacelle_top = w.surface(0.2, ze, false) - 1.4;
    let visuals = vec![
        wing_box(p.root, p.kink),
        wing_box(p.kink, p.tip),
        beam_mesh([w.le(ze) - 4.2, nacelle_top - 1.4, ze], [w.le(ze) + 1.2, nacelle_top - 1.4, ze], 2.8, 2.8, Style::color(ENGINE)),
        beam_mesh([w.le(ze) - 2.5, nacelle_top, ze], [w.le(ze) + 1.5, w.surface(0.3, ze, false), ze], 0.5, 0.9, Style::color(ENGINE)),
    ];
    MechanismDefinition {
        name: "structure".into(),
        system: SystemDef {
            bodies: vec![BodyDef { id: "wing".into(), transform: Some(identity16()), nodes: vec![], visuals }],
            global_nodes: vec![],
            joints: vec![],
        },
        ..Default::default()
    }
}

/// Places a dropped-hinge flap between stations z0 and z1 so that its trailing
/// edge lies on the wing trailing edge and its chord is `chord_fraction` of the
/// local wing chord.
fn place_flap(w: &Planform, z0: f64, z1: f64, chord_fraction: f64, name: &str) -> Result<MechanismDefinition, Error> {
    let d = DroppedHingeFlapParams::default();
    let te = trailing_edge(&d.profile);
    let le = d.profile[0];
    let profile_chord = te[0] - le[0];
    let cr = chord_fraction * w.chord(z0) / profile_chord;
    let ct = chord_fraction * w.chord(z1) / profile_chord;
    // Hinge points: trailing edge minus the (scaled) hinge→TE offset, normal to the hinge line.
    let te_offset = [te[0] - d.hinge[0], te[1] - d.hinge[1]];
    let mut sweep = (w.te(z1) - w.te(z0)).atan2(z1 - z0);
    let (mut h0, mut h1) = ([0.0; 3], [0.0; 3]);
    for _ in 0..5 {
        let r = SweptFrame::new(sweep, [0.0; 3]);
        let o0 = r.rotate([te_offset[0] * cr, te_offset[1] * cr, 0.0]);
        let o1 = r.rotate([te_offset[0] * ct, te_offset[1] * ct, 0.0]);
        h0 = [w.te(z0) - o0[0], -o0[1], z0 - o0[2]];
        h1 = [w.te(z1) - o1[0], -o1[1], z1 - o1[2]];
        sweep = line_sweep(h0, h1).0;
    }
    let length = line_sweep(h0, h1).1;
    dropped_hinge_flap(&DroppedHingeFlapParams {
        name: name.into(),
        description: String::new(),
        origin: Some(h0),
        hinge_sweep: sweep,
        span: [0.0, length],
        split_station: length / 2.0,
        supports: [
            SupportSpec { station: length / 4.0, spanwise: Spanwise::Fixed },
            SupportSpec { station: 3.0 * length / 4.0, spanwise: Spanwise::Free },
        ],
        chord_scale: cr,
        taper: ct / cr,
        wing_structure: false,
        actuator_group: Some("Flaps".into()),
        // 0.1 mm: positions ~25 m from the origin are compared at this tolerance in
        // single-precision front ends too.
        tolerance: 1e-4,
        ..d
    })
}

/// Hinged surface whose hinge lies at chord fraction `f` and height `height(z)` between stations z0 and z1.
#[allow(clippy::too_many_arguments)]
fn place_surface(
    w: &Planform,
    z0: f64,
    z1: f64,
    f: f64,
    height: &dyn Fn(f64) -> f64,
    chord_fraction: f64,
    name: &str,
    profile: Vec<Point2>,
    drive: Drive,
    range: [f64; 2],
    deploy_down: bool,
    group: &str,
    color: &str,
) -> Result<MechanismDefinition, Error> {
    hinged_surface(&HingedSurfaceParams {
        name: name.into(),
        deploy_down,
        actuator_group: Some(group.into()),
        color: color.into(),
        ..HingedSurfaceParams::new(
            w.at(f, height(z0), z0),
            w.at(f, height(z1), z1),
            chord_fraction * w.chord(z0),
            chord_fraction * w.chord(z1),
            profile,
            drive,
            range,
        )
    })
}

/// Generates the complete right wing as one mechanism definition.
pub fn widebody_wing(p: &WidebodyWingParams) -> Result<MechanismDefinition, Error> {
    let w = Planform(p);
    let mut parts = vec![wing_structure(p, &w)];

    // ── Leading edge ──────────────────────────────────────────────────────────
    // Krueger flap inboard of the engine: stowed in the lower surface, rotates down and forward.
    let krueger_profile = vec![[0.0, 0.0], [0.13, -0.002], [0.13, -0.012], [0.0, -0.012]];
    let rotary = Drive::Rotary { fittings: vec![], tracks: None };
    let krueger = place_surface(
        &w,
        4.2,
        8.2,
        0.1,
        &|z| w.surface(0.1, z, false),
        1.0,
        "Krueger",
        krueger_profile,
        rotary,
        [0.0, 115.0 * DEG],
        true,
        "Leading edge",
        SLAT,
    )?;
    parts.push(prefix_definition(&krueger, "krueger_"));

    // Six slats outboard of the engine on circular tracks: rotation about the track centre.
    let slat_stations: Vec<f64> = (0..7).map(|i| 11.0 + i as f64 * (p.tip - 0.5 - 11.0) / 6.0).collect();
    let centre: Point2 = [0.28, -0.3];
    let slat_profile: Vec<Point2> = [[0.0, 0.0], [0.015, -0.03], [0.04, -0.035], [0.14, 0.05], [0.14, 0.066], [0.03, 0.045]]
        .iter()
        .map(|[x, y]| [x - centre[0], y - centre[1]])
        .collect();
    for i in 0..6 {
        let (z0, z1) = (slat_stations[i] + 0.05, slat_stations[i + 1] - 0.05);
        let drive = Drive::Rotary {
            fittings: vec![[0.2 - centre[0], -centre[1]]],
            tracks: Some(Tracks { from: [0.12 - centre[0], 0.02 - centre[1]], arc: 30.0 * DEG, stations: vec![0.2, 0.8] }),
        };
        let slat = hinged_surface(&HingedSurfaceParams {
            name: format!("Slat {}", i + 1),
            actuator_group: Some("Leading edge".into()),
            color: SLAT.into(),
            ..HingedSurfaceParams::new(
                w.at(centre[0], centre[1] * w.chord(z0), z0),
                w.at(centre[0], centre[1] * w.chord(z1), z1),
                w.chord(z0),
                w.chord(z1),
                slat_profile.clone(),
                drive,
                [0.0, 24.0 * DEG],
            )
        })?;
        parts.push(prefix_definition(&slat, &format!("slat{}_", i + 1)));
    }

    // ── Trailing edge ─────────────────────────────────────────────────────────
    parts.push(prefix_definition(&place_flap(&w, 3.4, p.kink - 0.1, 0.27, "Inboard flap")?, "ibflap_"));
    parts.push(prefix_definition(&place_flap(&w, 12.6, 21.0, 0.27, "Outboard flap")?, "obflap_"));

    let control_profile = vec![[-0.06, 0.0], [0.02, -0.05], [0.95, -0.01], [1.0, 0.0], [0.95, 0.012], [0.02, 0.05]];
    let horn = Drive::Linear { mount: [-0.75, 0.0], lug: [0.05, -0.16], station: 0.5 };
    let mid_height = |z: f64| (w.surface(0.75, z, true) + w.surface(0.75, z, false)) / 2.0;
    let flaperon = place_surface(
        &w,
        p.kink + 0.1,
        12.5,
        0.75,
        &mid_height,
        0.25,
        "Flaperon",
        control_profile.clone(),
        horn.clone(),
        [-10.0 * DEG, 30.0 * DEG],
        true,
        "Flaperon",
        AILERON,
    )?;
    parts.push(prefix_definition(&flaperon, "flaperon_"));
    let aileron = place_surface(
        &w,
        21.2,
        27.6,
        0.75,
        &mid_height,
        0.25,
        "Aileron",
        control_profile,
        horn,
        [-25.0 * DEG, 25.0 * DEG],
        true,
        "Aileron",
        AILERON,
    )?;
    parts.push(prefix_definition(&aileron, "aileron_"));

    // ── Spoilers: hinged on the upper surface ahead of the flaps ──────────────
    let spoiler_spans = [[3.6, 6.3], [6.4, 9.1], [12.8, 14.4], [14.5, 16.1], [16.2, 17.8], [17.9, 19.5], [19.6, 21.0]];
    for (i, [z0, z1]) in spoiler_spans.iter().enumerate() {
        let spoiler = place_surface(
            &w,
            *z0,
            *z1,
            0.66,
            &|z| w.surface(0.66, z, true),
            0.17,
            &format!("Spoiler {}", i + 1),
            vec![[0.0, 0.0], [0.04, -0.06], [1.0, -0.035], [1.0, -0.01]],
            Drive::Linear { mount: [-0.3, -0.5], lug: [0.12, -0.08], station: 0.5 },
            [0.0, 60.0 * DEG],
            false,
            "Spoilers",
            SPOILER,
        )?;
        parts.push(prefix_definition(&spoiler, &format!("spoiler{}_", i + 1)));
    }

    merge_definitions(&p.name, &p.description, &parts)
}
