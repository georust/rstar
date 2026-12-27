use crate::point::{max_inline, min_inline, Point, PointExt, RTreeNum};
use crate::{Envelope, RTreeObject};
use num_traits::{Bounded, One, Zero};

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

/// An n-dimensional axis aligned bounding box (AABB).
///
/// An object's AABB is the smallest box totally encompassing an object
/// while being aligned to the current coordinate system.
/// Although these structures are commonly called bounding _boxes_, they exist in any
/// dimension.
///
/// Note that AABBs cannot be inserted into r-trees. Use the
/// [Rectangle](crate::primitives::Rectangle) struct for this purpose.
///
/// # Type arguments
/// `P`: The struct is generic over which point type is used. Using an n-dimensional point
/// type will result in an n-dimensional bounding box.
#[derive(Clone, Debug, Copy, PartialEq, Eq, Ord, PartialOrd, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct AABB<P> {
    lower: P,
    upper: P,
}

impl<P> AABB<P>
where
    P: Clone,
{
    /// Returns the AABB encompassing a single point.
    #[inline]
    pub fn from_point(p: P) -> Self {
        AABB {
            lower: p.clone(),
            upper: p,
        }
    }

    /// Returns the AABB's lower corner.
    ///
    /// This is the point contained within the AABB with the smallest coordinate value in each
    /// dimension.
    #[inline]
    pub fn lower(&self) -> P {
        self.lower.clone()
    }

    /// Returns the AABB's upper corner.
    ///
    /// This is the point contained within the AABB with the largest coordinate value in each
    /// dimension.
    #[inline]
    pub fn upper(&self) -> P {
        self.upper.clone()
    }
}

impl<P> AABB<P>
where
    P: Point,
{
    /// Creates a new AABB encompassing two points.
    #[inline]
    pub fn from_corners(p1: P, p2: P) -> Self {
        Self {
            lower: p1.min_point(&p2),
            upper: p1.max_point(&p2),
        }
    }

    /// Returns the AABB from already known lower/upper bounds.
    #[inline]
    pub fn from_bounds(lower: P, upper: P) -> Self {
        debug_assert_eq!(lower.min_point(&upper), lower);
        debug_assert_eq!(lower.max_point(&upper), upper);
        Self { lower, upper }
    }

    /// Creates a new AABB from a center and a distance.
    ///
    /// Creates the smallest AABB which includes all points within `distance` of `center`.
    #[inline]
    pub fn from_center(center: P, distance: P::Scalar) -> Self {
        let distance = P::from_value(distance);

        let p1 = center.add(&distance);
        let p2 = center.sub(&distance);

        Self::from_corners(p1, p2)
    }

    /// Creates a new AABB encompassing a collection of points.
    pub fn from_points<'a, I>(i: I) -> Self
    where
        I: IntoIterator<Item = &'a P> + 'a,
        P: 'a,
    {
        i.into_iter().fold(
            Self {
                lower: P::from_value(P::Scalar::max_value()),
                upper: P::from_value(P::Scalar::min_value()),
            },
            |aabb, p| Self {
                lower: aabb.lower.min_point(p),
                upper: aabb.upper.max_point(p),
            },
        )
    }

    /// Returns the point within this AABB closest to a given point.
    ///
    /// If `point` is contained within the AABB, `point` will be returned.
    #[inline]
    pub fn min_point(&self, point: &P) -> P {
        self.upper.min_point(&self.lower.max_point(point))
    }

    /// Returns the squared distance to the AABB's [min_point](AABB::min_point)
    #[inline]
    pub fn distance_2(&self, point: &P) -> P::Scalar {
        (0..P::DIMENSIONS).fold(P::Scalar::zero(), |acc, i| {
            let p = point.nth(i);
            let d = min_inline(self.upper.nth(i), max_inline(self.lower.nth(i), p)) - p;
            d * d + acc
        })
    }
}

impl<P> Envelope for AABB<P>
where
    P: Point,
{
    type Point = P;

    #[inline]
    fn new_empty() -> Self {
        let max = P::Scalar::max_value();
        let min = P::Scalar::min_value();
        Self {
            lower: P::from_value(max),
            upper: P::from_value(min),
        }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.lower.nth(0).ord() > self.upper.nth(0).ord()
    }

    #[inline]
    fn contains_point(&self, point: &P) -> bool {
        self.lower
            .all_component_wise(point, |x, y| x.ord() <= y.ord())
            && self
                .upper
                .all_component_wise(point, |x, y| x.ord() >= y.ord())
    }

    #[inline]
    fn contains_envelope(&self, other: &Self) -> bool {
        self.lower
            .all_component_wise(&other.lower, |l, r| l.ord() <= r.ord())
            && self
                .upper
                .all_component_wise(&other.upper, |l, r| l.ord() >= r.ord())
    }

    #[inline]
    fn merge(&mut self, other: &Self) {
        self.lower = self.lower.min_point(&other.lower);
        self.upper = self.upper.max_point(&other.upper);
    }

    #[inline]
    fn merged(&self, other: &Self) -> Self {
        AABB {
            lower: self.lower.min_point(&other.lower),
            upper: self.upper.max_point(&other.upper),
        }
    }

    #[inline]
    fn intersects(&self, other: &Self) -> bool {
        self.lower
            .all_component_wise(&other.upper, |l, r| l.ord() <= r.ord())
            && self
                .upper
                .all_component_wise(&other.lower, |l, r| l.ord() >= r.ord())
    }

    #[inline]
    fn area(&self) -> P::Scalar {
        let zero = P::Scalar::zero();
        let one = P::Scalar::one();
        let diag = self.upper.sub(&self.lower);
        diag.fold(one, |acc, cur| max_inline(cur, zero) * acc)
    }

    #[inline]
    fn distance_2(&self, point: &P) -> P::Scalar {
        self.distance_2(point)
    }

    fn min_max_dist_2(&self, point: &P) -> <P as Point>::Scalar {
        // diff, min, index
        let mut max_diff: (P::Scalar, P::Scalar, usize) = (Zero::zero(), Zero::zero(), 0);
        let mut result = P::new();

        for i in 0..P::DIMENSIONS {
            let mut min = self.lower.nth(i) - point.nth(i);
            let mut max = self.upper.nth(i) - point.nth(i);
            max = max * max;
            min = min * min;
            if max.ord() < min.ord() {
                core::mem::swap(&mut min, &mut max);
            }

            let diff = max - min;
            *result.nth_mut(i) = max;

            if diff.ord() >= max_diff.0.ord() {
                max_diff = (diff, min, i);
            }
        }

        *result.nth_mut(max_diff.2) = max_diff.1;
        result.fold(Zero::zero(), |acc, curr| acc + curr)
    }

    #[inline]
    fn center(&self) -> Self::Point {
        let one = <Self::Point as Point>::Scalar::one();
        let two = one + one;
        self.lower.component_wise(&self.upper, |x, y| (x + y) / two)
    }

    #[inline]
    fn intersection_area(&self, other: &Self) -> <Self::Point as Point>::Scalar {
        AABB {
            lower: self.lower.max_point(&other.lower),
            upper: self.upper.min_point(&other.upper),
        }
        .area()
    }

    #[inline]
    fn perimeter_value(&self) -> P::Scalar {
        let diag = self.upper.sub(&self.lower);
        let zero = P::Scalar::zero();
        max_inline(diag.fold(zero, |acc, value| acc + value), zero)
    }

    #[inline]
    fn sort_envelopes<T: RTreeObject<Envelope = Self>>(axis: usize, envelopes: &mut [T]) {
        envelopes.sort_unstable_by(|l, r| {
            l.envelope()
                .lower
                .nth(axis)
                .ord()
                .cmp(&r.envelope().lower.nth(axis).ord())
        });
    }

    #[inline]
    fn partition_envelopes<T: RTreeObject<Envelope = Self>>(
        axis: usize,
        envelopes: &mut [T],
        selection_size: usize,
    ) {
        envelopes.select_nth_unstable_by(selection_size, |l, r| {
            l.envelope()
                .lower
                .nth(axis)
                .ord()
                .cmp(&r.envelope().lower.nth(axis).ord())
        });
    }
}

#[cfg(test)]
mod test {
    use super::AABB;
    use crate::envelope::Envelope;
    use crate::object::PointDistance;
    use crate::RTree;

    #[test]
    fn empty_rect() {
        let empty = AABB::<[f32; 2]>::new_empty();

        let other = AABB::from_corners([1.0, 1.0], [1.0, 1.0]);
        let subject = empty.merged(&other);
        assert_eq!(other, subject);

        let other = AABB::from_corners([0.0, 0.0], [0.0, 0.0]);
        let subject = empty.merged(&other);
        assert_eq!(other, subject);

        let other = AABB::from_corners([0.5, 0.5], [0.5, 0.5]);
        let subject = empty.merged(&other);
        assert_eq!(other, subject);

        let other = AABB::from_corners([-0.5, -0.5], [-0.5, -0.5]);
        let subject = empty.merged(&other);
        assert_eq!(other, subject);
    }

    /// Test that min_max_dist_2 is identical to distance_2 for the equivalent
    /// min max corner of the AABB. This is necessary to prevent optimizations
    /// from inadvertently changing floating point order of operations.
    #[test]
    fn test_min_max_dist_2_issue_40_regression() {
        let a = [0.7018702292340033, 0.2121617955083932, 0.8120562975177115];
        let b = [0.7297749764202988, 0.23020869735094462, 0.8194675310336391];
        let aabb = AABB::from_corners(a, b);
        let p = [0.6950876013070484, 0.220750082121574, 0.8186032137709887];
        let corner = [a[0], b[1], a[2]];
        assert_eq!(aabb.min_max_dist_2(&p), corner.distance_2(&p));
    }

    #[test]
    fn test_from_points_issue_170_regression() {
        let aabb = AABB::from_points(&[(3., 3., 3.), (4., 4., 4.)]);
        assert_eq!(aabb, AABB::from_corners((3., 3., 3.), (4., 4., 4.)));
    }

    #[test]
    fn test_is_empty() {
        let empty = AABB::<[f32; 2]>::new_empty();
        assert!(empty.is_empty());

        let not_empty = AABB::from_corners([1.0, 1.0], [1.0, 1.0]);
        assert!(!not_empty.is_empty());
    }

    #[test]
    fn rtree_operations_with_nan_do_not_panic() {
        let mut points: Vec<_> = (0..64).map(|value| [value as f64, value as f64]).collect();
        points[16][0] = f64::NAN;

        let tree = RTree::bulk_load(points.clone());
        assert_eq!(tree.size(), points.len());
        assert_eq!(
            tree.nearest_neighbor_iter([f64::NAN, 0.0]).count(),
            points.len()
        );

        let mut tree = RTree::new();
        for point in &points {
            tree.insert(*point);
        }

        assert_eq!(tree.size(), points.len());
        assert_eq!(
            tree.nearest_neighbor_iter([f64::NAN, 0.0]).count(),
            points.len()
        );
    }

    #[test]
    fn tree_with_nan_is_still_queryable() {
        let before_the_nan = [10.0, 0.0];
        let after_the_nan = [20.0, 0.0];

        let mut tree = RTree::new();
        tree.insert(before_the_nan);
        tree.insert([f64::NAN, 0.0]);
        tree.insert(after_the_nan);

        assert_eq!(tree.size(), 3);
        assert_eq!(tree.iter().count(), 3);

        assert_eq!(tree.locate_at_point(before_the_nan), Some(&before_the_nan));
        assert_eq!(tree.locate_at_point(after_the_nan), Some(&after_the_nan));

        assert!(tree.contains(&before_the_nan));
        assert!(tree.contains(&after_the_nan));

        assert_eq!(tree.remove(&before_the_nan), Some(before_the_nan));
        assert_eq!(tree.remove(&after_the_nan), Some(after_the_nan));
    }

    /// `-0.0` and `0.0` are the same point as far as `==` is concerned, so a query for
    /// one must find data inserted under the other.
    ///
    /// This is why the scalar ordering is `OrderedFloat` rather than `f64::total_cmp`:
    /// which would rank `-0.0` strictly below `0.0`.
    #[test]
    fn signed_zeroes_are_interchangeable_in_queries() {
        let envelope = AABB::from_corners([0.0f64, 0.0], [1.0, 1.0]);
        assert!(envelope.contains_point(&[-0.0f64, -0.0]));

        let mut tree = RTree::new();
        tree.insert([0.0f64, 0.0]);
        assert_eq!(tree.locate_at_point([-0.0f64, -0.0]), Some(&[0.0, 0.0]));

        let mut tree = RTree::new();
        tree.insert([-0.0f64, -0.0]);
        assert_eq!(tree.locate_at_point([0.0f64, 0.0]), Some(&[-0.0, -0.0]));
    }

    #[test]
    fn not_nan_coordinates_are_supported() {
        use ordered_float::NotNan;

        let point = |x: f64, y: f64| [NotNan::new(x).unwrap(), NotNan::new(y).unwrap()];

        let mut tree = RTree::new();
        for value in 0..32 {
            tree.insert(point(value as f64, (value * 2) as f64));
        }

        assert_eq!(tree.size(), 32);
        assert_eq!(
            tree.locate_at_point(point(10.0, 20.0)),
            Some(&point(10.0, 20.0))
        );
        assert_eq!(
            tree.nearest_neighbor(point(10.4, 20.0)),
            Some(&point(10.0, 20.0))
        );
        assert_eq!(tree.locate_at_point(point(0.5, 0.5)), None);
    }

    fn reference_distance_2<P: crate::Point>(aabb: &AABB<P>, point: &P) -> P::Scalar {
        use crate::point::PointExt;
        use num_traits::Zero;

        if aabb.contains_point(point) {
            Zero::zero()
        } else {
            aabb.min_point(point).sub(point).length_2()
        }
    }

    #[test]
    fn test_distance_2_parity_edge_cases() {
        use ordered_float::NotNan;

        // 2D f64: interior, boundary, corners, negative coordinates, signed zeroes, degenerate
        let boxes_2d = [
            AABB::from_corners([0.0f64, 0.0], [1.0, 1.0]),
            AABB::from_corners([-10.5, -20.25], [-2.5, -1.75]),
            AABB::from_corners([-1.0, -1.0], [-0.0, -0.0]),
            AABB::from_point([3.5, -4.5]),
            AABB::from_corners([2.0, -5.0], [2.0, 5.0]),
            AABB::from_corners([-3.0, 4.0], [7.0, 4.0]),
        ];
        let probes_2d = [
            [0.0f64, 0.0],
            [-0.0, -0.0],
            [-0.0, 0.0],
            [0.5, 0.5],
            [1.0, 1.0],
            [-0.5, 0.5],
            [1.5, 0.5],
            [0.5, -0.5],
            [0.5, 1.5],
            [-1.5, -2.5],
            [2.5, 3.5],
            [-6.0, -10.0],
            [-10.5, -1.75],
            [-15.0, -25.0],
            [3.5, -4.5],
            [2.0, 0.0],
            [2.0, 8.0],
            [0.0, 4.0],
        ];
        for aabb in &boxes_2d {
            for p in &probes_2d {
                let got = aabb.distance_2(p);
                let expected = reference_distance_2(aabb, p);
                assert_eq!(
                    got.to_bits(),
                    expected.to_bits(),
                    "2D f64 mismatch for box={aabb:?}, p={p:?}: got={got:?}, expected={expected:?}"
                );
            }
        }

        // NaN query point against finite box stays NaN
        let unit = AABB::from_corners([0.0f64, 0.0], [1.0, 1.0]);
        assert!(unit.distance_2(&[f64::NAN, 0.5]).is_nan());
        assert!(unit.distance_2(&[0.5, f64::NAN]).is_nan());

        // 3D f32: interior, boundary, negative, degenerate
        let boxes_3d = [
            AABB::from_corners([-2.0f32, -3.0, -4.0], [5.0, 6.0, 7.0]),
            AABB::from_point([-1.25f32, 0.0, 2.5]),
            AABB::from_corners([0.0f32, 1.0, 2.0], [0.0, 1.0, 5.0]),
        ];
        let probes_3d = [
            [0.0f32, 0.0, 0.0],
            [-0.0, -0.0, -0.0],
            [-2.0, -3.0, -4.0],
            [5.0, 6.0, 7.0],
            [-5.0, 0.0, 10.0],
            [-1.25, 0.0, 2.5],
            [0.0, 1.0, 3.5],
            [1.0, 2.0, -1.0],
        ];
        for aabb in &boxes_3d {
            for p in &probes_3d {
                let got = aabb.distance_2(p);
                let expected = reference_distance_2(aabb, p);
                assert_eq!(
                    got.to_bits(),
                    expected.to_bits(),
                    "3D f32 mismatch for box={aabb:?}, p={p:?}"
                );
            }
        }

        // Integer coordinates including interior, boundary, negative, and degenerate boxes
        let int_boxes = [
            AABB::from_corners([-10i32, -20], [10, 20]),
            AABB::from_point([7i32, -3]),
            AABB::from_corners([5i32, -5], [5, 5]),
        ];
        let int_probes = [
            [0i32, 0],
            [-10, -20],
            [10, 20],
            [-15, 0],
            [15, 25],
            [7, -3],
            [5, 0],
            [5, 10],
        ];
        for aabb in &int_boxes {
            for p in &int_probes {
                assert_eq!(aabb.distance_2(p), reference_distance_2(aabb, p));
            }
        }

        // Randomized parity sweep across f64, f32, NotNan<f64>
        let pts = crate::test_utilities::create_random_points(400, crate::test_utilities::SEED_1);
        let queries =
            crate::test_utilities::create_random_points(100, crate::test_utilities::SEED_2);
        for pair in pts.as_chunks::<2>().0 {
            let aabb = AABB::from_corners(pair[0], pair[1]);
            let aabb_f32 = AABB::from_corners(
                [pair[0][0] as f32, pair[0][1] as f32],
                [pair[1][0] as f32, pair[1][1] as f32],
            );
            let aabb_nn = AABB::from_corners(
                [
                    NotNan::new(pair[0][0]).unwrap(),
                    NotNan::new(pair[0][1]).unwrap(),
                ],
                [
                    NotNan::new(pair[1][0]).unwrap(),
                    NotNan::new(pair[1][1]).unwrap(),
                ],
            );
            for &q in &queries {
                assert_eq!(
                    aabb.distance_2(&q).to_bits(),
                    reference_distance_2(&aabb, &q).to_bits()
                );
                let q32 = [q[0] as f32, q[1] as f32];
                assert_eq!(
                    aabb_f32.distance_2(&q32).to_bits(),
                    reference_distance_2(&aabb_f32, &q32).to_bits()
                );
                let qnn = [NotNan::new(q[0]).unwrap(), NotNan::new(q[1]).unwrap()];
                assert_eq!(
                    aabb_nn.distance_2(&qnn),
                    reference_distance_2(&aabb_nn, &qnn)
                );
            }
        }
    }

    // document some known panic cases with NotNan
    mod known_panics {
        use super::*;

        #[test]
        #[should_panic(expected = "resulted in NaN")]
        fn infinite_not_nan_coordinates_panic() {
            use ordered_float::NotNan;

            let point = |x: f64, y: f64| [NotNan::new(x).unwrap(), NotNan::new(y).unwrap()];
            let infinite = point(f64::INFINITY, 0.0);

            let mut tree = RTree::new();
            tree.insert(infinite);
            tree.insert(point(0.0, 0.0));

            // This line panics. Measuring the distance from the query point to the point at infinity computes
            // `inf - inf`, which is `NaN`.
            tree.nearest_neighbor(infinite);
        }

        /// `area` multiplies the envelope's
        /// extents together, once per dimension, so in 3-D any extent beyond the cube root of
        /// `f32::MAX` (7e12) gives `inf`. `choose_subtree` subtracts two such areas, and `inf - inf`
        /// is `NaN` -- though every coordinate below is finite and well inside `f32::MAX` (3.4e38).
        #[test]
        #[should_panic(expected = "resulted in NaN")]
        fn overflowing_not_nan_coordinates_panic() {
            use ordered_float::NotNan;

            let point = |i: u32| {
                let v = 1e13 * i as f32;
                [
                    NotNan::new(v).unwrap(),
                    NotNan::new(-v).unwrap(),
                    NotNan::new(v / 2.0).unwrap(),
                ]
            };

            let mut tree = RTree::new();
            for i in 0..8 {
                tree.insert(point(i));
            }
        }

        /// The likelier failure in practice needs no extreme magnitudes at all: `nearest_point`
        /// divides by the line's squared length, so a segment whose endpoints coincide -- a polyline
        /// with a duplicated vertex -- divides `0.0 / 0.0` while answering a query.
        #[test]
        #[should_panic(expected = "resulted in NaN")]
        fn degenerate_not_nan_line_panics() {
            use crate::primitives::Line;
            use ordered_float::NotNan;

            let n = |v: f64| NotNan::new(v).unwrap();

            let mut tree = RTree::new();
            tree.insert(Line::new([n(0.0), n(0.0)], [n(1.0), n(1.0)]));
            tree.insert(Line::new([n(2.0), n(2.0)], [n(2.0), n(2.0)]));

            tree.nearest_neighbor([n(2.0), n(3.0)]);
        }
    }
}
