use crate::node::{envelope_for_children, ParentNode, RTreeNode};
use crate::object::RTreeObject;
use crate::params::{InsertionStrategy, RTreeParams};
use crate::point::{Point, PointExt, RTreeNum};
use crate::rtree::RTree;
use crate::{envelope::Envelope, object::Distance};

#[cfg(not(test))]
use alloc::vec::Vec;
use num_traits::{Bounded, Zero};
use smallvec::SmallVec;

/// Panic message when insertion finds a leaf but expects a parent node.
const BUG_OR_BROKEN_INVARIANTS: &str =
    "This is a bug in rstar, or the invariants of the tree were broken.";

/// Inserts points according to the r-star heuristic.
///
/// The r*-heuristic focusses on good insertion quality at the costs of
/// insertion performance. This strategy is best for use cases with few
/// insertions and many nearest neighbor queries.
///
/// `RStarInsertionStrategy` is used as the default insertion strategy.
/// See [InsertionStrategy] for more information on insertion strategies.
pub enum RStarInsertionStrategy {}

enum InsertionResult<T>
where
    T: RTreeObject,
{
    Split(RTreeNode<T>),
    Reinsert(Vec<RTreeNode<T>>, usize),
    Complete,
}

impl InsertionStrategy for RStarInsertionStrategy {
    fn insert<T, Params>(tree: &mut RTree<T, Params>, t: T)
    where
        Params: RTreeParams,
        T: RTreeObject,
    {
        use InsertionAction::*;

        enum InsertionAction<T: RTreeObject> {
            PerformSplit(RTreeNode<T>),
            PerformReinsert(RTreeNode<T>),
        }

        let first = recursive_insert::<_, Params>(tree.root_mut(), RTreeNode::Leaf(t), 0);
        let mut target_height = 0;
        let mut insertion_stack = Vec::new();
        match first {
            InsertionResult::Split(node) => insertion_stack.push(PerformSplit(node)),
            InsertionResult::Reinsert(nodes_to_reinsert, real_target_height) => {
                insertion_stack.extend(nodes_to_reinsert.into_iter().map(PerformReinsert));
                target_height = real_target_height;
            }
            InsertionResult::Complete => {}
        };

        while let Some(next) = insertion_stack.pop() {
            match next {
                PerformSplit(node) => {
                    // The root node was split, create a new root and increase height
                    let new_root = ParentNode::new_root::<Params>();
                    let old_root = ::core::mem::replace(tree.root_mut(), new_root);
                    let new_envelope = old_root.envelope.merged(&node.envelope());
                    let root = tree.root_mut();
                    root.envelope = new_envelope;
                    root.children.push(RTreeNode::Parent(old_root));
                    root.children.push(node);
                    target_height += 1;
                }
                PerformReinsert(node_to_reinsert) => {
                    let root = tree.root_mut();
                    match forced_insertion::<T, Params>(root, node_to_reinsert, target_height) {
                        InsertionResult::Split(node) => insertion_stack.push(PerformSplit(node)),
                        InsertionResult::Reinsert(_, _) => {
                            panic!("Unexpected reinsert. This is a bug in rstar.")
                        }
                        InsertionResult::Complete => {}
                    }
                }
            }
        }
    }
}

fn forced_insertion<T, Params>(
    node: &mut ParentNode<T>,
    t: RTreeNode<T>,
    target_height: usize,
) -> InsertionResult<T>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    node.envelope.merge(&t.envelope());
    let expand_index = choose_subtree(node, &t);

    if target_height == 0 || node.children.len() < expand_index {
        // Force insertion into this node
        node.children.push(t);
        return resolve_overflow_without_reinsertion::<_, Params>(node);
    }

    if let RTreeNode::Parent(ref mut follow) = node.children[expand_index] {
        match forced_insertion::<_, Params>(follow, t, target_height - 1) {
            InsertionResult::Split(child) => {
                // The node's envelope already covers the split off child
                node.children.push(child);
                resolve_overflow_without_reinsertion::<_, Params>(node)
            }
            other => other,
        }
    } else {
        panic!("{BUG_OR_BROKEN_INVARIANTS}")
    }
}

fn recursive_insert<T, Params>(
    node: &mut ParentNode<T>,
    t: RTreeNode<T>,
    current_height: usize,
) -> InsertionResult<T>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    node.envelope.merge(&t.envelope());
    let expand_index = choose_subtree(node, &t);

    if node.children.len() < expand_index {
        // Force insertion into this node
        node.children.push(t);
        return resolve_overflow::<_, Params>(node, current_height);
    }

    let expand = if let RTreeNode::Parent(ref mut follow) = node.children[expand_index] {
        recursive_insert::<_, Params>(follow, t, current_height + 1)
    } else {
        panic!("{BUG_OR_BROKEN_INVARIANTS}")
    };

    match expand {
        InsertionResult::Split(child) => {
            // The node's envelope already covers the split off child
            node.children.push(child);
            resolve_overflow::<_, Params>(node, current_height)
        }
        InsertionResult::Reinsert(a, b) => {
            node.envelope = envelope_for_children(&node.children);
            InsertionResult::Reinsert(a, b)
        }
        InsertionResult::Complete => InsertionResult::Complete,
    }
}

fn choose_subtree<T>(node: &ParentNode<T>, to_insert: &RTreeNode<T>) -> usize
where
    T: RTreeObject,
{
    let all_leaves = match node.children.first() {
        Some(RTreeNode::Parent(ref data)) => data.children.first().is_none_or(RTreeNode::is_leaf),
        None | Some(RTreeNode::Leaf(_)) => return usize::MAX,
    };

    let zero: Distance<T> = Zero::zero();
    let insertion_envelope = to_insert.envelope();
    let mut inclusion_count = 0;
    let mut min_area = Distance::<T>::max_value();
    let mut min_index = 0;
    for (index, child) in node.children.iter().enumerate() {
        let envelope = child.envelope();
        if envelope.contains_envelope(&insertion_envelope) {
            inclusion_count += 1;
            let area = envelope.area();
            if area.ord() < min_area.ord() {
                min_area = area;
                min_index = index;
            }
        }
    }
    if inclusion_count == 0 {
        // No inclusion found, subtree depends on overlap and area increase
        let mut min = (zero.ord(), zero.ord(), zero.ord());

        for (index1, child1) in node.children.iter().enumerate() {
            let envelope = child1.envelope();
            let mut new_envelope = envelope.clone();
            new_envelope.merge(&insertion_envelope);
            let overlap_increase = if all_leaves {
                // Calculate minimal overlap increase
                let mut overlap = zero;
                let mut new_overlap = zero;
                for (index2, child2) in node.children.iter().enumerate() {
                    if index2 != index1 {
                        let child_envelope = child2.envelope();
                        let temp1 = envelope.intersection_area(&child_envelope);
                        overlap = overlap + temp1;
                        let temp2 = new_envelope.intersection_area(&child_envelope);
                        new_overlap = new_overlap + temp2;
                    }
                }
                new_overlap - overlap
            } else {
                // Don't calculate overlap increase if not all children are leaves
                zero
            };
            // Calculate area increase and area
            let area = new_envelope.area();
            let area_increase = area - envelope.area();
            let new_min = (overlap_increase.ord(), area_increase.ord(), area.ord());
            if new_min < min || index1 == 0 {
                min = new_min;
                min_index = index1;
            }
        }
    }
    min_index
}

// Never returns a request for reinsertion
fn resolve_overflow_without_reinsertion<T, Params>(node: &mut ParentNode<T>) -> InsertionResult<T>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    if node.children.len() > Params::MAX_SIZE {
        let off_split = split::<_, Params>(node);
        InsertionResult::Split(off_split)
    } else {
        InsertionResult::Complete
    }
}

fn resolve_overflow<T, Params>(node: &mut ParentNode<T>, current_depth: usize) -> InsertionResult<T>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    if Params::REINSERTION_COUNT == 0 {
        resolve_overflow_without_reinsertion::<_, Params>(node)
    } else if node.children.len() > Params::MAX_SIZE {
        let nodes_for_reinsertion = get_nodes_for_reinsertion::<_, Params>(node);
        InsertionResult::Reinsert(nodes_for_reinsertion, current_depth)
    } else {
        InsertionResult::Complete
    }
}

const INLINE_SPLIT_ENVELOPES: usize = 16;

fn build_suffix_envelopes<T>(
    children: &[RTreeNode<T>],
    min_size: usize,
    suffix_envelopes: &mut SmallVec<[T::Envelope; INLINE_SPLIT_ENVELOPES]>,
) where
    T: RTreeObject,
{
    let until = children.len() - min_size + 1;
    suffix_envelopes.clear();

    let mut second_envelope = T::Envelope::new_empty();
    for child in children[until..].iter().rev() {
        second_envelope.merge(&child.envelope());
    }
    for child in children[min_size..until].iter().rev() {
        second_envelope.merge(&child.envelope());
        suffix_envelopes.push(second_envelope.clone());
    }
}

fn split<T, Params>(node: &mut ParentNode<T>) -> RTreeNode<T>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    let min_size = Params::MIN_SIZE;
    let until = node.children.len() - min_size + 1;
    let mut suffix_envelopes = SmallVec::with_capacity(until - min_size);
    let axis = get_split_axis::<_, Params>(node, &mut suffix_envelopes);
    debug_assert!(node.children.len() >= 2);
    // `get_split_axis` leaves `node.children` and `suffix_envelopes` ordered along the last axis.
    if axis + 1 != <T::Envelope as Envelope>::Point::DIMENSIONS {
        T::Envelope::sort_envelopes(axis, &mut node.children);
        build_suffix_envelopes(&node.children, min_size, &mut suffix_envelopes);
    }

    let mut first_envelope = T::Envelope::new_empty();
    for child in &node.children[..min_size] {
        first_envelope.merge(&child.envelope());
    }

    let mut suffix_iter = suffix_envelopes.into_iter().rev();
    let second_envelope = suffix_iter
        .next()
        .expect("split requires at least 2 * MIN_SIZE children");
    let mut best = (
        first_envelope.intersection_area(&second_envelope).ord(),
        (first_envelope.area() + second_envelope.area()).ord(),
    );
    let mut best_index = min_size;
    let mut best_first_envelope = first_envelope.clone();
    let mut best_second_envelope = second_envelope;

    for (offset, (child, second_envelope)) in node.children[min_size..]
        .iter()
        .zip(suffix_iter)
        .enumerate()
    {
        first_envelope.merge(&child.envelope());

        let overlap_value = first_envelope.intersection_area(&second_envelope);
        let area_value = first_envelope.area() + second_envelope.area();
        let new_best = (overlap_value.ord(), area_value.ord());
        if new_best < best {
            best = new_best;
            best_index = min_size + offset + 1;
            best_first_envelope = first_envelope.clone();
            best_second_envelope = second_envelope;
        }
    }
    let off_split = node.children.split_off(best_index);
    node.envelope = best_first_envelope;
    RTreeNode::Parent(ParentNode {
        envelope: best_second_envelope,
        children: off_split,
    })
}

fn get_split_axis<T, Params>(
    node: &mut ParentNode<T>,
    suffix_envelopes: &mut SmallVec<[T::Envelope; INLINE_SPLIT_ENVELOPES]>,
) -> usize
where
    T: RTreeObject,
    Params: RTreeParams,
{
    let mut best_goodness = Distance::<T>::max_value().ord();
    let mut best_axis = 0;
    let min_size = Params::MIN_SIZE;
    for axis in 0..<T::Envelope as Envelope>::Point::DIMENSIONS {
        // Sort children along the current axis
        T::Envelope::sort_envelopes(axis, &mut node.children);
        build_suffix_envelopes(&node.children, min_size, suffix_envelopes);

        let mut first_envelope = T::Envelope::new_empty();
        for child in &node.children[..min_size] {
            first_envelope.merge(&child.envelope());
        }
        let mut suffix_iter = suffix_envelopes.iter().rev();
        if let Some(second_envelope) = suffix_iter.next() {
            let perimeter_value =
                first_envelope.perimeter_value() + second_envelope.perimeter_value();
            if best_goodness > perimeter_value.ord() {
                best_axis = axis;
                best_goodness = perimeter_value.ord();
            }
            for (child, second_envelope) in node.children[min_size..].iter().zip(suffix_iter) {
                first_envelope.merge(&child.envelope());

                let perimeter_value =
                    first_envelope.perimeter_value() + second_envelope.perimeter_value();
                if best_goodness > perimeter_value.ord() {
                    best_axis = axis;
                    best_goodness = perimeter_value.ord();
                }
            }
        }
    }
    best_axis
}

fn get_nodes_for_reinsertion<T, Params>(node: &mut ParentNode<T>) -> Vec<RTreeNode<T>>
where
    T: RTreeObject,
    Params: RTreeParams,
{
    let center = node.envelope.center();
    // Sort with increasing order so we can use Vec::split_off
    node.children.sort_unstable_by(|l, r| {
        let l_center = l.envelope().center();
        let r_center = r.envelope().center();
        l_center
            .sub(&center)
            .length_2()
            .ord()
            .cmp(&r_center.sub(&center).length_2().ord())
    });
    let num_children = node.children.len();
    let result = node
        .children
        .split_off(num_children - Params::REINSERTION_COUNT);
    node.envelope = envelope_for_children(&node.children);
    result
}

#[cfg(test)]
mod test {
    use super::{get_split_axis, split, RStarInsertionStrategy};
    use crate::node::envelope_for_children;
    use crate::object::Distance;
    use crate::point::{Point, RTreeNum};
    use crate::primitives::Rectangle;
    use crate::{
        DefaultParams, Envelope, ParentNode, RTree, RTreeNode, RTreeObject, RTreeParams, AABB,
    };
    use num_traits::{Bounded, Zero};
    use smallvec::SmallVec;

    /// An envelope that also counts the elements below it, which is only right if every
    /// element is merged into the envelope of each of its ancestors exactly once.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Counted {
        aabb: AABB<[i32; 2]>,
        count: usize,
    }

    impl Envelope for Counted {
        type Point = [i32; 2];

        fn new_empty() -> Self {
            Counted {
                aabb: AABB::new_empty(),
                count: 0,
            }
        }
        fn merge(&mut self, other: &Self) {
            self.aabb.merge(&other.aabb);
            self.count += other.count;
        }
        fn merged(&self, other: &Self) -> Self {
            let mut merged = *self;
            merged.merge(other);
            merged
        }
        fn contains_point(&self, point: &[i32; 2]) -> bool {
            self.aabb.contains_point(point)
        }
        fn contains_envelope(&self, other: &Self) -> bool {
            self.aabb.contains_envelope(&other.aabb)
        }
        fn intersects(&self, other: &Self) -> bool {
            self.aabb.intersects(&other.aabb)
        }
        fn intersection_area(&self, other: &Self) -> i32 {
            self.aabb.intersection_area(&other.aabb)
        }
        fn area(&self) -> i32 {
            self.aabb.area()
        }
        fn distance_2(&self, point: &[i32; 2]) -> i32 {
            self.aabb.distance_2(point)
        }
        fn min_max_dist_2(&self, point: &[i32; 2]) -> i32 {
            self.aabb.min_max_dist_2(point)
        }
        fn center(&self) -> [i32; 2] {
            self.aabb.center()
        }
        fn perimeter_value(&self) -> i32 {
            self.aabb.perimeter_value()
        }
        fn sort_envelopes<T: RTreeObject<Envelope = Self>>(axis: usize, envelopes: &mut [T]) {
            envelopes.sort_unstable_by_key(|e| e.envelope().aabb.lower()[axis]);
        }
        fn partition_envelopes<T: RTreeObject<Envelope = Self>>(
            axis: usize,
            envelopes: &mut [T],
            selection_size: usize,
        ) {
            envelopes
                .select_nth_unstable_by_key(selection_size, |e| e.envelope().aabb.lower()[axis]);
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    struct CountedPoint([i32; 2]);

    impl RTreeObject for CountedPoint {
        type Envelope = Counted;

        fn envelope(&self) -> Counted {
            Counted {
                aabb: AABB::from_point(self.0),
                count: 1,
            }
        }
    }

    /// Checks the count of every node against the leaves below it, and returns that number.
    fn check_counts(node: &ParentNode<CountedPoint>) -> usize {
        let leaves = node
            .children()
            .iter()
            .map(|child| match child {
                RTreeNode::Leaf(_) => 1,
                RTreeNode::Parent(parent) => check_counts(parent),
            })
            .sum();
        assert_eq!(node.envelope().count, leaves);
        leaves
    }

    #[test]
    fn test_envelopes_merge_every_element_once() {
        let points: Vec<_> = crate::test_utilities::create_random_integers::<[i32; 2]>(
            2000,
            crate::test_utilities::SEED_1,
        )
        .into_iter()
        // Small coordinates, so that the areas fit into `i32`
        .map(|[x, y]| CountedPoint([x % 1000, y % 1000]))
        .collect();
        let mut tree = RTree::bulk_load(points[..500].to_vec());
        for point in &points[500..] {
            tree.insert(*point);
        }
        assert_eq!(check_counts(tree.root()), 2000);
        for point in &points[..1000] {
            tree.remove(point);
        }
        assert_eq!(check_counts(tree.root()), 1000);
    }

    #[test]
    #[should_panic(expected = "the invariants of the tree were broken")]
    fn test_insert_panics_on_leaves_on_different_levels() {
        let points =
            crate::test_utilities::create_random_points(100, crate::test_utilities::SEED_1);
        let mut tree = RTree::bulk_load(points);

        // Put a leaf next to the parent nodes below the root. Inserting its point descends into it.
        let point = [10.0, 10.0];
        *tree.root_mut().children_mut().last_mut().unwrap() = RTreeNode::Leaf(point);
        tree.insert(point);
    }

    fn reference_get_split_axis<T, Params>(node: &mut ParentNode<T>) -> usize
    where
        T: RTreeObject,
        Params: RTreeParams,
    {
        let mut best_goodness = Distance::<T>::max_value().ord();
        let mut best_axis = 0;
        let min_size = Params::MIN_SIZE;
        let until = node.children.len() - min_size + 1;
        for axis in 0..<T::Envelope as Envelope>::Point::DIMENSIONS {
            T::Envelope::sort_envelopes(axis, &mut node.children);
            let mut first_envelope = T::Envelope::new_empty();
            let mut second_envelope = T::Envelope::new_empty();
            for child in &node.children[..min_size] {
                first_envelope.merge(&child.envelope());
            }
            for child in &node.children[until..] {
                second_envelope.merge(&child.envelope());
            }
            for k in min_size..until {
                let mut first_modified = first_envelope.clone();
                let mut second_modified = second_envelope.clone();
                let (l, r) = node.children.split_at(k);
                for child in l {
                    first_modified.merge(&child.envelope());
                }
                for child in r {
                    second_modified.merge(&child.envelope());
                }

                let perimeter_value =
                    first_modified.perimeter_value() + second_modified.perimeter_value();
                if best_goodness > perimeter_value.ord() {
                    best_axis = axis;
                    best_goodness = perimeter_value.ord();
                }
            }
        }
        best_axis
    }

    fn reference_split<T, Params>(node: &mut ParentNode<T>) -> (usize, RTreeNode<T>)
    where
        T: RTreeObject,
        Params: RTreeParams,
    {
        let axis = reference_get_split_axis::<_, Params>(node);
        let zero = Distance::<T>::zero();
        T::Envelope::sort_envelopes(axis, &mut node.children);
        let mut best = (zero.ord(), zero.ord());
        let min_size = Params::MIN_SIZE;
        let mut best_index = min_size;

        for k in min_size..=node.children.len() - min_size {
            let mut first_envelope = node.children[k - 1].envelope();
            let mut second_envelope = node.children[k].envelope();
            let (l, r) = node.children.split_at(k);
            for child in l {
                first_envelope.merge(&child.envelope());
            }
            for child in r {
                second_envelope.merge(&child.envelope());
            }

            let overlap_value = first_envelope.intersection_area(&second_envelope);
            let area_value = first_envelope.area() + second_envelope.area();
            let new_best = (overlap_value.ord(), area_value.ord());
            if new_best < best || k == min_size {
                best = new_best;
                best_index = k;
            }
        }
        let off_split = node.children.split_off(best_index);
        node.envelope = envelope_for_children(&node.children);
        (axis, RTreeNode::Parent(ParentNode::new_parent(off_split)))
    }

    fn assert_split_parity<T, Params>(children: Vec<RTreeNode<T>>) -> usize
    where
        T: RTreeObject + Clone + PartialEq + core::fmt::Debug,
        Params: RTreeParams,
    {
        let mut ref_node = ParentNode::new_parent(children.clone());
        let mut opt_node = ParentNode::new_parent(children);

        let mut suffix_envelopes = SmallVec::new();
        let mut axis_check_node = opt_node.clone();
        let opt_axis = get_split_axis::<T, Params>(&mut axis_check_node, &mut suffix_envelopes);

        let (ref_axis, ref_right) = reference_split::<T, Params>(&mut ref_node);
        let opt_right = split::<T, Params>(&mut opt_node);

        assert_eq!(opt_axis, ref_axis, "split axis mismatch");
        assert_eq!(
            opt_node.children.len(),
            ref_node.children.len(),
            "split index mismatch"
        );
        assert_eq!(
            opt_node.envelope, ref_node.envelope,
            "left envelope mismatch"
        );

        let (RTreeNode::Parent(ref_right), RTreeNode::Parent(opt_right)) = (ref_right, opt_right)
        else {
            panic!("split must return a parent node");
        };
        assert_eq!(
            opt_right.children.len(),
            ref_right.children.len(),
            "right child count mismatch"
        );
        assert_eq!(
            opt_right.envelope, ref_right.envelope,
            "right envelope mismatch"
        );
        assert_eq!(
            opt_node.envelope,
            envelope_for_children(&opt_node.children),
            "left envelope does not match children"
        );
        assert_eq!(
            opt_right.envelope,
            envelope_for_children(&opt_right.children),
            "right envelope does not match children"
        );
        opt_axis
    }

    struct LargeParams;
    impl RTreeParams for LargeParams {
        const MIN_SIZE: usize = 10;
        const MAX_SIZE: usize = 30;
        const REINSERTION_COUNT: usize = 5;
        type DefaultInsertionStrategy = RStarInsertionStrategy;
    }

    struct WideSplitParams;
    impl RTreeParams for WideSplitParams {
        const MIN_SIZE: usize = 2;
        const MAX_SIZE: usize = 40;
        const REINSERTION_COUNT: usize = 1;
        type DefaultInsertionStrategy = RStarInsertionStrategy;
    }

    struct MinSizeOneParams;
    impl RTreeParams for MinSizeOneParams {
        const MIN_SIZE: usize = 1;
        const MAX_SIZE: usize = 4;
        const REINSERTION_COUNT: usize = 0;
        type DefaultInsertionStrategy = RStarInsertionStrategy;
    }

    struct SingleCandidateParams;
    impl RTreeParams for SingleCandidateParams {
        const MIN_SIZE: usize = 3;
        const MAX_SIZE: usize = 5;
        const REINSERTION_COUNT: usize = 0;
        type DefaultInsertionStrategy = RStarInsertionStrategy;
    }

    #[test]
    fn test_split_and_get_split_axis_parity_2d_and_3d() {
        let points_2d =
            crate::test_utilities::create_random_points(2000, crate::test_utilities::SEED_1);
        let mut seen_axes_2d = [false; 2];

        for chunk in points_2d
            .as_chunks::<{ DefaultParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(60)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            let axis = assert_split_parity::<[f64; 2], DefaultParams>(children);
            seen_axes_2d[axis] = true;
        }
        assert!(
            seen_axes_2d.iter().all(|&seen| seen),
            "expected both 2D axes to be chosen across samples"
        );

        for chunk in points_2d
            .as_chunks::<{ LargeParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(30)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<[f64; 2], LargeParams>(children);
        }

        for chunk in points_2d
            .as_chunks::<{ WideSplitParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(30)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<[f64; 2], WideSplitParams>(children);
        }

        for chunk in points_2d
            .as_chunks::<{ MinSizeOneParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(30)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<[f64; 2], MinSizeOneParams>(children);
        }

        for chunk in points_2d
            .as_chunks::<{ SingleCandidateParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(30)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<[f64; 2], SingleCandidateParams>(children);
        }

        // 3D points (default and large parameters)
        let points_3d: Vec<[f64; 3]> = points_2d
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| [c[0][0], c[1][1], c[2][0]])
            .collect();
        let mut seen_axes_3d = [false; 3];
        for chunk in points_3d
            .as_chunks::<{ DefaultParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(60)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            let axis = assert_split_parity::<[f64; 3], DefaultParams>(children);
            seen_axes_3d[axis] = true;
        }
        assert!(
            seen_axes_3d.iter().all(|&seen| seen),
            "expected all 3D axes to be chosen across samples"
        );

        for chunk in points_3d
            .as_chunks::<{ LargeParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(15)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<[f64; 3], LargeParams>(children);
        }

        // Rectangles with overlapping extents
        let rects =
            crate::test_utilities::create_random_rectangles(1200, crate::test_utilities::SEED_2);
        for chunk in rects
            .as_chunks::<{ LargeParams::MAX_SIZE + 1 }>()
            .0
            .iter()
            .take(30)
        {
            let children = chunk.iter().copied().map(RTreeNode::Leaf).collect();
            assert_split_parity::<Rectangle<[f64; 2]>, LargeParams>(children);
        }

        // Duplicate integer coordinates exercising exact tie-breaking
        let tie_points: Vec<RTreeNode<[i32; 2]>> = (0..31i32)
            .map(|i| RTreeNode::Leaf([i % 5, i / 5]))
            .collect();
        assert_split_parity::<[i32; 2], LargeParams>(tie_points);

        // End-to-end sequential insertion sanity check with custom parameters
        let mut tree_large: RTree<[f64; 2], LargeParams> = RTree::new_with_params();
        for &p in points_2d.iter().take(500) {
            tree_large.insert(p);
        }
        assert_eq!(tree_large.size(), 500);
        tree_large.root().sanity_check::<LargeParams>(true);

        let mut tree_3d: RTree<[f64; 3], LargeParams> = RTree::new_with_params();
        for &p in points_3d.iter().take(400) {
            tree_3d.insert(p);
        }
        assert_eq!(tree_3d.size(), 400);
        tree_3d.root().sanity_check::<LargeParams>(true);
    }
}
