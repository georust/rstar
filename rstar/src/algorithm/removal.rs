use core::iter::FusedIterator;
use core::mem::replace;

use crate::algorithm::selection_functions::SelectionFunction;
use crate::node::{envelope_for_children, ParentNode, RTreeNode};
use crate::object::RTreeObject;
use crate::params::RTreeParams;
use crate::{Envelope, RTree};

use alloc::{vec, vec::Vec};

#[allow(unused_imports)] // Import is required when building without std
use num_traits::Float;

/// Iterator returned by `impl IntoIter for RTree`.
///
/// Consumes the whole tree and yields all leaf objects.
pub struct IntoIter<T>
where
    T: RTreeObject,
{
    size: usize,
    /// The remaining children of the current node.
    current: vec::IntoIter<RTreeNode<T>>,
    /// The remaining children of each ancestor of the current node.
    ancestors: Vec<vec::IntoIter<RTreeNode<T>>>,
}

impl<T> IntoIter<T>
where
    T: RTreeObject,
{
    #[inline]
    pub(crate) fn new(root: ParentNode<T>, size: usize) -> Self {
        Self {
            size,
            current: root.children.into_iter(),
            ancestors: Vec::new(),
        }
    }
}

impl<T> Iterator for IntoIter<T>
where
    T: RTreeObject,
{
    type Item = T;

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        loop {
            while let Some(child) = self.current.next() {
                match child {
                    RTreeNode::Leaf(object) => {
                        self.size -= 1;
                        return Some(object);
                    }
                    RTreeNode::Parent(parent) => {
                        let siblings = replace(&mut self.current, parent.children.into_iter());
                        self.ancestors.push(siblings);
                    }
                }
            }

            self.current = self.ancestors.pop()?;
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.len(), Some(self.len()))
    }
}

impl<T> ExactSizeIterator for IntoIter<T>
where
    T: RTreeObject,
{
    fn len(&self) -> usize {
        self.size
    }
}

impl<T> FusedIterator for IntoIter<T> where T: RTreeObject {}

/// Removes and returns the first element (depth first) selected by `removal_function`.
///
/// Other than a [`DrainIterator`] that is stopped after its first element, this neither takes
/// the nodes on the path apart nor allocates.
pub(crate) fn remove_first<T, R, Params>(
    rtree: &mut RTree<T, Params>,
    removal_function: &R,
) -> Option<T>
where
    T: RTreeObject,
    Params: RTreeParams,
    R: SelectionFunction<T>,
{
    let root = &mut rtree.root;
    // Do not call `should_unpack_parent` on an empty root as
    // its AABB is pathological and might make that function panic.
    if root.children.is_empty() || !removal_function.should_unpack_parent(&root.envelope) {
        return None;
    }
    remove_first_recursive(root, &mut rtree.size, removal_function)
}

fn remove_first_recursive<T, R>(
    node: &mut ParentNode<T>,
    size: &mut usize,
    removal_function: &R,
) -> Option<T>
where
    T: RTreeObject,
    R: SelectionFunction<T>,
{
    for (index, child) in node.children.iter_mut().enumerate() {
        let removed = match child {
            RTreeNode::Leaf(leaf) => {
                if !removal_function.should_unpack_leaf(leaf) {
                    continue;
                }
                match node.children.swap_remove(index) {
                    RTreeNode::Leaf(leaf) => {
                        *size -= 1;

                        leaf
                    }
                    RTreeNode::Parent(_) => unreachable!("This is a bug in rstar."),
                }
            }
            RTreeNode::Parent(data) => {
                if !removal_function.should_unpack_parent(&data.envelope) {
                    continue;
                }
                let Some(removed) = remove_first_recursive(data, size, removal_function) else {
                    continue;
                };
                // A node without children is not kept in its parent
                if data.children.is_empty() {
                    node.children.swap_remove(index);
                }
                removed
            }
        };
        node.envelope = envelope_for_children(&node.children);
        return Some(removed);
    }
    None
}

/// Iterator returned by `RTree::drain_*` methods.
///
/// Draining iterator that removes elements of the tree selected by a
/// [`SelectionFunction`]. Returned by
/// [`RTree::drain_with_selection_function`] and related methods.
///
/// # Remarks
///
/// This iterator is similar to the one returned by `Vec::drain` or
/// `Vec::drain_filter`. Dropping the iterator at any point removes only
/// the yielded values (this behaviour is unlike `Vec::drain_*`). Leaking
/// this iterator leads to a leak amplification where all elements of the
/// tree are leaked.
pub struct DrainIterator<'a, T, R, Params>
where
    T: RTreeObject,
    Params: RTreeParams,
    R: SelectionFunction<T>,
{
    node_stack: Vec<(ParentNode<T>, usize, usize)>,
    removal_function: R,
    rtree: &'a mut RTree<T, Params>,
    original_size: usize,
}

impl<'a, T, R, Params> DrainIterator<'a, T, R, Params>
where
    T: RTreeObject,
    Params: RTreeParams,
    R: SelectionFunction<T>,
{
    pub(crate) fn new(rtree: &'a mut RTree<T, Params>, removal_function: R) -> Self {
        // We replace with a root as a brand new RTree in case the iterator is
        // `mem::forgot`ten.

        // Instead of using `new_with_params`, we avoid an allocation for
        // the normal usage and replace root with an empty `Vec`.
        let root = replace(
            &mut rtree.root,
            ParentNode {
                children: vec![],
                envelope: Envelope::new_empty(),
            },
        );
        let original_size = replace(&mut rtree.size, 0);

        let m = Params::MIN_SIZE;
        let max_depth = (original_size as f32).log(m.max(2) as f32).ceil() as usize;
        let mut node_stack = Vec::with_capacity(max_depth);

        // Do not push on an empty root onto `node_stack` as
        // its AABB is pathological and might make `should_unpack_parent` panic.
        if !root.children.is_empty() {
            node_stack.push((root, 0, 0));
        }

        DrainIterator {
            node_stack,
            original_size,
            removal_function,
            rtree,
        }
    }

    fn pop_node(&mut self, increment_idx: bool) -> Option<(ParentNode<T>, usize)> {
        debug_assert!(!self.node_stack.is_empty());

        let (mut node, _, num_removed) = self.node_stack.pop().unwrap();

        // We only compute envelope for the current node as the parent
        // is taken care of when it is popped.

        // TODO: May be make this a method on `ParentNode`
        if num_removed > 0 {
            node.envelope = envelope_for_children(&node.children);
        }

        // If there is no parent, this is the new root node to set back in the rtree
        // O/w, get the new top in stack
        let (parent_node, parent_idx, parent_removed) = match self.node_stack.last_mut() {
            Some(pn) => (&mut pn.0, &mut pn.1, &mut pn.2),
            None => return Some((node, num_removed)),
        };

        // Update the remove count on parent
        *parent_removed += num_removed;

        // If the node has no children, we don't need to add it back to the parent
        if node.children.is_empty() {
            return None;
        }

        // Put the child back (but re-arranged)
        parent_node.children.push(RTreeNode::Parent(node));

        // Swap it with the current item and increment idx.

        // A minor optimization is to avoid the swap in the destructor,
        // where we aren't going to be iterating any more.
        if !increment_idx {
            return None;
        }

        // Note that during iteration, parent_idx may be equal to
        // (previous) children.len(), but this is okay as the swap will be
        // a no-op.
        let parent_len = parent_node.children.len();
        parent_node.children.swap(*parent_idx, parent_len - 1);
        *parent_idx += 1;

        None
    }
}

impl<T, R, Params> Iterator for DrainIterator<'_, T, R, Params>
where
    T: RTreeObject,
    Params: RTreeParams,
    R: SelectionFunction<T>,
{
    type Item = T;

    fn next(&mut self) -> Option<Self::Item> {
        'attempt_loop: loop {
            // Get reference to top node or return None.
            let (node, idx, remove_count) = self.node_stack.last_mut()?;

            // Try to find a selected item to return.
            if *idx > 0 || self.removal_function.should_unpack_parent(&node.envelope) {
                while *idx < node.children.len() {
                    match &mut node.children[*idx] {
                        RTreeNode::Parent(_) => {
                            // Swap node with last, remove and return the value.
                            // No need to increment idx as something else has replaced it;
                            // or idx == new len, and we'll handle it in the next iteration.
                            let child = match node.children.swap_remove(*idx) {
                                RTreeNode::Leaf(_) => unreachable!("DrainIterator bug!"),
                                RTreeNode::Parent(node) => node,
                            };
                            self.node_stack.push((child, 0, 0));
                            continue 'attempt_loop;
                        }
                        RTreeNode::Leaf(ref leaf) => {
                            if self.removal_function.should_unpack_leaf(leaf) {
                                // Swap node with last, remove and return the value.
                                // No need to increment idx as something else has replaced it;
                                // or idx == new len, and we'll handle it in the next iteration.
                                *remove_count += 1;
                                return match node.children.swap_remove(*idx) {
                                    RTreeNode::Leaf(data) => Some(data),
                                    RTreeNode::Parent(_) => unreachable!("RemovalIterator bug!"),
                                };
                            }
                            *idx += 1;
                        }
                    }
                }
            }

            // Pop top node and clean-up if done
            if let Some((new_root, total_removed)) = self.pop_node(true) {
                // This happens if we are done with the iteration.
                // Set the root back in rtree and return None
                self.rtree.root = new_root;
                self.rtree.size = self.original_size - total_removed;
                return None;
            }
        }
    }
}

impl<T, R, Params> Drop for DrainIterator<'_, T, R, Params>
where
    T: RTreeObject,
    Params: RTreeParams,
    R: SelectionFunction<T>,
{
    fn drop(&mut self) {
        // Re-assemble back the original rtree and update envelope as we
        // re-assemble.
        if self.node_stack.is_empty() {
            // The iteration handled everything, nothing to do.
            return;
        }

        loop {
            debug_assert!(!self.node_stack.is_empty());
            if let Some((new_root, total_removed)) = self.pop_node(false) {
                self.rtree.root = new_root;
                self.rtree.size = self.original_size - total_removed;
                break;
            }
        }
    }
}

#[cfg(test)]
mod test {
    use std::mem::forget;

    use crate::algorithm::selection_functions::{SelectAllFunc, SelectInEnvelopeFuncIntersecting};
    use crate::point::PointExt;
    use crate::primitives::Line;
    use crate::test_utilities::{create_random_points, create_random_rectangles, SEED_1, SEED_2};
    use crate::AABB;

    use super::*;

    #[test]
    fn test_remove_and_insert() {
        const SIZE: usize = 1000;
        let points = create_random_points(SIZE, SEED_1);
        let later_insertions = create_random_points(SIZE, SEED_2);
        let mut tree = RTree::bulk_load(points.clone());
        for (point_to_remove, point_to_add) in points.iter().zip(later_insertions.iter()) {
            assert!(tree.remove_at_point(*point_to_remove).is_some());
            tree.insert(*point_to_add);
        }
        assert_eq!(tree.size(), SIZE);
        assert!(points.iter().all(|p| !tree.contains(p)));
        assert!(later_insertions.iter().all(|p| tree.contains(p)));
        for point in &later_insertions {
            assert!(tree.remove_at_point(*point).is_some());
        }
        assert_eq!(tree.size(), 0);
    }

    #[test]
    fn test_remove_and_insert_rectangles() {
        const SIZE: usize = 1000;
        let initial_rectangles = create_random_rectangles(SIZE, SEED_1);
        let new_rectangles = create_random_rectangles(SIZE, SEED_2);
        let mut tree = RTree::bulk_load(initial_rectangles.clone());

        for (rectangle_to_remove, rectangle_to_add) in
            initial_rectangles.iter().zip(new_rectangles.iter())
        {
            assert!(tree.remove(rectangle_to_remove).is_some());
            tree.insert(*rectangle_to_add);
        }
        assert_eq!(tree.size(), SIZE);
        assert!(initial_rectangles.iter().all(|p| !tree.contains(p)));
        assert!(new_rectangles.iter().all(|p| tree.contains(p)));
        for rectangle in &new_rectangles {
            assert!(tree.contains(rectangle));
        }
        for rectangle in &initial_rectangles {
            assert!(!tree.contains(rectangle));
        }
        for rectangle in &new_rectangles {
            assert!(tree.remove(rectangle).is_some());
        }
        assert_eq!(tree.size(), 0);
    }

    #[test]
    fn test_remove_at_point() {
        let points = create_random_points(1000, SEED_1);
        let mut tree = RTree::bulk_load(points.clone());
        for point in points {
            let size_before_removal = tree.size();
            assert!(tree.remove_at_point(point).is_some());
            assert!(tree.remove_at_point([1000.0, 1000.0]).is_none());
            assert_eq!(size_before_removal - 1, tree.size());
        }
    }

    #[test]
    fn test_remove() {
        let points = create_random_points(1000, SEED_1);
        let offsets = create_random_points(1000, SEED_2);
        let scaled = offsets.iter().map(|p| p.mul(0.05));
        let edges: Vec<_> = points
            .iter()
            .zip(scaled)
            .map(|(from, offset)| Line::new(*from, from.add(&offset)))
            .collect();
        let mut tree = RTree::bulk_load(edges.clone());
        for edge in &edges {
            let size_before_removal = tree.size();
            assert!(tree.remove(edge).is_some());
            assert!(tree.remove(edge).is_none());
            assert_eq!(size_before_removal - 1, tree.size());
        }
    }

    #[test]
    fn test_drain_iterator() {
        const SIZE: usize = 1000;
        let points = create_random_points(SIZE, SEED_1);
        let mut tree = RTree::bulk_load(points);

        let drain_count = DrainIterator::new(&mut tree, SelectAllFunc)
            .take(250)
            .count();
        assert_eq!(drain_count, 250);
        assert_eq!(tree.size(), 750);

        let drain_count = DrainIterator::new(&mut tree, SelectAllFunc)
            .take(250)
            .count();
        assert_eq!(drain_count, 250);
        assert_eq!(tree.size(), 500);

        // Test Drain forget soundness
        forget(DrainIterator::new(&mut tree, SelectAllFunc));
        // Check tree has no nodes
        // Tests below will check the same tree can be used again
        assert_eq!(tree.size(), 0);

        let points = create_random_points(1000, SEED_1);
        points.into_iter().for_each(|pt| tree.insert(pt));

        // The total for this is 406 (for SEED_1)
        let env = AABB::from_corners([-2., -0.6], [0.5, 0.85]);

        let sel = SelectInEnvelopeFuncIntersecting::new(env);
        let drain_count = DrainIterator::new(&mut tree, sel).take(80).count();
        assert_eq!(drain_count, 80);

        let sel = SelectInEnvelopeFuncIntersecting::new(env);
        let drain_count = DrainIterator::new(&mut tree, sel).count();
        assert_eq!(drain_count, 326);

        let sel = SelectInEnvelopeFuncIntersecting::new(env);
        let sel_count = tree.locate_with_selection_function(sel).count();
        assert_eq!(sel_count, 0);
        assert_eq!(tree.size(), 1000 - 80 - 326);
    }

    #[test]
    fn test_drain_within_distance_on_empty_tree() {
        let mut tree: RTree<[f64; 3]> = RTree::new();
        assert_eq!(tree.drain_within_distance([0.0, 0.0, 0.0], 10.0).count(), 0);

        let mut tree: RTree<[i64; 3]> = RTree::new();
        assert_eq!(tree.drain_within_distance([0, 0, 0], 10).count(), 0);

        // A tree emptied by removals is in the same state: its root envelope
        // has been reset to the empty envelope.
        let mut tree: RTree<[i64; 3]> = RTree::new();
        tree.insert([1, 2, 3]);
        assert_eq!(tree.remove(&[1, 2, 3]), Some([1, 2, 3]));
        assert_eq!(tree.drain_within_distance([0, 0, 0], 10).count(), 0);
        assert_eq!(tree.size(), 0);
    }

    #[test]
    fn test_into_iter() {
        const SIZE: usize = 100;
        let mut points = create_random_points(SIZE, SEED_1);
        let tree = RTree::bulk_load(points.clone());

        let mut vec = tree.into_iter().collect::<Vec<_>>();

        assert_eq!(vec.len(), points.len());

        points.sort_unstable_by(|lhs, rhs| lhs.partial_cmp(rhs).unwrap());
        vec.sort_unstable_by(|lhs, rhs| lhs.partial_cmp(rhs).unwrap());

        assert_eq!(points, vec);
    }

    /// `into_iter` returns the leaves of each node in order.
    #[test]
    fn test_into_iter_returns_leaves_in_order() {
        /// Checks that `elements` has the leaves of `parent`, and of each node below it, in order.
        fn assert_returned_in_order(parent: &ParentNode<[f64; 2]>, elements: &[[f64; 2]]) {
            let leaves: Vec<_> = parent
                .children()
                .iter()
                .filter_map(|child| match child {
                    RTreeNode::Leaf(point) => Some(*point),
                    RTreeNode::Parent(_) => None,
                })
                .collect();
            let returned: Vec<_> = elements
                .iter()
                .copied()
                .filter(|element| leaves.contains(element))
                .collect();
            assert_eq!(returned, leaves);

            for child in parent.children() {
                if let RTreeNode::Parent(data) = child {
                    assert_returned_in_order(data, elements);
                }
            }
        }

        let tree = RTree::bulk_load(create_random_points(1000, SEED_1));
        let elements: Vec<_> = tree.clone().into_iter().collect();
        assert_returned_in_order(tree.root(), &elements);
    }
}
