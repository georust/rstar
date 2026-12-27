# Unreleased

## Changed
- The iterators returned by `iter`, `iter_mut`, `into_iter` and the `locate_*` methods visit the nodes of a tree in a different order, so `locate_at_point` and `locate_at_point_mut` may return another one of several elements that contain the point.

## Added
- `RTree::root_mut` and `ParentNode::children_mut` provide mutable access to the internal structure of a tree, e.g. to sort the children of each node, which `iter`, `iter_mut` and the `locate_*` methods visit in order. Breaking the invariants of the tree through them is a logic error ([#276](https://github.com/georust/rstar/issues/276)).
- `RTreeNum` is implemented for `OrderedFloat<f32>` and `OrderedFloat<f64>`. This is a convenience as `ordered_float` is a dependency already: without it, using them as scalars takes a local newtype that implements `RTreeNum`.
- `RTree::nearest_neighbor_mut`, and a note on the other `_mut` methods that the envelopes of the elements must not change through them ([#114](https://github.com/georust/rstar/issues/114)).

# 0.14.0

## Changed
- Increase our MSRV to Rust 1.90 following that of the `ordered-float` crate. ([PR](https://github.com/georust/rstar/pull/237))
- Internal iteration (`locate_in_envelope_int`, `locate_in_envelope_intersecting_int`, `locate_at_point_int`, `locate_all_at_point_int` and their `_mut` variants) does not clone the envelope of every visited node anymore.
- `locate_*` iterators test parent nodes before pushing them onto their stack.
- `remove`, `remove_at_point`, `remove_with_selection_function` and `pop_nearest_neighbor` remove the element in place instead of taking the tree apart with a drain iterator, and do not allocate anymore.
- **BREAKING** `RTreeNum` no longer has a blanket implementation, and no longer requires `PartialOrd`. It now requires
  an associated `OrdType: Ord` plus an `ord()` conversion, so that every comparison the r-tree makes is *total*, avoiding
  problems with NaN. Implementations have been added for all common numeric types as well as [`ordered_float::NotNan`]
  (`ordered_float` is re-exported as `rstar::ordered_float`).
  If you implement `RTreeNum` for your own scalar type, you'll need to add an implementation like:
  ```rust
  impl RTreeNum for MyScalar {
      // Any `Ord` type will do; `OrderedFloat` is re-exported from the `ordered-float` crate.
      type OrdType = rstar::ordered_float::OrderedFloat<f64>;
      fn ord(self) -> Self::OrdType { rstar::ordered_float::OrderedFloat(self.0) }
  }
  ```
  ([PR](https://github.com/georust/rstar/pull/237))

## Added
- `RTree::bulk_load_parallel` and `RTree::bulk_load_with_params_parallel` behind the new `rayon` feature build the same tree as `bulk_load`, with independent subtrees built in parallel on the current Rayon thread pool ([#107](https://github.com/georust/rstar/issues/107)).

## Fixed
- Insertion no longer merges the envelope of a node split off during insertion into its parent a second time. This was harmless for bounding boxes, but made envelope types that also aggregate their elements, e.g. count them, wrong ([#84](https://github.com/georust/rstar/issues/84)).
- Fixed `bulk_load` building trees with leaves on different levels for some sizes, which made later insertions panic ([#256](https://github.com/georust/rstar/issues/256)). With the default parameters these are e.g. 25–27 and 97–111 elements in 2D, a regression in 0.13.0 ([#221](https://github.com/georust/rstar/pull/221)), and 49–54 elements in 3D. The partitioning is unchanged and the trees are the same as before for all other sizes; for these sizes, the deeper clusters become nodes with a few more than `MAX_SIZE` children instead.
- Documented that the nodes of a bulk loaded tree may have fewer than `MIN_SIZE` or more than `MAX_SIZE` children, and made the internal `sanity_check` accept such trees ([#243](https://github.com/georust/rstar/issues/243)).
- Fixed `drain_within_distance` panicking with an arithmetic overflow on an empty tree with integer coordinates. `locate_within_distance` was already guarded against this, its draining counterpart was not.
- Envelopes no longer panic on `NaN` inputs, and a `NaN` coordinate no longer strands finite points.
  ([PR](https://github.com/georust/rstar/pull/237))

[`ordered_float::OrderedFloat`]: https://docs.rs/ordered-float/latest/ordered_float/struct.OrderedFloat.html
[`ordered_float::NotNan`]: https://docs.rs/ordered-float/latest/ordered_float/struct.NotNan.html

# 0.13.0

## Added
- Added missing re-exports of nearest neighbor iterators so they can be named in downstream crates. ([PR](https://github.com/georust/rstar/pull/186))
- Added nearest neighbor search with distance squared: `nearest_neighbor_with_distance_2` and `nearest_neighbors_with_distance_2` methods ([PR](https://github.com/georust/rstar/pull/191)).
- Added `root` doc examples and traversal docs
- Implemented `RTreeObject` for `Arc<T>` and `Rc<T>`
- Added `Envelope::is_empty`. ([PR](https://github.com/georust/rstar/pull/190))
- New `AABB::from_center` utility constructor
- New `AABB::from_bounds` utility constructor

## Fixed
- Fix excessive memory retention in `bulk_load` from `Vec::split_off` over-capacity
- Fix transcription error in implementation of OMT bulk loading leading to nodes which are too large.

## Changed
- **BREAKING** Made `RStar` methods take `Point` and `Envelope` as owned values where it makes sense ([PR](https://github.com/georust/rstar/pull/189))
- Fix Clippy warning (surfaced in Rust 1.89) related to lifetime elision
- MSRV is now 1.85 (released on 2025-02-20 and shipped in Debian Trixie)
- Fix incorrect assertion message in `verify_parameters` of `rstar/src/params.rs`


# 0.12.2

## Changed
- Reverted the change to `AABB::new_empty` while still avoiding overflow panics applying selections on empty trees ([PR](https://github.com/georust/rstar/pull/184))

# 0.12.1 **YANKED**

## Added
- Provide selection methods based on internal iteration ([PR](https://github.com/georust/rstar/pull/164))
- Add ObjectRef combinator to build tree referencing objects elsewhere ([PR](https://github.com/georust/rstar/pull/178))

## Changed
- Switched to unstable sort for envelopes and node reinsertion ([PR](https://github.com/georust/rstar/pull/160))
- Use a more tame value for `AABB::new_empty` to avoid overflow panics applying selections on empty trees ([PR](https://github.com/georust/rstar/pull/162))
- Avoid infinite recursion due to numerical instability when computing the number of clusters ([PR](https://github.com/georust/rstar/pull/166))


# 0.12.0

## Added
- Add optional support for the [mint](https://docs.rs/mint/0.5.9/mint/index.html) crate
- Implemented `IntoIter` for `RTree`, i.e. added a owning iterator
- Added cached envelope bulk load benchmark
- Implemented `Hash` for `AABB`, `Line`, and `Rectangle`, provided the `Point` used implements `Hash` itself
- Implemented `Default` for `DefaultParams`

## Changed
- Fixed a stack overflow error in `DrainIterator::next`
- Clarified that the distance measure in `distance_2` is not restricted to euclidean distance
- updated to `heapless=0.8`
- Updated CI config to use merge queue ([PR](https://github.com/georust/rstar/pull/143))

# 0.11.0

## Added
- Add `CachedEnvelope` combinator which simplifies memoizing envelope computations. ([PR](https://github.com/georust/rstar/pull/118))
- `Point` is now implemented as const generic for any length of `RTreeNum` array

## Changed
- Increase our MSRV to Rust 1.63 following that of the `geo` crate.  ([PR](https://github.com/georust/rstar/pull/124))

# 0.10.0

## Added
- Added method `RTree::drain()`.
- Changed license field to [SPDX 2.1 license expression](https://spdx.dev/spdx-specification-21-web-version/#h.jxpfx0ykyb60)

## Changed
- fixed all clippy lint issues
- Fixed error when setting MIN_SIZE = 1 in `RTreeParams` and added assert for positive MIN_SIZE
- BREAKING: Removed the `Copy` bound from `Point` and `Envelope`. ([PR](https://github.com/georust/rstar/pull/103))

# 0.9.3
## Changed
- Removed dependency on `pdqselect` ([PR](https://github.com/georust/rstar/pull/85))
- New **minimal supported rust version (MSRV): 1.51.0**
- Replace all usages of `std` with `core` & `alloc` to make `rstar` fit for
  `no_std`. ([PR](https://github.com/georust/rstar/pull/83))
- Updated `heapless` dependency to 0.7 to make use of const generics. ([PR](https://github.com/georust/rstar/pull/87))


# 0.9.2
- Add `RTree::drain_*` methods to remove and drain selected items. ([PR](https://github.com/georust/rstar/pull/77))
- Add trait `Point` for tuples containing elements of the same type, up to nine dimensions.
- Pinned `pdqselect` to 0.1.0 as 0.1.1 has switched to the 2021 edition

## Changed
- Expose all iterator types in `crate::iterators` module ([PR](https://github.com/georust/rstar/pull/77))

# 0.9.1

## Added
- A generic container for a geometry and associated data: `GeomWithData` ([PR](https://github.com/georust/rstar/pull/74))

# 0.9.0

## Added
- `RTree::nearest_neighbors` method based on
  [spade crate's implementation](https://github.com/Stoeoef/spade)

## Changed
- Fix floating point inconsistency in `min_max_dist_2` ([PR](https://github.com/georust/rstar/pull/40)).
- BREAKING: `Point::generate` function now accepts a `impl FnMut`. Custom implementations of `Point` must change to
  accept `impl FnMut` instead of `impl Fn`. Callers of `Point::generate` should not require changes.
- Update CI images to Stable Rust 1.50 and 1.51
- Run clippy, rustfmt, update manifest to reflect ownership changes
- Update Criterion and rewrite deprecated benchmark functions
- Remove unused imports
- Remove executable bit from files
- Fix typos, modernize links

# 0.8.3
## Changed
- Move crate ownership to the georust organization
## Fixed
- Update dependencies to remove heapless 0.5, which has a known vulnerability

# 0.8.2 - 2020-08-01
## Fixed:
 - Fixed a rare panic when calling `insert` (See #45)

# 0.8.1 - 2020-06-18
## Changed:

 - Fine tuned nearest neighbor iterator inline capacity (see  #39). This should boost performance in some cases.

# 0.8.0 - 2020-05-25
## Fixed:

 - Bugfix: `RTree::locate_with_selection_function_mut` sometimes returned too many elements for small trees.
## Changed:
 - Deprecated `RTree::nearest_neighbor_iter_with_distance`. The name is misleading, use `RTree::nearest_neighbor_iter_with_distance_2` instead.
 - Some performance improvements, see #38 and #35

## Added
 - Added `nearest_neighbor_iter_with_distance_2` #31

# 0.7.1 - 2020-01-16
## Changed:
 - `RTree::intersection_candidates_with_other_tree` can now calculate intersections of trees of different item types (see #23)

# 0.7.0 - 2019-11-25
## Added:
 - `RTree::remove_with_selection_function`
 - `RTree::pop_nearest_neighbor`
 - Added CHANGELOG.md
