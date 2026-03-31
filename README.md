# GSoC 2026: Approximate Convex Decomposition for CGAL

**Applicant:** Aashrith Bandaru (bandaru6@illinois.edu)
**Organization:** CGAL
**Project:** Approximate Convex Decomposition of Meshes with Collision-Aware Concavity and Tree Search
**Mentors:** Léo Valque and Sébastien Loriot

## About

This repository contains the GSoC 2026 proposal and pre-application work for implementing a CGAL-native version of the CoACD algorithm (Wei et al., SIGGRAPH 2022) in CGAL's Polygon Mesh Processing package.

## Files

- `acd_proposal.md` — Full GSoC proposal
- `design/` — API design sketches and algorithm stage mappings (in progress)
- `notes/` — Reading notes on CoACD paper, stalled PR #3302, and CGAL APIs

## Algorithm

CoACD decomposes a 3D mesh into nearly-convex components using:
1. A **collision-aware concavity metric** (boundary Hausdorff + volume interior surrogate)
2. **Monte Carlo Tree Search** for cut-plane selection (avoids greedy local minima)
3. Recursive plane splitting using `PMP::split/clip/refine_with_plane`
4. Merge postprocessing to reduce component count

## CGAL APIs Used

- `CGAL::convex_hull_3()`
- `PMP::bounded_error_symmetric_Hausdorff_distance()`
- `PMP::split()` / `PMP::clip()` / `PMP::refine_with_plane()` (CGAL ≥ 6.1)
- `CGAL::AABB_tree`
- `PMP::volume()`

## References

- Wei et al., "Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search," ACM TOG / SIGGRAPH 2022. [arxiv](https://arxiv.org/abs/2205.02961)
- [CoACD reference implementation](https://github.com/SarahWeiii/CoACD)
- [CGAL stalled ACD PR #3302](https://github.com/CGAL/cgal/pull/3302)
- [CGAL Discussion #8780](https://github.com/CGAL/cgal/discussions/8780)
