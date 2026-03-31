# GSoC 2026 Proposal: Approximate Convex Decomposition of Meshes with Collision-Aware Concavity and Tree Search

---

## Contact Information

- **Name:** Aashrith Bandaru
- **Email:** bandaru6@illinois.edu
- **GitHub:** github.com/bandaru6
- **Pre-application work repository:** github.com/bandaru6/gsoc-cgal-acd

---

## Project

**Project Name:** Approximate Convex Decomposition of Meshes with Collision-Aware Concavity and Tree Search

**Mentors:** Leo Valque and Sebastien Loriot

**Contact:** sebastien.loriot@cgal.org

**Duration:** 350 hours (12 weeks)

**Project Description:**

Approximate convex decomposition (ACD) is a foundational primitive for collision detection, physics simulation, and robotic manipulation planning. The idea is simple: given a complex 3D mesh, partition it into a small set of nearly-convex components whose convex hulls approximate the input. Downstream systems (physics engines, motion planners, collision checkers) then operate on those hulls rather than the original geometry. CGAL has a rich ecosystem for mesh processing but currently lacks a modern, performant ACD implementation. The existing `Convex_decomposition_3` package targets *exact* decomposition on Nef polyhedra (a more general mesh representation that supports exact boolean operations, but at significant overhead cost), which can produce O(r^2) pieces for shapes with r reflex edges. A prior GSoC attempt at *approximate* decomposition (PR #3302) implemented the older Mamou & Ghorbel algorithm but was never merged due to performance concerns.

This project implements a CGAL-native version of the method described in Wei et al., "Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search" (ACM TOG / SIGGRAPH 2022, known as CoACD). The algorithm introduces two key ideas over prior work: (1) a **collision-aware concavity metric** that penalizes convex hulls which fill functional cavities and change collision behavior, and (2) **Monte Carlo Tree Search (MCTS)** for cut-plane selection, which avoids greedy one-step mistakes by simulating multi-step futures. Rather than porting the CoACD codebase wholesale, the implementation will be built directly on CGAL's existing primitives: `Convex_hull_3`, `Polygon_mesh_processing::split/clip/refine_with_plane`, and `bounded_error_symmetric_Hausdorff_distance`. This produces a result that is CGAL-idiomatic, maintainable, and merge-ready.

---

## Deliverables

**Core deliverables (guaranteed):**

1. A CGAL-native C++ implementation of the CoACD algorithm, taking a `Surface_mesh` as input and producing a set of convex hull meshes
2. A documented public API consistent with CGAL's Polygon Mesh Processing package conventions, exposing the key algorithmic parameters (concavity threshold, MCTS iterations/depth/branching factor, sampling resolution)
3. Collision-aware concavity metric: boundary Hausdorff term using `bounded_error_symmetric_Hausdorff_distance` plus a volume-based interior surrogate term
4. Recursive plane-based splitting using `PMP::split`, `PMP::clip`, and `PMP::refine_with_plane`
5. MCTS cut-plane selection loop
6. Merge postprocessing step to reduce component count while respecting the concavity threshold
7. Unit and regression tests integrated into CGAL's CMake test harness
8. At least one tutorial-style example program matching CGAL docs conventions

**Extended deliverables (to confirm with mentors during community bonding):**

9. Benchmark harness: component count, runtime, and Hausdorff quality metrics vs. CoACD reference and V-HACD baseline
10. Robustness evaluation on a Thingi10K subset (real-world pathological meshes: self-intersections, non-manifold edges, degenerate triangles)
11. PartNet-Mobility evaluation subset (articulated objects, the primary evaluation dataset from the CoACD paper)

**Stretch deliverables:**

12. AABB tree caching to eliminate redundant tree builds across concavity evaluations
13. Short reproducibility-focused technical report (benchmark scripts plus ablation on MCTS parameters)

---

## The Problem in Plain Terms

When you need to simulate whether two objects are colliding, you almost never run the test against the full triangle mesh. A mesh might have 50,000 triangles, and checking it against another 50,000-triangle mesh for every physics timestep is too slow. The standard solution is to precompute a *collision proxy*: a small set of convex shapes that together cover the original object. Convex shapes are cheap to intersect (there are fast, exact algorithms for convex-convex intersection), so the collision check becomes "check a few convex hulls" instead of "check 50,000 triangles."

The hard part is finding a good proxy. You want few pieces (fast collision check), and you want those pieces to actually cover the object the way the original mesh does, especially in places that matter for collision like grooves, handles, and cavities. The 2022 CoACD paper specifically targets this: its concavity metric distinguishes "this convex hull fills a groove that objects could physically enter" from "this convex hull is just a slightly rounded surface." CGAL does not have this. Existing options are either exact (many pieces, slow) or use older algorithms that fail the collision-preservation test.

---

## Technical Approach

### CGAL Building Blocks

Each stage of the algorithm maps onto a CGAL primitive that already exists and is tested:

| Algorithm stage | CGAL primitive |
|---|---|
| Convex hull per component | `CGAL::convex_hull_3()` producing a `Surface_mesh` |
| Boundary concavity metric | `PMP::bounded_error_symmetric_Hausdorff_distance()` |
| Plane mesh splitting | `PMP::split(mesh, plane)` / `PMP::clip(mesh, plane)` |
| Plane mesh refinement | `PMP::refine_with_plane(mesh, plane)` (CGAL >= 6.1) |
| Fast spatial queries | `CGAL::AABB_tree` for interior sampling and distance queries |
| Interior volume surrogate | Computed from `PMP::volume()` per component and its hull |

This approach is deliberately phrased as "CoACD algorithm expressed in CGAL primitives" rather than a port of the CoACD C++ codebase. The CoACD reference uses its own mesh representation, its own plane-cutting code, and its own distance computations. A direct port would produce an unmaintainable foreign body inside CGAL. Instead, each algorithmic stage is reimplemented using whichever CGAL function it most naturally maps to.

### Algorithm Overview

```
Input: Surface_mesh (closed, manifold preferred)
   |
   v
[Preprocessing]
  - Validity check: is_valid_polygon_mesh()
  - If non-manifold/self-intersecting: warn + attempt repair or reject with informative message
   |
   v
[Component Queue]  -- priority queue ordered by concavity score
  - Initialize with full mesh as single component
   |
   v
[Per-component loop]
  For each component C with concavity(C) > threshold:
    1. Compute convex hull H = convex_hull_3(C)
    2. Evaluate concavity(C, H):
         boundary_term  = bounded_error_symmetric_Hausdorff_distance(C, H)
         interior_term  = alpha * (volume(H) - volume(C)) / volume(C)
         concavity(C,H) = boundary_term + interior_term
    3. If concavity <= threshold: accept C, continue
    4. MCTS cut-plane search:
         - Sample candidate planes (from principal axes, reflex edges, random)
         - For each candidate: simulate split -> evaluate future concavity sum
         - Select plane minimizing expected future total concavity (MCTS rollout)
    5. Execute split: PMP::split(C, best_plane)
    6. Push child components back onto queue
   |
   v
[Merge postprocessing]
  - Greedily merge adjacent component pairs if merged concavity <= threshold
  - Reduce total component count while respecting quality constraint
   |
   v
Output: vector<Surface_mesh>  -- convex components
        vector<Surface_mesh>  -- corresponding convex hulls
```

```mermaid
flowchart TD
    A[Input Surface_mesh] --> B{Valid manifold?}
    B -- yes --> C[Initialize component queue]
    B -- no --> D[Warn + attempt repair]
    D --> C
    C --> E{concavity > threshold?}
    E -- no --> K[Accept component]
    E -- yes --> F[Compute convex hull\nconvex_hull_3]
    F --> G[Evaluate concavity\nHausdorff + volume surrogate]
    G --> H[MCTS cut-plane search\nsimulate multi-step futures]
    H --> I[PMP::split with best plane]
    I --> E
    K --> J[Merge postprocessing\nreduce component count]
    J --> L[Output convex components + hulls]
```

### Concavity Metric

The collision-aware concavity of a component C with hull H is:

```
concavity(C, H) = H_dist(boundary(C), boundary(H)) + alpha * (vol(H) - vol(C)) / vol(C)
```

The first term is the symmetric Hausdorff distance between the surfaces of C and H. Hausdorff distance measures how far apart two shapes are in the worst case: it finds the point on one surface that is farthest from the other, and takes the maximum in both directions. CGAL's `bounded_error_symmetric_Hausdorff_distance` computes this with a guaranteed error bound, which fits naturally with CGAL's philosophy around correctness.

The second term is the volume-based interior surrogate from Section 3.2 of the CoACD paper. The intuition is that if a convex hull has much more volume than the original component, it is filling in cavities that do not exist in the real shape. This is expensive to compute exactly (it would require sampling interior points), so the paper uses the volume difference as a cheaper proxy. The `alpha` parameter controls how much weight the interior term gets relative to the boundary term.

```cpp
double collision_aware_concavity(const Surface_mesh& component,
                                  const Surface_mesh& hull,
                                  double alpha = 0.05,
                                  double hausdorff_error_bound = 0.01);
```

### MCTS Cut Selection

The CoACD paper's key contribution over prior greedy methods is using Monte Carlo Tree Search to pick cutting planes. To understand why this matters: a greedy strategy picks the plane that minimizes concavity after one split, without thinking about what happens next. This can lead to cuts that look locally good but create geometry that is hard to decompose cleanly in future steps.

MCTS fixes this by simulating *k* future splits (at depth *d* with branching factor *b*) before committing to a cut. It picks the plane that minimizes the expected total concavity across the simulated tree, not just the immediate step. The CGAL implementation will expose the primary MCTS parameters that CoACD uses:

- `mcts_iterations` (default 100): how many rollouts to run per candidate plane
- `mcts_max_depth` (default 4): how many future splits to simulate
- `mcts_node_budget` (default 25): branching factor at each simulation step

These map directly to CoACD's `-mi`, `-md`, `-mn` flags, making it straightforward to compare behavior with the reference.

### Prior CGAL Work This Proposal Addresses

It is worth being direct about CGAL's prior work on this problem, since a proposal that ignores it would not be credible:

1. **`Convex_decomposition_3`**: exact decomposition on Nef polyhedra. This project is complementary, not competing. It targets a different use case: controllable concavity threshold, small number of pieces, no Nef overhead, and a collision-aware quality metric. If you need a provably exact partition, you use the existing package. If you need a fast, tuneable proxy for simulation, you use this.

2. **Stalled GSoC PR #3302**: implemented the Mamou & Ghorbel algorithm inside `Surface_mesh_segmentation`. Maintainers flagged performance as the blocker. My design addresses this specifically: (a) using a more recent algorithm with better behavior, (b) caching AABB trees across repeated queries rather than rebuilding per iteration (an AABB tree is an accelerating data structure for spatial queries; rebuilding it from scratch every iteration was likely the bottleneck), and (c) targeting Polygon Mesh Processing as the home package, which lets me reuse PMP's own performance-optimized infrastructure.

3. **GitHub Discussion #8780**: a user asking for convex partitioning; a CGAL maintainer points to the exact package and notes the stalled approximate effort. This is the clearest demand signal in the codebase.

---

## Stage-by-Stage Implementation Plan

### Stage 1: Foundation and API Design (Weeks 1-2, 50h)

**What it does:** Establish the project structure, reproduce CoACD baseline behavior locally, and write the API design sketch that anchors the rest of the implementation.

**Key work:**
- Build CoACD reference from source, run all example meshes with documented parameters, and record expected outputs for validation throughout the project
- Read through CGAL's PMP split/clip/refine_with_plane source to understand edge cases (open meshes, degenerate planes, non-manifold inputs)
- Write a detailed header sketch: function signatures, template parameters, named parameters following CGAL's `Named_function_parameters` convention, and the `OutputIterator` for returning component meshes
- Write a minimal test harness: a convex input should produce one component; a simple L-shaped mesh should produce two

**Milestone 1:** Header sketch reviewed (by self or mentor), example programs compile against CGAL, CoACD reference runs on 5 test meshes with recorded outputs.

### Stage 2: Core Data Structures and Convex Hull Generation (Weeks 3-4, 60h)

**What it does:** Implement the per-component `Surface_mesh` abstraction and convex hull generation. These are the two building blocks everything else depends on.

**Key work:**
- Implement `ComponentQueue`: a priority queue of `(Surface_mesh, concavity_score)` pairs ordered by concavity, with utilities to extract sub-meshes from a face property map
- Implement hull generation: `convex_hull_3()` producing a `Surface_mesh`; handle degenerate cases (flat components, near-degenerate inputs)
- Unit tests: hull of a sphere is approximately a sphere; hull of a cube is exactly the cube; hull of an L-shape is strictly larger than the L-shape

**Milestone 2:** `ComponentQueue` pushes and pops correctly; hull generation produces valid, watertight output on 10 test meshes including degenerate cases.

### Stage 3: Concavity Metric (Weeks 5-6, 70h) -- Midterm target

**What it does:** Implement both terms of the concavity metric and validate the combined score against known inputs.

**Key work:**

*Boundary term (how far the surface of the component is from the surface of its hull):*
```cpp
double boundary_concavity(const Surface_mesh& component,
                           const Surface_mesh& hull,
                           double error_bound = 0.01)
{
  return PMP::bounded_error_symmetric_Hausdorff_distance(
      component, hull, error_bound);
}
```

*Interior surrogate term (how much extra volume the hull introduces):*
```cpp
double interior_concavity(const Surface_mesh& component,
                           const Surface_mesh& hull)
{
  double vol_c = PMP::volume(component);
  double vol_h = PMP::volume(hull);
  return alpha * (vol_h - vol_c) / vol_c;
}
```

*Combined score:*
```cpp
double collision_aware_concavity(const Surface_mesh& component,
                                  const Surface_mesh& hull,
                                  double alpha = 0.05,
                                  double hausdorff_error_bound = 0.01);
```

Validation tests: concavity of a sphere vs. its hull is approximately 0; concavity of a cube vs. its hull is exactly 0; concavity of a deep L-shape is significantly above threshold; interior term correctly penalizes a hollow torus more than a solid torus.

**Milestone 3 (Midterm):** Working end-to-end prototype: recursive decomposition loop + plane split + concavity termination. Produces valid convex components for a small mesh (Stanford bunny, mug, hand). Each output mesh passes `PMP::is_outward_oriented()` and `PMP::does_self_intersect()`.

### Stage 4: MCTS Cut-Plane Selection (Weeks 7-8, 70h)

**What it does:** Implement the Monte Carlo Tree Search loop for selecting cutting planes. This is the most algorithmically novel stage and the main differentiator from the stalled PR #3302.

**Key work:**
- Implement candidate plane generation: 3 principal-axis-aligned planes + 3 reflex-edge-derived planes + random perturbations
- Implement MCTS rollout: for each candidate, simulate `mcts_max_depth` splits using fast greedy sub-selection, accumulate expected concavity sum, return best-scoring plane
- Implement the split: `PMP::split(component, best_plane)` then extract two child sub-meshes from the split face property map
- Expose parameters: `mcts_iterations`, `mcts_max_depth`, `mcts_node_budget`, plus a `GreedyTag` fallback for users who want faster (lower quality) cuts

**Milestone 4:** MCTS selection produces fewer components than greedy selection on at least 3 test cases (Stanford bunny, PartNet-Mobility armchair, Thingi10K stress mesh). Runtime within 2x of greedy for default parameters.

### Stage 5: Merge Postprocessing and Performance (Weeks 9-10, 50h)

**What it does:** Add the merge step that reduces component count while respecting the concavity threshold, and make the performance profile acceptable for CGAL integration.

**Key work:**
- Implement merge: build an adjacency graph over components; greedily merge adjacent pair (A, B) if concavity of the merged result is still within threshold; iterate until no merges are possible
- Cache `AABB_tree` objects per component across repeated Hausdorff queries. An AABB tree is a hierarchical bounding box structure that accelerates spatial queries. Building one takes O(n log n) time. The stalled PR #3302 very likely rebuilt this tree from scratch on every concavity evaluation, which would be the dominant cost at scale. Caching it per component eliminates that.
- Profile against CoACD reference on 5 meshes; address any remaining hot paths
- Add `Parallel_tag` support where PMP primitives allow it (Hausdorff distance supports TBB parallelism)

**Milestone 5:** Full pipeline on Stanford bunny (approximately 70K triangles) completes in under 60 seconds with default parameters. Component count after merge is less than or equal to component count before merge for all test cases.

### Stage 6: Benchmarks, Documentation, Examples (Weeks 11-12, 60h)

**What it does:** Produce the benchmark harness, CGAL-style documentation, and tutorial examples. These are the artifacts that determine whether the code gets merged.

**Key work:**

*Benchmarks:*
- Dataset 1: Thingi10K subset (50 meshes chosen for pathological properties: self-intersections, non-manifold edges, degenerate triangles) -- robustness test
- Dataset 2: PartNet-Mobility subset (20 articulated objects) -- quality test on the paper's target domain
- Dataset 3: V-HACD benchmark meshes -- classic baseline comparison
- Metrics: component count, total runtime, per-component max Hausdorff distance, collision-preservation proxy (probe-point test)
- Baselines: CoACD reference output, V-HACD output, CGAL exact decomposition on a small curated subset

*Documentation:*
- User Manual section following CGAL's Doxygen + LaTeX pattern
- Named parameter documentation for every exposed knob
- At least two figures: algorithm flow diagram, quality comparison on a representative mesh

*Example programs:*
- `acd_basic.cpp`: load mesh from file, decompose, write parts to file
- `acd_benchmark.cpp`: batch run with timing and quality metrics

**Milestone 6:** Benchmark scripts run end-to-end on all three datasets. Documentation compiles cleanly. Example programs produce correct output and pass mentor review.

---

## Risks and Scope Reduction

| Risk | Mitigation |
|---|---|
| Non-manifold input breaks PMP split/clip | Preprocessing repair step using `PMP::stitch_borders` and self-intersection removal; warn on failure with specific error message |
| MCTS too slow for large meshes at default settings | Reduce default `mcts_iterations` based on profiling; offer `GreedyTag` as a first-class option; document the quality/speed tradeoff |
| `refine_with_plane` not available on user's CGAL version | Gate on CGAL version macro; fall back to split+clip for CGAL < 6.1 |
| Performance still unacceptable after AABB caching | Profile further; consider using a looser Hausdorff error bound during MCTS simulation, reserving the tight bound for final accepted components only |
| Merge postprocessing misclassifies adjacent components | Fall back to no-merge output with a warning; merged output is a quality improvement, not a correctness requirement |
| PartNet-Mobility download/licensing for benchmarks | Use publicly available SAPIEN assets; alternatively use the V-HACD benchmark set which is freely available |

**Reduction order if needed:** stretch deliverables first, then benchmarks, then merge step, then MCTS (fall back to greedy). The minimum definition of success is a working greedy recursive plane decomposition with the collision-aware concavity metric, tested and documented.

---

## Project Plan and Timeline

### Pre-Application Work (Already Completed)

Before writing this proposal, I did the following:

1. **Cloned and built CoACD from source** (`github.com/SarahWeiii/CoACD`), ran the examples on several meshes with different threshold values, and recorded the parameter semantics (`-t` threshold, `-mi` MCTS iterations, `-md` depth, `-mn` node budget). This gives me the behavioral ground truth I will use for validation throughout the project.

2. **Read the full SIGGRAPH 2022 CoACD paper** (arxiv 2205.02961). I worked through both the collision-aware concavity metric derivation (Sections 3.1 and 3.2) and the MCTS formulation (Section 3.3), including the efficient concavity approximation using volume difference.

3. **Studied the stalled CGAL PR #3302 and Discussion #8780** on GitHub to understand what the prior attempt implemented, what reviewers flagged, and where the performance bottleneck was. The performance concern was explicit: reviewers wanted faster concavity computation. My design addresses this directly with AABB caching and the volume-based interior surrogate.

4. **Read CGAL's PMP documentation** for `split`, `clip`, `refine_with_plane`, `bounded_error_symmetric_Hausdorff_distance`, `volume`, and `convex_hull_3`, and verified that these APIs are present in CGAL 6.1 and map to the algorithm stages as described in this proposal.

5. **Wrote a preliminary API design sketch** mapping each CoACD algorithm stage to CGAL primitives, including function signatures, template parameters, and named parameter interface, available at github.com/bandaru6/gsoc-cgal-acd.

6. **Used CGAL's AABB_tree** in my Virtual Driver Evaluation System project for spatial proximity queries in the simulation evaluation pipeline, which gave me hands-on familiarity with the CGAL build system, the AABB_tree API, and common performance pitfalls (specifically, tree rebuild cost).

All pre-application code is public at: **github.com/bandaru6/gsoc-cgal-acd**

### Community Bonding (May 8 - June 1, not counted in 350h)

- Sync with mentors on: preferred package location (new package vs. PMP vs. Surface_mesh_segmentation), must-have deliverables for merge acceptance, dependency constraints (TBB ok? External libs?), and any guidance on aligning with or learning from PR #3302
- Identify the agreed test mesh corpus (confirm PartNet-Mobility licensing situation with mentors)
- Land at least one small CGAL contribution: a documentation fix, a missing test, or a minor compiler warning fix to demonstrate I can navigate the CGAL contribution workflow
- Set up CI: CMake configuration for tests, clang-format/clang-tidy integration
- **Milestone:** Mentor alignment confirmed, small CGAL contribution in review, CI running locally

**Communication plan:** Weekly sync with mentors (email or video), mid-week async updates via GitHub issues or PR comments. I will open PRs per phase rather than one large PR at the end so reviewers can catch problems early.

### Phase Timeline Summary

| Phase | Weeks | Hours | Key Deliverable | Milestone |
|---|---|---|---|---|
| Community Bonding | Pre-coding | not counted | Mentor sync, CI, small CGAL PR | Small contribution in review |
| 1: Foundation | 1-2 | 50h | API design + CoACD reproduced | Header sketch + 5 test meshes |
| 2: Core structures | 3-4 | 60h | ComponentQueue + hull gen | Unit tests passing |
| 3: Concavity metric | 5-6 | 70h | End-to-end prototype | Working decomposition (midterm) |
| 4: MCTS | 7-8 | 70h | Full cut-plane search | MCTS beats greedy on 3 meshes |
| 5: Merge + perf | 9-10 | 50h | Merge step + AABB caching | Bunny under 60s |
| 6: Benchmarks + docs | 11-12 | 60h | 3-dataset benchmark + user manual | Docs compile, benchmarks run |
| Buffer | Rolling | 40h | Risk mitigation | Per phase as needed |
| **Total** | **12 weeks** | **350h** | **Merge-ready implementation** | **All core milestones** |

---

## Performance Evaluation

Exact numerical targets will be confirmed with mentors once baseline measurements are established on the agreed test corpus. I am deliberately not citing numbers I have not measured.

| Metric | Definition | Target |
|---|---|---|
| Component count | Number of output convex parts at threshold 0.05 | Within 2x of CoACD reference output |
| Hausdorff quality | Max per-component `bounded_error_symmetric_Hausdorff_distance` (component vs hull) at the given threshold | 100% of components satisfy threshold |
| Collision preservation | Probe-point test: fraction of points inside original mesh that are also inside union of hulls | >= 95% on PartNet-Mobility subset |
| Runtime | Total wall time on Stanford bunny (approx. 70K triangles), default parameters | Under 60 seconds |
| Robustness | Fraction of Thingi10K subset meshes that complete without crash | >= 90% (remainder: warn, return best-effort output) |
| Merge reduction | Component count after merge divided by component count before merge | <= 1.0 (merge only reduces count) |

**Baselines:**
- CoACD reference output (ground truth behavior, must match qualitatively)
- V-HACD output (classic baseline, expect CoACD-style to outperform on collision-preservation)
- CGAL exact `Convex_decomposition_3` on a small curated subset (to illustrate the regime difference)

---

## Technical Skills

**C++:** Three years of production and research use. I implemented core C++ simulation components in my Virtual Driver Evaluation System (a large-scale autonomous driving evaluation pipeline with a trajectory rollout engine, fault-tolerant distributed processing, replay support, and CI-guarded regression testing) and in my BLENDER Lab research (counterfactual simulation pipelines for autonomous agent evaluation). Both projects required navigating large C++ codebases, managing memory carefully, and producing correct, reproducible outputs at scale. I have already read through the relevant CGAL source files (PMP split/clip headers, AABB_tree implementation) as part of pre-application work.

**Geometry and spatial data structures:** I have worked with CGAL's `AABB_tree` in my Virtual Driver Evaluation System for spatial proximity queries in the simulation evaluation pipeline. An AABB tree (Axis-Aligned Bounding Box tree) is a hierarchical data structure that groups geometry into nested bounding boxes, which lets you quickly rule out large portions of the scene that cannot possibly intersect a query. Working with it in a real project gave me hands-on experience with the CGAL build system and the specific performance pitfall (tree rebuild cost) that is directly relevant to what killed PR #3302.

**Statistics and numerical methods:** My Statistics degree is not just coursework. I use it to reason about metric design, sampling strategies, and convergence. When the paper says "approximate symmetric Hausdorff distance with bounded error," I think about what the sample size implies for the error guarantee and where that error propagates downstream. The MCTS rollout is a Monte Carlo estimator, and thinking about its variance and bias comes naturally from my background.

**Python:** Strong, including NumPy, scipy.optimize, and matplotlib for benchmarking pipelines and result visualization, directly applicable to the benchmark harness in Phase 6.

**Build systems and CI:** CMake (used in all my C++ projects), GitHub Actions CI/CD (used at Google, OTCR, and in pre-application work for this proposal).

**For this project specifically, already completed:**
- Built CoACD from source; ran all examples; recorded parameter semantics
- Read stalled PR #3302 and Discussion #8780; understood the performance failure mode
- Verified CGAL PMP API availability in CGAL 6.1 for all required functions
- Preliminary API design sketch: github.com/bandaru6/gsoc-cgal-acd

---

## Why I Am Interested in This Project

The gap between simulation and reality is something I think about constantly. At BLENDER Lab, I build evaluation infrastructure that measures how well simulated agent behavior matches real-world outcomes. At the Virtual Driver Evaluation System, I implemented C++ components that run thousands of simulation scenarios and measure trajectory fidelity. The core question in both projects is: does the simulation faithfully represent what would actually happen? That is not a trivial question. It requires thinking carefully about which simplifications preserve the behavior you care about and which ones introduce errors that matter.

Approximate convex decomposition is a specific, concrete version of that question for 3D geometry. The 2022 CoACD paper makes a distinction I find genuinely interesting: "collision-faithful" is different from "geometrically faithful." A convex hull might approximate the surface well but still fill in a groove that objects could physically enter. That filled groove changes how things collide, which is the whole point of the proxy. The paper's concavity metric is designed to catch that, and building that metric correctly inside CGAL is the kind of problem that rewards thinking carefully about what you are actually trying to measure.

CGAL is the library where computational geometry research becomes production infrastructure. Contributing to CGAL means building something that reaches every robotics and simulation pipeline that already uses CGAL for mesh processing. The ACD project has a clear demand signal (Discussion #8780, a prior failed attempt), a well-specified recent method (CoACD, SIGGRAPH 2022), and a concrete explanation for why the last attempt failed. That combination is exactly the situation where a focused GSoC contribution can close a real gap.

**Why my background fits specifically**

This project sits at the intersection of three things I already work on:

1. **C++ simulation systems** (Virtual Driver Evaluation System, BLENDER Lab): I build C++ systems that must be correct, performant, and testable at scale. The engineering discipline around CI-guarded regression testing, replay support, and fault-tolerant execution maps directly to what CGAL expects from a merge-ready contribution.

2. **Statistical metrics and sampling** (Statistics degree, coursework, practice): The concavity metric is a sampling-based approximation with an error bound. When I read the paper I am thinking about the sample size, the error guarantee, and where that error matters downstream. That is not something I have to learn for this project.

3. **Production integration work** (Google GCP pipeline, OTCR Django dashboard): I have built things that other people use and maintain. I understand the difference between "working code" and "production-quality, documented, tested, maintainable code."

---

## Pre-Application Work Summary

To be explicit about what I did before submitting this proposal:

1. Cloned and built CoACD from source; ran examples; recorded baseline behavior
2. Read the full TOG 2022 paper including the concavity metric derivation and the MCTS formulation
3. Read CGAL's stalled PR #3302 and Discussion #8780
4. Verified all required CGAL APIs in CGAL 6.1 documentation
5. Used CGAL's AABB_tree in the Virtual Driver Evaluation System (spatial proximity queries)
6. Wrote preliminary API design sketch at github.com/bandaru6/gsoc-cgal-acd

---

## Open Source Experience

Before submitting this proposal I read and navigated the following CGAL source files: `Polygon_mesh_processing/include/CGAL/Polygon_mesh_processing/distance.h`, the PMP corefinement headers for `split`, `clip`, and `refine_with_plane`, and the AABB_tree user manual and source. I also studied PR #3302 to understand the reviewer feedback and performance concerns, and Discussion #8780 to understand the demand signal from the community.

I intend to have a small CGAL contribution (documentation fix or minor bug) already in review before community bonding starts. My goal is to be a contributor to CGAL after this project, not just a GSoC student. The natural extensions of this work are: benchmarking on larger datasets and publishing results, extending to other concavity metrics (exact Hausdorff rather than bounded-error) for higher-quality applications, and integrating the decomposition into downstream CGAL workflows like PMP self-intersection repair pipelines.

---

## Background and Education

- **University:** University of Illinois Urbana-Champaign
- **Major:** B.S. Computer Science + B.S. Statistics (Dual Degree), Minor in Mathematics and Economics
- **Year:** Sophomore (2 years completed by summer 2026)
- **GPA:** 3.83 / 4.0
- **Relevant coursework:** Computational Linear Algebra, Statistical Computing, Applied Machine Learning, Algorithms, Data Structures in C++, Computer Architecture, Probability Theory, Calculus III, Discrete Structures

**Research:**
- **BLENDER Lab @ UIUC** (Jan 2026 - Present): Building simulation evaluation infrastructure for autonomous agents. Designing counterfactual simulation pipelines for causal inference and evaluation metrics that measure sim-to-real fidelity. Both this and the ACD project ask the same underlying question: does a simplified representation faithfully capture the behavior of the original?
- **CreateLab @ UIUC** (May-Aug 2025): Automated multimodal data-science workflows; evaluated LLM-based agents for accuracy and runtime in sandboxed pipelines.

**Industry:**
- **Google** (Aug 2025 - Present): Architecting and deploying distributed data pipelines on GCP using FastAPI, Pub/Sub, and Kubernetes for Google's Government Affairs team.
- **Impacter AI** (May-Aug 2025): Backend features for a cloud-native ML platform; Docker, Terraform, AWS CI/CD.
- **OTCR @ UIUC** (Jan-May 2025): Secure Django/PostgreSQL dashboard for 100+ users with GitHub Actions CI/CD.
- **SAR Tech LLC** (Jan-Dec 2024): Python NLP/ETL pipelines; FastAPI microservice with Docker on AWS.

**Projects:**
- **Virtual Driver Evaluation System** (Jan 2026 - Present): Scalable simulation pipeline for autonomous driving evaluation with core C++ simulation components, fault-tolerant distributed processing, and replay support. The C++ and simulation engineering here maps directly to CGAL contribution work.
- **ML Compiler Optimization Benchmark** (Mar 2026 - Present): PyTorch -> ONNX -> Apache TVM; graph lowering, operator fusion, latency benchmarking.

---

## GSoC Experience

I have not participated in a previous Google Summer of Code. This is my only GSoC application this cycle. I want to give this project the full attention it deserves and not split my focus.

**Why CGAL specifically:**

CGAL is the library that computational geometry research becomes. When an algorithm matures from a paper into something developers use in production robotics and simulation pipelines, it often ends up in CGAL. Contributing here means building infrastructure with a long useful life that reaches a broad community of practitioners. The ACD project has a clear demand signal (multiple open issues and discussions), a prior failed attempt that shows the community wants it but has not been able to land it, and a recent peer-reviewed method (CoACD, SIGGRAPH 2022) that provides a well-specified algorithm to implement. That combination of real demand, specified method, and a concrete prior failure to learn from is exactly the situation where a focused GSoC project can make a lasting contribution.

---

## Summer Plans

- **Location:** Fremont, CA (summer 2026)
- **Availability:** 30 hours per week consistently throughout the coding period. The 350-hour scope maps cleanly to 12 weeks at roughly 29 hours per week with the 40-hour buffer.
- **Conflicts:** No summer classes. One 3-4 day family trip to be scheduled outside of key milestones (midterm evaluation week and final submission week). I will communicate all scheduling constraints to mentors at the start of community bonding.
- I will provide weekly progress updates and share intermediate code early. The project is structured so each phase produces a standalone usable artifact, meaning partial progress is always useful.

---

## Coding Period

I prefer the standard 12-week coding period. If the mentor prefers the extended timeline (up to 22 weeks at reduced hours), I am equally comfortable and would use the additional time for expanded benchmarking and the AABB tree caching stretch deliverable. I expect to iterate on scope and implementation details based on mentor feedback throughout. The phased design ensures any scope adjustment does not break the overall pipeline.

---

## In Two Sentences, Why Should You Take Me?

I have already built CoACD from source, read the stalled PR to understand exactly why it failed, verified that every algorithm stage maps to a CGAL primitive, and written a preliminary API sketch, so I am not proposing to learn what approximate convex decomposition is but rather to spend 350 hours making it production-quality inside CGAL. My Statistics degree means I will treat the concavity metric not as a formula to transcribe but as a sampling-based estimator with a bounded error guarantee, and my C++ simulation work means I have already built the kind of correct, testable, CI-guarded system that CGAL's merge bar requires.

---

## Annotated Bibliography

**Primary:**
- Wei et al., "Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search," ACM TOG / SIGGRAPH 2022. arxiv.org/abs/2205.02961. The definitive reference; this proposal implements this method.
- CoACD reference implementation: github.com/SarahWeiii/CoACD. Used as behavioral ground truth for validation.

**CGAL sources:**
- CGAL 6.1.1 Polygon Mesh Processing documentation (distance functions, corefinement/split/clip, self-intersections). Verified API availability for all functions cited in this proposal.
- CGAL 6.1.1 Convex_hull_3 User Manual.
- CGAL 6.1.1 Convex_decomposition_3 User Manual (exact decomposition, contrasted with this project).
- CGAL PR #3302 and Discussion #8780 (prior ACD attempt and demand signal).
- CGAL 6.1 release notes (new/optimized plane clip/split and refine_with_plane).

**Datasets:**
- Thingi10K: Zhou et al., "Thingi10K: A Dataset of 10,000 3D-Printing Models," arxiv 2016. Real-world 3D-printing pathologies; used for robustness evaluation.
- PartNet-Mobility / SAPIEN: used in CoACD paper evaluation; articulated objects with functional cavities.
- V-HACD benchmark: classic ACD evaluation set; used as baseline comparison.

**Prior ACD work:**
- Mamou & Ghorbel, "A simple and efficient approach for 3D mesh approximate convex decomposition," ICIP 2009. Implemented in stalled PR #3302; this proposal uses the more recent CoACD method instead.
- V-HACD library (archived/deprecated): BSD-3. Classic baseline.
