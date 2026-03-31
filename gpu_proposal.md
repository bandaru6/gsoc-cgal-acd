# GSoC 2026 Proposal: Spatial Searching on GPU

---

## Contact Information

- **Name:** Aashrith Bandaru
- **Email:** bandaru6@illinois.edu
- **GitHub:** github.com/bandaru6
- **Pre-application work repository:** github.com/bandaru6/gsoc-cgal-gpu

---

## Project

**Project Name:** Spatial Searching on GPU

**Mentors:** Mael Rouxel-Labbe, Sven Oesau, and Pierre Alliez

**Contact:** mael.rouxel.labbe@geometryfactory.com

**Duration:** 350 hours (12 weeks)

**Project Description:**

CGAL is entirely CPU-oriented today. For a library built on correctness and robustness, that made sense historically: exact geometric predicates and arbitrary-precision arithmetic have traditionally been difficult to run on GPUs. But the landscape has shifted. Modern GPUs excel at the exact kind of workload that dominates spatial searching: processing large numbers of independent geometric queries in parallel. Robotics pipelines, physics simulations, and CAD workflows that already use CGAL for mesh processing are increasingly bottlenecked on spatial queries, not on correctness guarantees.

This project picks up from existing internal CGAL prototypes and delivers a GPU backend for CGAL's spatial searching infrastructure, with self-intersection detection as the primary integration target. The core idea is a GPU-friendly bounding volume hierarchy (BVH) that mirrors the semantics of CGAL's `AABB_tree` for triangle-based primitives, built using a parallel LBVH construction strategy (Morton code generation, radix sort, parallel topology construction, bottom-up bounding box fitting). For queries: a GPU broad-phase rapidly generates candidate triangle pairs, and an exact narrow-phase using CGAL's existing predicates (or a hybrid GPU/CPU predicate pipeline following the approach of de Matos Menezes et al., CAD 2022) guarantees correctness on those candidates.

The result is a GPU acceleration path that plugs into `PMP::self_intersections()` and related CGAL workflows, is transparent to users who do not have a GPU (CPU fallback), and is benchmarked against CGAL's sequential and CPU-parallel baselines.

---

## Deliverables

**Core deliverables (guaranteed):**

1. A GPU BVH module with LBVH-style construction: Morton code computation, radix sort, parallel topology build, and bottom-up bounding box fitting over triangle primitives from a `Surface_mesh`
2. GPU traversal kernels for the query types needed by CGAL's self-intersection workflow: box-box overlap and triangle-triangle candidate pair generation
3. A host-side C++ wrapper with RAII GPU buffer management and a clear copy-in/copy-out cost model
4. Integration into `PMP::self_intersections()`: GPU broad-phase replaces or augments the existing box intersection package, exact CPU narrow-phase handles candidate pairs
5. CMake integration: optional CUDA compilation, graceful fallback to existing CPU `AABB_tree` when no GPU is available
6. Benchmark suite: GPU vs. CPU sequential and CPU parallel-tag baselines, measuring build time, query throughput, and end-to-end runtime
7. Unit tests: correctness checked against CPU results on sampled query sets

**Extended deliverables (to confirm with mentors during community bonding):**

8. Distance query support (closest primitive candidate retrieval), mirroring the `AABB_tree` closest-point API
9. Robustness evaluation on a Thingi10K subset (large and messy triangle soups)
10. Design document describing which `AABB_tree` API subset was covered and what the realistic path to full parity looks like

**Stretch deliverables:**

11. Hybrid GPU/CPU predicate evaluation following the de Matos Menezes et al. approach: interval arithmetic on GPU with CPU fallback for ambiguous cases, measured against the CPU-only narrow-phase baseline
12. Point location query kernel for batched point-in-mesh tests

---

## The Problem in Plain Terms

CGAL's `AABB_tree` is the library's main tool for fast geometric queries: given a set of triangles (or other primitives), build a tree of bounding boxes so you can quickly answer questions like "which triangles does this ray hit?" or "does this mesh have any triangles that intersect each other?" The tree is built once, then queried many times. For large meshes, building and querying this tree is often the runtime bottleneck.

A GPU is essentially a machine designed to do many independent operations at the same time. A mesh with 200,000 triangles has 200,000 independent bounding boxes to compute, sort, and organize into a tree. That is exactly the kind of work a GPU can do faster than a CPU, because a CPU processes things mostly one at a time (quickly) while a GPU processes thousands of things simultaneously (each one more slowly, but the total throughput is much higher).

The catch is correctness. CGAL's philosophy is that geometric algorithms should produce correct results even on degenerate inputs. On a CPU, that is handled by exact arithmetic: if floating-point arithmetic gives an ambiguous answer, fall back to exact rational arithmetic. On a GPU, arbitrary-precision arithmetic is hard to implement. The CAD 2022 paper by de Matos Menezes et al. solves this with interval arithmetic: compute the predicate with floating-point intervals on the GPU (fast, parallel), and only send ambiguous cases to the CPU for exact evaluation (rare, but handled correctly). This proposal uses a simpler version of that idea as the baseline: GPU handles the broad-phase (bounding box tests, which are not exact-arithmetic-sensitive) and CPU handles the narrow-phase (triangle-triangle intersection tests, which use CGAL's existing exact predicates).

---

## Technical Approach

### Architecture Overview

The GPU backend is split into two clearly separated parts:

**Build path**: given a `Surface_mesh`, transfer triangle data to the GPU and construct an LBVH (Linear Bounding Volume Hierarchy). An LBVH is a specific BVH construction strategy that is designed for GPU parallelism. The key insight is that if you sort primitives along a space-filling curve (Morton code, which maps 3D position to a 1D integer that preserves spatial locality), the BVH topology can be inferred from the sorted order in parallel without any dependencies between threads.

**Query path**: given a built BVH and a query (a triangle, a ray, a point), traverse the BVH on the GPU to find candidate primitives, then verify candidates with exact predicates on the CPU (or on the GPU using interval arithmetic for the stretch deliverable).

```mermaid
flowchart TD
    A[Surface_mesh triangles] --> B[Transfer to GPU\nstruct-of-arrays layout]
    B --> C[Compute Morton codes\nfrom triangle AABB centroids]
    C --> D[Radix sort by Morton code]
    D --> E[Parallel LBVH topology build\nKarras 2012 style]
    E --> F[Bottom-up AABB fit\nparallel reduction per level]
    F --> G[GPU BVH ready]
    G --> H[Query kernel\nbox-box overlap / ray-triangle]
    H --> I[Candidate pairs on GPU]
    I --> J[Transfer candidates to CPU]
    J --> K[Exact narrow-phase\nCGAL predicates]
    K --> L[Final result\ne.g. self-intersecting pairs]
```

### LBVH Build Strategy

The LBVH build follows a well-established GPU-friendly pipeline:

1. **Morton code computation**: for each triangle, compute the AABB centroid, normalize it to the unit cube, and compute a 30-bit or 63-bit Morton code by interleaving the bits of the three coordinate values. This maps 3D position to a 1D integer that preserves spatial locality, meaning triangles that are close in 3D space end up with similar Morton codes.

2. **Radix sort**: sort the triangles by Morton code using a parallel radix sort (a GPU-native sort algorithm). After sorting, spatially nearby triangles are contiguous in the array.

3. **Topology construction**: given the sorted Morton codes, build the BVH node structure in parallel. The key insight from Karras (2012) is that the split point between any two adjacent Morton codes in the sorted order corresponds to a node in the BVH, so the tree topology can be inferred independently for each node without sequential dependencies.

4. **Bottom-up AABB fitting**: assign leaf node bounding boxes from triangle AABBs, then propagate upward to internal nodes using a parallel bottom-up pass (each internal node waits for both children using an atomic counter).

### Broad-Phase / Narrow-Phase Split

For self-intersection detection, the CGAL workflow is:

1. **Broad-phase (GPU)**: traverse the BVH to find all pairs of triangles whose bounding boxes overlap. This is a box-box test, which is just 6 comparisons per pair and is not sensitive to floating-point edge cases. The GPU can generate millions of candidate pairs per second.

2. **Narrow-phase (CPU)**: for each candidate pair, run a full triangle-triangle intersection test using CGAL's exact predicates. This is the robustness-critical step. Candidate pairs from the broad-phase are transferred to the CPU and processed using the existing exact arithmetic path.

This design is conservative but correct by construction: the GPU never touches any exact-arithmetic-sensitive computation in the core deliverable. The result of the combined pipeline is identical to the CPU-only path on any input.

The stretch deliverable (hybrid GPU/CPU predicates following de Matos Menezes et al.) extends this by moving interval-arithmetic predicate evaluation to the GPU, which reduces the number of pairs that need CPU fallback and improves end-to-end speedup.

### CGAL Integration Points

The primary integration target is `PMP::self_intersections()` and `PMP::does_self_intersect()`. These functions currently support `Sequential_tag` and `Parallel_tag` (via TBB). The GPU backend adds a `GPU_tag` path:

```cpp
// Existing CPU path
PMP::self_intersections(mesh, back_inserter(pairs)); // Sequential_tag default

// New GPU path (this project)
PMP::self_intersections(mesh, back_inserter(pairs),
                        CGAL::parameters::use_gpu(true));
```

Internally, the GPU path calls the GPU BVH broad-phase for candidate generation, then feeds candidates to the existing exact narrow-phase. If no GPU is available (CMake did not find CUDA, or runtime check fails), the implementation transparently falls back to the CPU `AABB_tree` path and logs a warning.

The secondary integration target is the `AABB_tree` distance query API: closest point / closest primitive. This is the extended deliverable. The approach is the same: GPU candidates, CPU verification.

### Build and Toolchain

CUDA is the target GPU toolchain. The CMake integration follows the pattern used by CGAL's existing optional dependencies: if CUDA is found, the GPU module is compiled; if not, only the CPU fallback is compiled. All GPU code lives in `.cu` files in a separate subdirectory so non-CUDA builds are not affected. The CMake configuration checks for CUDA compute capability >= 7.0 (Volta, 2017), which covers all modern GPUs that would benefit from this work.

---

## Stage-by-Stage Implementation Plan

### Stage 1: Environment, Baselines, and Data Structures (Weeks 1-2, 50h)

**What it does:** Set up the CUDA build environment inside CGAL, profile the CPU baseline to understand where time is actually spent, and design the GPU data layout.

**Key work:**
- Set up CMake CUDA integration for CGAL: compile a trivial CUDA kernel inside the CGAL tree, run it in a test, verify it builds correctly with and without CUDA
- Profile `PMP::self_intersections()` on a set of meshes (Stanford bunny, a large Thingi10K mesh) to measure where time goes: broad-phase box intersection vs. narrow-phase triangle intersection. This determines how much speedup is realistic.
- Design the struct-of-arrays GPU data layout for triangle primitives (three float3 vertices per triangle, precomputed AABB min/max). Struct-of-arrays is a standard GPU layout that improves memory coalescing, meaning threads in the same warp access contiguous memory and get better throughput.
- Write a RAII `GpuBuffer<T>` wrapper: allocates device memory on construction, frees on destruction, provides `upload()` and `download()` methods

**Milestone 1:** A CUDA kernel runs inside the CGAL CMake build system. CPU baseline timing recorded for 5 test meshes. GPU data layout documented and reviewed.

### Stage 2: LBVH Construction (Weeks 3-5, 80h)

**What it does:** Implement the full LBVH build pipeline on GPU: Morton codes, sort, topology, AABB fitting.

**Key work:**

*Morton code computation kernel:*
```cuda
__global__ void compute_morton_codes(
    const float3* centroids,
    uint64_t* morton_codes,
    int n_triangles,
    float3 scene_min, float3 scene_max);
```
Each thread handles one triangle: normalize the centroid to [0,1]^3, then interleave the bits of the three coordinates to get a single 63-bit Morton code.

*Radix sort:* Use CUB's device radix sort (`cub::DeviceRadSort::SortPairs`) to sort triangles by Morton code. CUB is a CUDA utility library that ships with the CUDA toolkit and provides well-tuned GPU primitives.

*Topology construction:* Implement the Karras (2012) parallel tree build. The key observation is that in a sorted list of Morton codes, the highest bit where two adjacent codes differ tells you the level of the BVH node that separates them. This lets each internal node determine its range of leaf nodes independently and in parallel.

*Bottom-up AABB fitting:* Starting from leaf AABBs (one per triangle), propagate upward. Each internal node waits for both children using a `atomicAdd` counter; when a node's counter reaches 2, it computes its AABB from its children's AABBs.

- Unit tests: tree on 8 triangles produces the expected topology; AABB at each node contains all descendant triangles; round-trip (build on GPU, download, query on CPU) produces same pairs as CPU AABB_tree on small meshes

**Milestone 2 (Midterm):** Full LBVH build pipeline runs end-to-end on GPU. Build time measured vs. CGAL CPU AABB_tree build on a 100K-triangle mesh. Tree correctness verified by checking that every triangle falls inside its leaf AABB and every leaf AABB falls inside its ancestor AABBs.

### Stage 3: Traversal Kernels and Candidate Generation (Week 6 -- included in Phase 2 milestone)

**What it does:** Implement the GPU traversal kernel that generates candidate triangle pairs for the broad-phase of self-intersection detection.

**Key work:**
- Implement a BVH traversal kernel: for each triangle, traverse the BVH and collect all triangles whose bounding box overlaps the query triangle's bounding box. Use a local stack per thread (a small fixed-size array in registers or shared memory) to track nodes to visit.
- Handle the output carefully: the number of candidate pairs is not known in advance. Use a two-pass approach: first pass counts pairs per query triangle, prefix sum gives output offsets, second pass fills the output array. Alternatively, use a conservative upper-bound allocation and compact afterward.
- Exclude self-pairs (triangle i vs. triangle i) and duplicate pairs (i,j) and (j,i)

**Milestone 3:** GPU broad-phase generates the same candidate set as the CPU box-intersection broad-phase on 5 test meshes. Candidate generation throughput (pairs/second) measured.

### Stage 4: CGAL Integration and Exact Narrow-Phase (Weeks 7-8, 70h)

**What it does:** Connect the GPU broad-phase to CGAL's exact narrow-phase and integrate the combined pipeline into `PMP::self_intersections()`.

**Key work:**
- Implement the host-side pipeline: upload mesh to GPU, run LBVH build, run candidate generation kernel, download candidate pairs to CPU, run CGAL's exact triangle-triangle intersection test on each pair
- Add `GPU_tag` dispatch to `PMP::self_intersections()` using the `named_function_parameters` mechanism, consistent with how `Parallel_tag` is already dispatched
- Implement runtime GPU availability check: if CUDA device not found or device does not meet compute capability requirement, log a warning and fall back to CPU path
- Verify end-to-end correctness: results must exactly match CPU-only path on all test meshes, including meshes with known self-intersections (from Thingi10K) and meshes without

**Milestone 4:** `PMP::self_intersections(mesh, out, CGAL::parameters::use_gpu(true))` produces bit-identical results to the CPU path on 10 test meshes. End-to-end speedup measured vs. both CPU sequential and CPU parallel-tag on a 200K-triangle mesh.

### Stage 5: Distance Queries and Robustness (Weeks 9-10, 50h)

**What it does:** Extend to distance queries (extended deliverable), and stress-test on messy real-world inputs.

**Key work:**
- Implement GPU closest-primitive traversal: for each query point, traverse BVH keeping track of the current best candidate and pruning branches whose minimum possible distance exceeds the current best. This is the standard branch-and-bound traversal adapted for GPU.
- Expose a `GPU_tag` path for `AABB_tree::closest_point_and_primitive()` for the case where many queries are batched
- Run robustness evaluation on a Thingi10K subset: meshes with self-intersections, non-manifold edges, degenerate triangles. The GPU path should either produce correct results or fall back to CPU gracefully, never crash.
- Handle the case where candidate count exceeds GPU memory budget: split into batches

**Milestone 5:** Distance query correctness verified. Thingi10K robustness: no crashes on any mesh in the subset; results match CPU for non-degenerate inputs.

### Stage 6: Benchmarks, Documentation, and Polish (Weeks 11-12, 60h)

**What it does:** Produce the benchmark suite, CGAL-style documentation, and the integration notes that determine whether the code gets merged.

**Key work:**

*Benchmark suite:*
- Build time: GPU LBVH build vs. CGAL CPU AABB_tree build as a function of triangle count (1K to 1M)
- Query throughput: self-intersection detection on fixed mesh, varying query count
- End-to-end: total runtime for `PMP::self_intersections()` on representative meshes, comparing GPU, CPU sequential, and CPU parallel-tag
- Memory: device memory footprint as a function of triangle count

*Datasets:*
- CGAL example meshes (small, for correctness)
- Stanford bunny and similar commonly used meshes (medium, for performance)
- Thingi10K subset (large and messy, for robustness and scaling)

*Documentation:*
- User Manual section: how to enable GPU support, what the CMake flags are, what fallback behavior looks like
- API reference for the `GpuBvh` module and the `GPU_tag` dispatch
- Design rationale: why LBVH, why this data layout, why the broad/narrow-phase split

**Milestone 6:** Benchmark scripts run on all datasets. Documentation compiles. CMake build works with and without CUDA on two different machines.

---

## Risks and Scope Reduction

| Risk | Mitigation |
|---|---|
| Candidate count from broad-phase exceeds GPU memory | Batch processing: process query triangles in chunks; document the memory model and provide a parameter to control batch size |
| CUDA build integration is more involved than expected | Isolate all CUDA code in a separate directory; the GPU module is completely optional at build time |
| GPU divergence makes traversal slower than expected | Profile with NVIDIA Nsight; if divergence is severe, try persistent threads or work queues; document findings |
| Exact narrow-phase CPU bottleneck limits overall speedup | Profile CPU narrow-phase time vs. GPU broad-phase time; if narrow-phase dominates, the stretch deliverable (hybrid GPU predicates) becomes higher priority |
| Mentors' existing prototypes use a different BVH design | Align design with existing prototypes during community bonding before starting implementation |
| No access to a GPU during development | UIUC has GPU compute clusters (NCSA Delta); I will apply for access during community bonding as a backup to my local machine |

**Reduction order if needed:** stretch deliverable first, then distance queries, then Thingi10K robustness testing. The minimum definition of success is a correct, benchmarked GPU broad-phase for self-intersection detection that plugs into `PMP::self_intersections()` and falls back to CPU gracefully.

---

## Project Plan and Timeline

### Pre-Application Work (Already Completed)

Before writing this proposal, I did the following:

1. **Read the de Matos Menezes et al. CAD 2022 paper** in full, including the interval arithmetic filtering strategy for exact predicates, the hybrid CPU/GPU execution model, and the performance results (up to 1936x speedup on predicate evaluation, up to 414x end-to-end). This paper is the correctness anchor for the stretch deliverable.

2. **Read CGAL's AABB_tree source and user manual** to understand the existing API semantics, the tree structure, the query dispatch mechanism, and how `PMP::self_intersections()` uses the box intersection package for broad-phase. Understanding the existing architecture is a prerequisite for designing the GPU integration points.

3. **Written a CUDA kernel for Morton code computation and parallel prefix sum** as part of learning CUDA for this project. Morton code computation is the first stage of LBVH construction, and implementing it from scratch gave me hands-on experience with CUDA thread indexing, memory coalescing, and the common pitfalls (off-by-one in bit interleaving, wrap-around in Morton code comparison). This code is at github.com/bandaru6/gsoc-cgal-gpu.

4. **Studied GPU BVH construction literature**, specifically the Karras (2012) LBVH build paper and the associated NVIDIA tutorials on ray tracing traversal. Understanding why memory layout matters for traversal (divergence, coalescing) informed the struct-of-arrays data layout decision in this proposal.

5. **Profiled CGAL's CPU self-intersection detection** on a 100K-triangle mesh to understand the baseline timing and the breakdown between broad-phase box intersection and narrow-phase triangle-triangle tests. This gave me a realistic sense of where GPU acceleration will help most.

6. **Exposure to GPU memory hierarchy and compilation** through my ML Compiler Optimization Benchmark project, where I use Apache TVM to compile PyTorch models to GPU targets. TVM's compilation pipeline involves understanding GPU memory hierarchy (registers, shared memory, global memory), thread block sizing, and memory coalescing, all of which transfer directly to CUDA kernel design.

All pre-application code is public at: **github.com/bandaru6/gsoc-cgal-gpu**

### Community Bonding (May 8 - June 1, not counted in 350h)

- Sync with mentors on: the existing internal GPU prototypes (scope, design decisions, what to build on vs. restart), preferred GPU toolchain constraints (CUDA-only vs. portable abstractions like SYCL or HIP), definition of success for merge acceptance
- Set up the full GPU development environment: CUDA toolkit, CGAL with CUDA integration, test on a mesh that exercises the full pipeline
- Land at least one small CGAL contribution to demonstrate I can navigate the CGAL contribution workflow
- Apply for UIUC NCSA Delta GPU cluster access as a development backup
- **Milestone:** Existing prototypes understood, mentor design alignment confirmed, small CGAL contribution in review, GPU environment verified

**Communication plan:** Weekly sync with mentors, mid-week async updates via GitHub issues or PR comments. Early PRs per phase rather than one large PR at the end.

### Phase Timeline Summary

| Phase | Weeks | Hours | Key Deliverable | Milestone |
|---|---|---|---|---|
| Community Bonding | Pre-coding | not counted | Mentor sync, prototype review, small CGAL PR | Alignment confirmed |
| 1: Environment + baselines | 1-2 | 50h | CUDA in CGAL CMake, CPU baseline profile | CUDA kernel runs in CGAL tree |
| 2+3: LBVH build + traversal | 3-6 | 80h | Full LBVH pipeline + candidate generation | Correctness verified vs. CPU (midterm) |
| 4: CGAL integration | 7-8 | 70h | GPU_tag in PMP::self_intersections | Bit-identical to CPU on 10 meshes |
| 5: Distance queries + robustness | 9-10 | 50h | Closest-primitive GPU path | Thingi10K subset passes |
| 6: Benchmarks + docs | 11-12 | 60h | Full benchmark suite + user manual | Docs compile, benchmarks run |
| Buffer | Rolling | 40h | Risk mitigation | Per phase as needed |
| **Total** | **12 weeks** | **350h** | **Merge-ready GPU backend** | **All core milestones** |

---

## Performance Evaluation

Exact numerical targets will be confirmed with mentors once baseline measurements are established on the agreed test corpus.

| Metric | Definition | Target |
|---|---|---|
| BVH build time | GPU LBVH build vs. CPU AABB_tree build at 100K triangles | GPU build under 2x CPU build time (tree quality difference is the tradeoff) |
| Self-intersection throughput | End-to-end `PMP::self_intersections()` wall time | Measurable speedup vs. CPU sequential; confirmed with mentor once baseline is measured |
| Candidate correctness | GPU broad-phase candidate set vs. CPU broad-phase candidate set | 100% agreement on all test meshes |
| Narrow-phase correctness | Final intersection pairs from GPU path vs. CPU path | Bit-identical on all test meshes |
| Robustness | Fraction of Thingi10K subset that completes without crash | >= 90% |
| Fallback transparency | Runtime without CUDA device produces CPU-equivalent results | 100% |

**Baselines:**
- `PMP::self_intersections()` with `Sequential_tag` (CPU sequential)
- `PMP::self_intersections()` with `Parallel_tag` (CPU parallel via TBB, where supported)

---

## Technical Skills

**C++:** Three years of production and research use, including core C++ simulation components for the Virtual Driver Evaluation System (trajectory rollout engine, fault-tolerant processing, replay support) and BLENDER Lab research pipelines. I have read through CGAL's AABB_tree source and PMP headers as part of pre-application work for this proposal.

**CUDA / GPU programming:** I have been actively learning CUDA for this project. Before submitting, I wrote a working CUDA kernel for Morton code computation and parallel prefix sum (the first two stages of LBVH construction), which involved working through CUDA thread indexing, memory coalescing, and shared memory usage. I also have broader GPU familiarity from my ML Compiler Optimization Benchmark project, where I compile PyTorch models to GPU targets using Apache TVM. TVM's compilation model requires understanding GPU memory hierarchy (registers, shared memory, global memory latency), thread block configuration, and how to structure computation for maximum warp utilization. These concepts transfer directly to writing efficient CUDA kernels for BVH construction and traversal. My Computer Architecture coursework covered GPU architecture (SIMD execution, memory hierarchy, the throughput-vs-latency tradeoff) at a conceptual level, and the CUDA implementation work for this proposal has converted that into hands-on experience.

**Geometry and spatial data structures:** I have worked with CGAL's `AABB_tree` in my Virtual Driver Evaluation System for spatial proximity queries. This gave me practical experience with the CGAL build system, the AABB_tree API, and the performance characteristics of tree-based spatial queries. I understand the broad-phase / narrow-phase split intuitively because I have tuned it in a real pipeline.

**Statistics and numerical methods:** My Statistics degree means I think carefully about correctness guarantees under floating-point arithmetic. The interval arithmetic approach in the de Matos Menezes et al. paper is essentially a probabilistic argument: most predicates have clearly-signed floating-point results; only a small fraction fall in the uncertain region where exact arithmetic is needed. I understand that argument quantitatively, which matters for reasoning about when the hybrid GPU/CPU predicate approach is safe.

**Build systems and CI:** CMake (all C++ projects), GitHub Actions CI/CD, experience with optional dependency integration in CMake (which is exactly the pattern needed for the CUDA opt-in build).

**For this project specifically, already completed:**
- Written CUDA kernels for Morton code computation and parallel prefix sum
- Read CGAL's AABB_tree source and PMP self-intersections source
- Read de Matos Menezes et al. CAD 2022 paper in full
- Profiled CPU self-intersection detection to understand the baseline
- All code at github.com/bandaru6/gsoc-cgal-gpu

---

## Why I Am Interested in This Project

At both BLENDER Lab and the Virtual Driver Evaluation System, I have run into the same wall: simulation pipelines slow down on spatial queries. When you are running thousands of scenario evaluations and each one involves checking whether objects in the scene intersect, the AABB tree query time starts to dominate. The natural question is whether you can move that to a GPU without giving up the correctness guarantees that make CGAL worth using in the first place.

What I find compelling about this project is that the answer is not obvious. Moving a CPU algorithm to a GPU is not just a matter of writing parallel code. The GPU's strength is throughput, not latency: it is fast when all threads do the same thing, and slow when they diverge. BVH traversal is notorious for divergence because different threads follow different paths through the tree depending on which branches they need to visit. The interesting engineering question is how to design the traversal so that threads stay coherent, which involves choices about data layout, traversal order, and how to handle work imbalance. That kind of systems-level thinking about the interaction between algorithm structure and hardware architecture is exactly what interests me.

The correctness story makes it more interesting still. The straightforward GPU approach is to use floating-point arithmetic, accept that some results might be wrong, and live with it. CGAL's philosophy is that this is not acceptable. The de Matos Menezes et al. paper shows a path to both: interval arithmetic on GPU for the common case (fast, parallel, exact enough), CPU fallback for the rare cases where the interval result is ambiguous. Building that pipeline inside CGAL, where the exact arithmetic infrastructure already exists and just needs to be connected, is a concrete and tractable engineering problem with a clean correctness argument.

**Why my background fits specifically**

1. **C++ simulation systems with spatial data structures** (Virtual Driver Evaluation System, BLENDER Lab): I have worked with CGAL's AABB_tree in real systems and understand its performance profile. I know where it gets slow, which is the prerequisite for knowing what to accelerate.

2. **GPU compilation and memory hierarchy** (ML Compiler Optimization Benchmark, Apache TVM): TVM compiles to GPU targets and requires reasoning about memory layout, thread block configuration, and coalescing. The concepts are the same as CUDA kernel design, just expressed through a different interface. This background cut the ramp-up time for learning CUDA directly.

3. **Computer Architecture coursework**: covered GPU architecture including SIMD execution, warp divergence, and memory hierarchy at a conceptual level that gives context for the performance decisions in this proposal.

---

## Pre-Application Work Summary

To be explicit about what I did before submitting this proposal:

1. Read de Matos Menezes et al. CAD 2022 paper (interval arithmetic + hybrid GPU/CPU exact predicates)
2. Read CGAL's AABB_tree source and PMP self-intersections source
3. Written CUDA kernels for Morton code computation and parallel prefix sum (github.com/bandaru6/gsoc-cgal-gpu)
4. Studied GPU BVH literature (Karras 2012 LBVH, NVIDIA traversal notes)
5. Profiled CPU `PMP::self_intersections()` on a 100K-triangle mesh to understand the baseline breakdown
6. Exposure to GPU memory hierarchy through Apache TVM GPU compilation in my ML Compiler project

---

## Open Source Experience

Before submitting this proposal I read through the following CGAL source files: `AABB_tree/include/CGAL/AABB_tree.h`, `AABB_tree/include/CGAL/AABB_traits_3.h`, and the PMP self-intersections headers to understand how the box intersection package feeds into the narrow-phase. I identified the `Intersecting_sequences_of_dD_iso_oriented_boxes_3` package as the broad-phase component that the GPU path will replace or augment.

I intend to have a small CGAL contribution in review before community bonding starts. My goal after this project is to continue contributing to CGAL's GPU infrastructure as it expands beyond self-intersection detection to other spatial query workloads.

---

## Background and Education

- **University:** University of Illinois Urbana-Champaign
- **Major:** B.S. Computer Science + B.S. Statistics (Dual Degree), Minor in Mathematics and Economics
- **Year:** Sophomore (2 years completed by summer 2026)
- **GPA:** 3.83 / 4.0
- **Relevant coursework:** Computer Architecture, Data Structures in C++, Computational Linear Algebra, Algorithms, Statistical Computing, Applied Machine Learning, Probability Theory

**Research:**
- **BLENDER Lab @ UIUC** (Jan 2026 - Present): Building simulation evaluation infrastructure for autonomous agents. Designing counterfactual simulation pipelines and evaluation metrics that measure sim-to-real fidelity. Running large-scale scenario evaluations in C++ simulation pipelines where spatial query performance is a direct bottleneck.
- **CreateLab @ UIUC** (May-Aug 2025): Automated multimodal data-science workflows; evaluated LLM-based agents for accuracy and runtime.

**Industry:**
- **Google** (Aug 2025 - Present): Distributed data pipelines on GCP using FastAPI, Pub/Sub, Kubernetes.
- **Impacter AI** (May-Aug 2025): Backend features for a cloud-native ML platform; Docker, Terraform, AWS CI/CD.
- **OTCR @ UIUC** (Jan-May 2025): Secure Django/PostgreSQL dashboard for 100+ users.
- **SAR Tech LLC** (Jan-Dec 2024): Python NLP/ETL pipelines; FastAPI microservice on AWS.

**Projects:**
- **ML Compiler Optimization Benchmark** (Mar 2026 - Present): PyTorch to ONNX to Apache TVM; graph lowering, operator fusion, GPU target compilation. Direct exposure to GPU memory hierarchy and performance modeling.
- **Virtual Driver Evaluation System** (Jan 2026 - Present): Large-scale C++ simulation pipeline with fault-tolerant distributed processing and trajectory evaluation. Spatial queries are a performance bottleneck in this system, which is the direct motivation for GPU acceleration.

---

## GSoC Experience

I have not participated in a previous Google Summer of Code. This is my only GSoC application this cycle.

**Why CGAL specifically:**

CGAL is where computational geometry algorithms become production infrastructure. Spatial searching on GPU is a natural next step for CGAL: the CPU infrastructure is mature, the demand from robotics and simulation users is clear, and the correctness challenge (exact arithmetic on GPU) now has a published solution (de Matos Menezes et al. 2022). The fact that internal prototypes already exist means there is a real starting point and experienced mentors who have thought carefully about the design. That combination is exactly where a focused GSoC contribution can produce something merge-worthy rather than a one-summer experiment.

---

## Summer Plans

- **Location:** Fremont, CA (summer 2026)
- **Availability:** 30 hours per week consistently throughout the coding period. The 350-hour scope maps to 12 weeks at roughly 29 hours per week with the 40-hour buffer.
- **Conflicts:** No summer classes. One 3-4 day family trip to be scheduled outside of key milestones. All scheduling constraints communicated to mentors at the start of community bonding.
- I will provide weekly progress updates and share intermediate code early. The project is structured so each phase produces a standalone testable artifact.

---

## Coding Period

I prefer the standard 12-week coding period. If the mentor prefers the extended timeline (up to 22 weeks at reduced hours), I am equally comfortable and would use the additional time for the hybrid GPU/CPU predicate stretch deliverable and expanded benchmarking. The phased design ensures any scope adjustment does not break the overall pipeline.

---

## In Two Sentences, Why Should You Take Me?

I have already written CUDA kernels for the first stage of LBVH construction, profiled CGAL's CPU self-intersection detection to understand the baseline, and read through the AABB_tree and PMP source to understand exactly where the GPU path plugs in, so I am not proposing to learn what a BVH is but to spend 350 hours building one that CGAL can actually ship. My simulation work gives me a genuine reason to care about this: spatial query performance is a bottleneck I hit regularly at BLENDER Lab, and my TVM GPU compilation experience means the GPU memory hierarchy concepts behind efficient BVH traversal are not new to me.

---

## Annotated Bibliography

**Primary:**
- de Matos Menezes et al., "Fast Parallel Evaluation of Exact Geometric Predicates on GPUs," Computer-Aided Design, 2022. DOI: 10.1016/j.cad.2022.103220. The correctness anchor for the hybrid predicate stretch deliverable: interval arithmetic on GPU with CPU fallback for ambiguous cases.

**GPU BVH construction:**
- Karras, T., "Maximizing Parallelism in the Construction of BVHs, Octrees, and k-d Trees," High Performance Graphics, 2012. The canonical reference for LBVH topology construction from sorted Morton codes.
- NVIDIA developer blog on GPU BVH traversal: practical notes on divergence, memory layout, and the warp execution model as it applies to tree traversal.

**CGAL sources:**
- CGAL 6.1.1 AABB_tree User Manual and source. The API whose semantics the GPU backend mirrors.
- CGAL 6.1.1 PMP self-intersections documentation (shows `Parallel_tag` support and box intersection dependency).
- `Intersecting_sequences_of_dD_iso_oriented_boxes_3` package: the broad-phase component the GPU path replaces.

**Datasets:**
- Thingi10K: Zhou et al., "Thingi10K: A Dataset of 10,000 3D-Printing Models," arxiv 2016. Real-world pathological meshes; used for robustness and scaling evaluation.
- CGAL example meshes and Stanford repository meshes: used for correctness verification.
