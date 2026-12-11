# CLAUDE.md

## What this is

sos-ik (Maric, Giamou, Khoubyarian, Petrovic, Kelly, "Inverse Kinematics for Serial Kinematic Chains via Sum of
Squares Optimization", ICRA 2020): MATLAB (R2018b) code that formulates position + orientation IK of planar (2D)
and spherical-joint spatial (3D) serial chains as a sparse polynomial optimization problem in link-point
positions (distance-geometry constraints, joint limits as quadratic constraints, closest-point objective to a
feasible reference configuration), solves its Sparse-BSOS SDP relaxation with SDPT3, and extracts the IK solution
from rank-1 moment matrices. Compared against a local joint-space solver (`fmincon`).

## Layout

- `examples/ik_solution_extraction_experiment_{2d,3d}.m` - the paper's experiments (2D: 6-dof, 1000 random
  feasible goals; 3D: 10-dof, 100 goals); fixed `rand('seed', ...)`; end by running `analysis/analyze_sols*.m`
  (statistics + bar plots).
- `utils/SBSOS/` - `Problem.m` (classdef building polynomial constraints: linkage, joint limits, anchors, pose
  goal, objective), `solveIKSBSOS.m` (retry loop), `solver_sbsos.m` (pop struct -> `gendata2` -> `csol` ->
  `postproc`), `partitions/` (sparsity cliques satisfying RIP), `postproc/` (rank check, `postprocRAL`).
- `utils/planarManipulator.m`, `utils/spatialManipulator.m` - FK/IK from link positions; `utils/local_solver/`
  - fmincon baselines; `utils/feasibleInitialization.m` - random feasible reference config.
- `replacement_files/{sdpt3.m,csol.m}` - must overwrite the Sparse_BSOS copies (adds `infocell` output, tighter
  gap/infeasibility tolerances).
- External dependency (not vendored): https://github.com/tweisser/Sparse_BSOS with its modified SDPT3 4.0.

## Build / run (upstream)

MATLAB R2018b + Optimization Toolbox (fmincon) + Parallel Toolbox (parfor, optional) + Sparse_BSOS on the path
(SDPT3 mex built with `Installmex`), replacement files copied, then run an example script.

## Docker (replication, GNU Octave)

`Dockerfile` (root, `FROM gnuoctave/octave:9.4.0`):
- clones Sparse_BSOS at `7344fc6`, copies `replacement_files/` over it;
- builds the 15 SDPT3 mex files with `mkoctfile --mex`, with a stub `matrix.h` (includes `mex.h`, defines
  `MX_API_VER` so the sources keep Octave's 64-bit `mwIndex`) and `mexsmat.c` patched to call `"plus"` instead of
  `"+"` through `mexCallMATLAB` (Octave's feval has no `+`);
- `docker/octave_shims/`: `fmincon.m` (wrapper on Octave `sqp`, bounds + nonlinear constraints),
  `optimoptions.m` (struct), `digits.m` (no-op; Symbolic Toolbox call in Sparse_BSOS `compCoef.m` that has no
  effect on doubles);
- `docker/setup_paths.m`: path order (SBSOSv2 + `certificates/auxfun` before BSOS/SPUT duplicates);
- `docker/run_demo.m` (CMD): reads the upstream example script, drops `clear all`, overrides `n_problems`
  (`DEMO_N`, default 20), runs it (parfor runs serially in Octave), prints `[demo]` statistics and
  `[demo] RESULT: PASS` if SOS-IK reaches >= 80 % of goals within 1e-2. `DEMO_DIM=3` selects the 3D experiment.

```bash
docker build -t osrr/utiasstars__sos-ik:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/utiasstars__sos-ik:demo
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 -e DEMO_DIM=3 -e DEMO_N=100 osrr/utiasstars__sos-ik:demo
```

CPU only, ~1 s per problem. Plots from `analyze_sols*.m` are rendered invisibly (gnuplot toolkit) and discarded;
the harmless `dvisvgm: not found` line comes from the LaTeX axis label.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/utiasstars__sos-ik:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/utiasstars__sos-ik:demo osrr/utiasstars__sos-ik:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
