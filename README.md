# Tractor–Trailer Planning in Extremely Narrow Environments

[Download ZIP](https://github.com/libai1943/Tractor-trailer-trajectory-planning-case-studies-ICRA-19/archive/refs/heads/master.zip) · [Getting started](#which-implementation-should-i-run) · [Guide](#file-guide) · [Citation](#citation-and-notices)

**One optimal-control model for the entire articulated vehicle, solved through adaptive obstacle homotopy.**

This repository accompanies Bai Li, Youmin Zhang, Tankut Acarman, Qi Kong, and Yue Zhang, **“Trajectory Planning for a Tractor with Multiple Trailers in Extremely Narrow Environments: A Unified Approach,”** *ICRA 2019*, pp. 8557–8562. [Paper / DOI](https://doi.org/10.1109/ICRA.2019.8793955).

![Computed tractor and trailer trajectories, adaptive homotopy history, and optimized profiles](docs/tractor_trailer_example.png)

The figure comes from an actual C++ solve of original **case 1**: one tractor and three trailers pass between two obstacles and finish inside the dashed parking box. Crosses in the homotopy plot are rejected trial subproblems; the next attempt uses a smaller increment.

## Which implementation should I run?

| Goal | Start with | What you can observe |
|---|---|---|
| Reproduce the illustrated two-obstacle maneuver | [C++ case 1](cpp/src/main.cpp) | A trajectory CSV and a log of accepted and rejected obstacle-scale trials. |
| Change the initial assembly or try the other two maps | [MATLAB driver](RunMe.m) | Three scene definitions and an editable terminal box center. |
| Trace the continuation step by step | [MATLAB homotopy loop](AdaptivelyHomotopicWarmStartingApproach.m) | A failed trial keeps the last accepted scale and halves the next increment. |

In the MATLAB plots, figure 101 records the accepted scale **at the start of each trial**, while figure 102 records the attempted step size. The final successful update to 1 happens after the last history entry. Read the loop's `is_success` flag alongside the plots when checking completion.

## Why adaptive homotopy?

The final problem combines nonholonomic tractor motion, coupled trailer headings, rigid hitch geometry, body–obstacle avoidance, mechanical limits, and a terminal parking region. A poor initial guess can make this nonlinear program difficult to solve.

The method begins with small obstacles and restores their size progressively:

```text
vertex(gamma) = obstacle_center + gamma * (original_vertex - obstacle_center)
```

A successful subproblem warm-starts the next. On failure, the last successful solution is retained and the increment is reduced. After enough consecutive successes, the increment increases. **Success is declared only after solving gamma = 1**, where the original obstacle geometry has been fully restored.

```mermaid
flowchart LR
    A[Initial assembly and terminal parking box] --> B[Numerical warm start]
    B --> C[Small-obstacle subproblem]
    C --> D[Increase obstacle scale]
    D --> E{NLP solved?}
    E -->|Yes| F[Accept solution and update gamma]
    F --> G{gamma equals 1?}
    G -->|No| D
    G -->|Yes| H[Final articulated trajectory]
    E -->|No| I[Keep previous solution and halve step]
    I --> D
```

## MATLAB / AMPL

The original MATLAB scripts and AMPL models are preserved in the repository root.

Requirements:

- **MATLAB on Windows**, supporting the included P-code drawing helpers.
- **AMPL** with a license suitable for the problem size.
- An **AMPL-compatible IPOPT** and its matching runtime DLLs.
- A writable working directory for text-file communication.

The supplied `ipopt.opt` selects **MA57**. Use an IPOPT build with that HSL solver, or change the option to another supported linear solver such as MUMPS. AMPL/IPOPT and HSL have their own installation and licensing terms; the historical bundled executables do not replace those requirements.

```matlab
cd('C:/path/to/Tractor-trailer-trajectory-planning-case-studies-ICRA-19');
RunMe;
```

`RunMe.m` selects **case 1** by default. Two alternative scene definitions are included as commented blocks. Edit the initial configuration, terminal-box center, and quadrilateral obstacle vertices in that file to create a scenario.

The entry script calls the adaptive homotopy procedure and draws the accepted-scale history, step history, and final articulated trajectories. A historical video call is commented out. P-code helpers run directly in MATLAB; readable source for those helpers is not included.

The original `.run` scripts use Windows shell commands and exchange `initial_guess.INIVAL`, `flag.txt`, and numerical trajectory files in the current directory.

## C++ / CasADi

The new [cpp/](cpp/) example implements original case 1 using **C++17 and CasADi/IPOPT**. It does not invoke MATLAB or AMPL.

Install a C++17 compiler, CMake ≥3.16, and a CasADi distribution containing its C++ headers, libraries, CMake configuration, and IPOPT plugin. Follow the [official CasADi installation guide](https://github.com/casadi/casadi/wiki/InstallationInstructions).

```bash
cmake -S cpp -B build -DCMAKE_BUILD_TYPE=Release -Dcasadi_DIR=/path/to/casadi/cmake
cmake --build build --config Release
./build/tractor_trailer_demo --output results_cpp
```

Windows / MinGW-w64 example:

```powershell
$env:PATH = "C:\path\to\casadi;C:\path\to\mingw64\bin;" + $env:PATH
cmake -S cpp -B build -G "MinGW Makefiles" -Dcasadi_DIR=C:/path/to/casadi/cmake
cmake --build build
.\build\tractor_trailer_demo.exe --output results_cpp
```

Expose CasADi's shared-library directory through `PATH` on Windows or `LD_LIBRARY_PATH` on Linux. The default linear solver is **MUMPS**, requiring no HSL installation. An optional HSL solver can be selected with `--linear-solver ma57` and `HSL_LIBRARY` pointing to a compatible shared library.

The C++ program writes:

| Output | Contents |
| --- | --- |
| `trajectory.csv` | Time, position and heading for each of four bodies, tractor speed, acceleration, steering angle, and steering rate. |
| `homotopy.csv` | Iteration, trial obstacle scale, step size, and acceptance flag. |

Every invocation computes its own numerical warm start and homotopy sequence. No optimized trajectory is loaded from disk. The supplied program is verified on Windows/MinGW with CasADi 3.7.2 and IPOPT/MUMPS; it is portable source, but other operating systems have not been runtime-tested here.

## Model and settings

| Item | Value / interpretation |
| --- | --- |
| Bodies | One tractor + three trailers |
| Discretization | 80 nodes, forward Euler, `h = tf / 80` |
| Tractor wheelbase | 1.5 m |
| Tractor front / rear overhang | 0.25 / 0.25 m |
| Body width | 2 m |
| Trailer hitch-to-axle distance | 3 m |
| Trailer front / rear extent | 1 / 1 m |
| Speed / acceleration limits | ±2 m/s / ±0.25 m/s² |
| Steering / steering-rate limits | ±0.7 rad / ±0.5 rad/s |
| Adjacent heading difference | At most 1.57 rad |
| Terminal region | 16 m × 2.6 m box centered at (12, 0) |
| Initial obstacle scale / increment | 0.05 / 0.2 |
| Step reduction factor | 0.5 |
| Successes before step expansion | 10 |
| Failure threshold for increment | 1e-5 |

The final objective is completion time plus the original obstacle-center clearance term. Collision constraints use the original bidirectional triangle-area formulation and its 0.1 area margin. Trailer axle coordinates and body vertices are evaluated algebraically in C++, eliminating redundant optimization variables without changing those relations.

The C++ warm start first approaches the terminal center with relaxed endpoint/control restrictions, then solves the complete terminal-box problem without obstacles. It subsequently enters the adaptive homotopy algorithm. The MATLAB archive also includes an initial standstill feasibility model.

The stored final sample occurs at `79*tf/80`, following the original transcription; the optimization variable reported as completion time remains `tf`. The included C++ result has been independently checked for articulated dynamics, hitch geometry, control bounds, terminal-box membership, and all 320 body configurations against the obstacles.

## File guide

| File | Responsibility |
| --- | --- |
| `RunMe.m` | Scenario selection, workflow, and result plots. |
| `PrepareTrajectoryPlanning.m` | Check input sizes and prepare boundary files. |
| `SetTwoPointBoundaryConditionsToFiles.m` | Write initial and terminal parameters. |
| `GenerateGeometricCenters.m` | Calculate/write obstacle vertex-average centers. |
| `GenerateVertexes.m` | Scale obstacle vertices about their centers for a chosen gamma and write the resulting areas. |
| `CalculateArea.m` | Polygon area used in collision constraints. |
| `AdaptivelyHomotopicWarmStartingApproach.m` | Warm-start sequence and adaptive obstacle-restoration loop. |
| `casef.mod`, `case0.mod`, `case1.mod` | Initial feasibility, endpoint approach, and full terminal-box warm-start models. |
| `case2.mod` | Final minimum-time/clearance model with body–obstacle avoidance. |
| `rf.run`, `r0.run`, `r1.run`, `r2.run` | Solve the corresponding AMPL models and pass numerical warm starts. |
| `DrawTrajectories.p` | Protected static drawing helper. |
| `RefineGrids.p`, `SmootmingProfile.p`, `VideoGeneration.p` | Historical resampling/profile/animation helpers. |
| `cpp/src/main.cpp` | C++ model construction, staged initialization, adaptive homotopy, constraint checks, and CSV output. |
| `cpp/CMakeLists.txt` | CasADi linkage and build target. |

## Citation and notices

```bibtex
@inproceedings{Li2019TractorTrailers,
  author = {Bai Li and Youmin Zhang and Tankut Acarman and Qi Kong and Yue Zhang},
  title = {Trajectory Planning for a Tractor with Multiple Trailers
           in Extremely Narrow Environments: A Unified Approach},
  booktitle = {2019 International Conference on Robotics and Automation (ICRA)},
  pages = {8557--8562}, year = {2019},
  doi = {10.1109/ICRA.2019.8793955}
}
```

Please cite the paper when using the implementation or method. Retain the original author and licensing notices in the MATLAB/AMPL files. External solvers and libraries retain their own terms.
