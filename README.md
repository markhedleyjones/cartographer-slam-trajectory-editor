# Cartographer SLAM Trajectory Editor

A browser-based editor for fixing misaligned or distorted trajectories that come out
of [Cartographer](https://github.com/cartographer-project/cartographer). Load a
`.pbstream`, drag/rotate/fix submap poses, run a pose-graph re-optimise, and export a
corrected `.pbstream` back into your mapping pipeline. Everything runs client-side -
nothing is uploaded - and there's no build step or dependencies.

## Use

Serve the folder and open it:

```sh
python3 -m http.server 8077
# open http://127.0.0.1:8077/
```

Drop a `.pbstream` onto the page (or click *choose a file*). Then:

- **drag** pans, **wheel** zooms, **click** selects one submap
- **shift-drag** boxes a group (shift-click toggles one), **a** selects all, **esc** clears
- **ctrl-drag** moves the selection, **ctrl-wheel** rotates it (0.025°), **arrows** nudge,
  **`[` `]`** rotate (0.1°, shift for 1°), **+/-** cycle through submaps
- **p** or the **fixed** checkbox fixes/floats the selection (fixed submaps are orange);
  the optimiser holds the fixed ones and moves only the floating ones
- **ctrl+z** undoes; **f** fits the view

Fix the regions you trust, drag/rotate the misaligned parts, optimise to relax
everything else against the pose-graph constraints, then export and re-run it through
your mapping pipeline.

## How it works

The map is rebuilt downstream from the trajectory's **node** (scan) poses, not the submap
poses you edit, so export carries each node along with the rigid motion of the submap(s) it
was inserted into (blended by constraint weight at boundaries); unedited submaps leave their
nodes byte-identical. Every record other than the pose graph is copied through verbatim, so
the output differs from the input only in the poses.

| File | Responsibility |
|------|----------------|
| `js/proto.js` | Minimal protobuf wire codec: walk fields, edit a message while passing untouched fields through byte-for-byte. No schema. |
| `js/cartographer.js` | Cartographer field numbers: read submap occupancy grids + poses, decode occupancy, rewrite submap/node poses. |
| `js/pbstream.js` | The `.pbstream` container: gzip (browser streams API) + length framing. Reads only the pose-graph and submap records; copies the rest verbatim on write. |
| `js/solve.js` | Submap pose-graph optimiser. Edges weighted by shared-node count (elastic); Levenberg-Marquardt with pinned submaps hard-fixed. |
| `index.html` | The 2D canvas editor and all interaction. |

A `.pbstream` holds on the order of a hundred thousand records, almost all of them sensor
data; only the pose graph (1 record) and the submaps (tens to hundreds) are decompressed,
so loading a 50 MB stream takes a few seconds and writing back barely touches it.

2D submaps (`submap_2d`) and the first trajectory only - no 3D editing mode yet. The
optimiser uses a uniform elastic model (shared-node count), not Cartographer's tuned
constraint weights, so it's for interactively correcting a trajectory by hand, not
re-deriving the SLAM solution. It also all runs in the browser, so very large bags can
get heavy to work with depending on the power of your machine.

Issues and pull requests welcome.
