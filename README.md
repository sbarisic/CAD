# Corsa four-cylinder G25 manifold

This is a from-scratch build123d model for a one-piece, 3D-printed 4-to-1
turbo manifold. It imports `corsa_flange.step` in its original coordinates and
uses that solid unchanged as the model base.

The visible runner adapters begin at the rear face (`Z = 5 mm`) with an outside
profile exactly equal to the imported 46 x 25 mm port. Their only overlap below
that plane is a concealed 0.2 mm bonding tolerance contained entirely within
material already occupied by the flange, so it adds no exterior volume. No
runner geometry reaches the head-mating face, and no Boolean cutter is applied
to the imported flange.

Each runner is defined by one spline centerline and thickened once by sweeping
one 42.4/36.4 mm annular section along it. A matching coaxial annular socket
overlaps both the round end of the port adapter and the beginning of the curved
runner, preventing a tilted open joint. Four separated runners converge at one
junction and feed a Garrett G25-sized 60 mm-bore V-band.

Generate the only deliverable under the 1 GB memory guard:

```powershell
.venv\Scripts\python.exe resource_guard.py `
  .venv\Scripts\python.exe build_step.py
```

Output: `build/manifold.step`. No STL exporter is present.

Validate the generated STEP and the untouched flange invariant with:

```powershell
.venv\Scripts\python.exe resource_guard.py `
  .venv\Scripts\python.exe validate_step.py
```
