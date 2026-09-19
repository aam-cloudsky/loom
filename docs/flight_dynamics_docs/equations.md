# Flight Dynamics Equations

## Purpose and status

This file is the mathematical reference used to validate the first
flight-dynamics implementation.

**Important:** equations marked **CURRENT** are reconstructed from the
currently agreed model description. Equations marked **VERIFY** must be
checked against the authoritative paper/source document before being
treated as frozen specification.

The implementation agent must not silently "improve" or replace these
equations.

## 1. Kinematic state

For aircraft (i), position, velocity, and acceleration are:

\[ `\mathbf{p}`{=tex}\_i(t), `\qquad`{=tex} `\mathbf{v}`{=tex}\_i(t),
`\qquad`{=tex} `\mathbf{a}`{=tex}\_i(t) \]

The exact discrete propagation equations used by the existing
implementation must be recovered and verified before refactoring.

**VERIFY:** whether V1 uses constant acceleration over the step:

\[ `\mathbf{v}`{=tex}\_i(t+`\Delta `{=tex}t) =
`\mathbf{v}`{=tex}\_i(t)+`\mathbf{a}`{=tex}\_i(t)`\Delta `{=tex}t \]

\[ `\mathbf{p}`{=tex}\_i(t+`\Delta `{=tex}t) =
`\mathbf{p}`{=tex}\_i(t) + `\mathbf{v}`{=tex}\_i(t)`\Delta `{=tex}t +
`\frac{1}{2}`{=tex}`\mathbf{a}`{=tex}\_i(t)`\Delta `{=tex}t\^2 \]

or another integration convention.

Do not choose between integration schemes without checking the existing
code and authoritative model.

## 2. Longitudinal safety distance --- CURRENT

The adopted longitudinal safety-distance relation is:

\[ d(v) = v,t\_{`\mathrm{react}`{=tex}} + `\frac{v^2}{2a_{\max}}`{=tex}
\]

where:

-   \(v\) is aircraft longitudinal speed;
-   (t\_{`\mathrm{react}`{=tex}}) is reaction time;
-   (a\_{`\max`{=tex}}) denotes the braking/deceleration magnitude used
    by the current model.

**VERIFY naming:** existing code may distinguish acceleration and
braking limits (`a_max`, `b_max`). The implementation must reconcile the
symbol with the authoritative source rather than assuming they are
interchangeable.

## 3. Time headway --- CURRENT

\[ h(v) = `\frac{d(v)}{v}`{=tex} \]

for (v\>0).

Equivalent expansion:

\[ h(v) = t\_{`\mathrm{react}`{=tex}} + `\frac{v}{2a_{\max}}`{=tex} \]

subject to the same symbol verification above.

## 4. Flow/capacity relation --- CURRENT

The longitudinal flow relation previously used is:

\[ K(v) = `\frac{v}{d(v)}`{=tex} \]

with units and interpretation validated against the adopted corridor
model.

## 5. Travel time --- CURRENT

For corridor/lane length (l):

\[ T(v) = `\frac{l}{v}`{=tex} \]

for (v\>0).

## 6. Longitudinal occupancy --- CURRENT

The number/occupancy relation previously used is:

\[ M(v) = `\frac{l}{d(v)}`{=tex} \]

The implementation agent must verify whether this quantity is actually
required by `FlightDynamicsFlow` or belongs to higher-level capacity
analysis. Do not move it into runtime flight dynamics merely because it
is documented here.

## 7. Normal and high-speed regimes --- CURRENT

For normal speed (v_N) and high-speed speed (v_H), the available
travel-time budget is:

\[ `\tau`{=tex}\_{`\max`{=tex}} = T(v_N)-T(v_H) \]

A modeled delay/transition quantity is feasible under the previously
adopted condition:

\[ `\tau`{=tex}(X,v_N,v_H) `\le`{=tex} `\tau`{=tex}\_{`\max`{=tex}} \]

These equations may belong to corridor/control analysis rather than V1
kinematic propagation. Preserve that distinction.

## 8. Utilization relation --- CURRENT

The previously adopted minimum-efficiency relation is:

\[ `\eta`{=tex}\_{`\min`{=tex}} = 1-U_R\^{`\max`{=tex}} \]

Again, do not force analytical corridor metrics into the runtime flow
unless required.

## 9. Car-following equations requiring recovery --- VERIFY

The existing code/paper is expected to define or imply functions
corresponding to:

``` text
longitudinal_direction(...)
longitudinal_velocity(...)
longitudinal_gap(...)
minimum_longitudinal_separation(...)
velocity_reference(...)
approach_rate(...)
follower_acceleration(...)
```

Before Slice 4 is implemented, the architect must:

1.  locate the authoritative equations in the existing code and source
    document;
2.  transcribe them here with symbols and units;
3.  map every equation to its implementation function;
4.  identify edge conditions and saturation rules;
5.  add equation-level tests.

Until that recovery is complete, this section is intentionally not
filled with guessed formulas.

## 10. Physical bounds --- VERIFY

The model is expected to enforce bounds involving:

\[ v `\le `{=tex}v\_{`\max`{=tex}} \]

and acceleration/deceleration limits such as:

\[ \|`\mathbf{a}`{=tex}\| `\le `{=tex}a\_{`\max`{=tex}} \]

or asymmetric limits using `a_max` and `b_max`.

The exact semantics must be recovered from the existing
implementation/source before freezing tests.

## Validation checklist

For every implemented equation:

-   identify units for all variables;
-   test zero/boundary cases;
-   test saturation limits;
-   compare implementation output against a hand-computed/reference
    case;
-   preserve sign conventions explicitly;
-   verify whether quantities are scalar longitudinal values or vectors;
-   document any numerical tolerance used in tests.
