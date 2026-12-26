# Figure-eight orbit

The `eight` scenario uses the initial conditions computed by Carles Simó in [Chenciner & Montgomery, Fig. 1](https://perso.imcce.fr/alain-chenciner/huit.pdf#page=2). In normalized units G = 1 and all three masses equal 1. The positions are p, −p and zero, with p = (0.97000436, −0.24308753). The velocities are v, v and −2v with v = (0.466203685, 0.43236573).

At dt = 6.32591398 / 6400, the first 6400 steps cover one reference period. Compare matching body IDs at both times. Energy and angular momentum are system totals repeated on each row.

## Equations and numerical method

For each body, with mass m, position r and velocity v,

$$\dot r_i=v_i,\qquad \dot v_i=G\sum_{j\ne i}m_j\frac{r_j-r_i}{(|r_j-r_i|^2+\epsilon^2)^{3/2}}.$$

Each pair is evaluated once, adding mass-weighted opposite accelerations to both bodies from the same position state. The energy diagnostic uses the matching softened potential:

$$E=\sum_i\tfrac12m_i|v_i|^2-\sum_{i<j}\frac{Gm_im_j}{\sqrt{|r_j-r_i|^2+\epsilon^2}}.$$

The model accepts nonnegative softening; all current presets use epsilon=0 and reject coincident bodies. Positive finite masses and G are required. Near encounters require smaller timesteps; no adaptive integrator or merger is implied.

Forward Euler advances positions and velocities simultaneously from their old values. Velocity Verlet instead computes

```text
a = acceleration(r)
rNext = r + v*dt + .5*a*dt*dt  (all bodies first)
aNext = acceleration(rNext)
vNext = v + .5*(a+aNext)*dt
```

The solver owns scratch vectors, not physical parameters or time. Each successful controller step commits all bodies then advances time once. Work is O(N²) per step and O(N) scratch memory. We deliberately do not force this second-order mechanical algorithm through the generic Phase 1 ODE interface.

Diagnostics: total energy, `|E-E0|/|E0|` for the documented nonzero-energy presets, total linear momentum, barycenter and angular momentum `sum m cross(r,v)`. Conservation of these quantities is useful evidence but not a universal accuracy guarantee.
