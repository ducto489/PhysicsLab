# Double pendulum

Angles are measured from the downward vertical. Each rod has unit length and each point mass is 1 kg. Both trajectories start at rest with second angle 1.4 rad. The first angles are 2.1 and 2.1 + delta rad, with delta = 0.001 by default. The CSV column `separation` is the Euclidean distance between the tips. Select `--method rk4` or `--method euler` and use the same dt for comparisons.

State order is **`[theta1, theta2, omega1, omega2]`**, with `d=theta1-theta2`. Positions are

$$p_1=(L_1\sin\theta_1,-L_1\cos\theta_1),\quad p_2=p_1+(L_2\sin\theta_2,-L_2\cos\theta_2).$$

Differentiating positions and squaring speeds gives

$$T=\tfrac12(m_1+m_2)L_1^2\omega_1^2+\tfrac12m_2L_2^2\omega_2^2+m_2L_1L_2\omega_1\omega_2\cos d,$$
$$V=-(m_1+m_2)gL_1\cos\theta_1-m_2gL_2\cos\theta_2.$$

Use `d/dt (∂(T−V)/∂omega_i) − ∂(T−V)/∂theta_i = 0`. For example, differentiating the cross term in the first momentum introduces `-m2 L1 L2 sin(d)(omega1−omega2)omega2`; its `omega1 omega2` contribution cancels the angle derivative, leaving the `omega2²` term below. The second equation similarly leaves `omega1²` with the opposite sign. At each evaluation solve

$$\begin{bmatrix}a&b\\b&c\end{bmatrix}\begin{bmatrix}\alpha_1\\\alpha_2\end{bmatrix}=\begin{bmatrix}r_1\\r_2\end{bmatrix},$$

```text
a  = (m1+m2)*L1^2
b  = m2*L1*L2*cos(d)
c  = m2*L2^2
r1 = -m2*L1*L2*sin(d)*omega2^2 - (m1+m2)*g*L1*sin(theta1)
r2 =  m2*L1*L2*sin(d)*omega1^2 - m2*g*L2*sin(theta2)
det = a*c-b*b
alpha1 = (c*r1-b*r2)/det
alpha2 = (a*r2-b*r1)/det
y' = [omega1, omega2, alpha1, alpha2]
```

For positive masses and lengths, `det = m2 L1² L2² (m1 + m2 sin²(d)) > 0`. Code checks for finite positive determinant, and construction rejects nonpositive/nonfinite physical parameters. Extreme values remain outside the intended educational presets.
