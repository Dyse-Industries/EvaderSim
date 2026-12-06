# Camera Localization Sizing (camera-localization-sizing)

![Date Badge](https://img.shields.io/badge/Date-November_28,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

Closed-form relations between the bore IR camera's image-point error and the
error in the car's horizontal position, and the limits that end
positioning outright: sun background, motion blur, and the field of view
under pursuit tilt. Every result is a
formula first; numbers are worked examples at the parameters in §1.

> **Layout note (2026-12-04).** The formulas are current. The LED coordinates in §1 are an older 4-LED layout, kept in `evader_py.estimation.example_coefficients` as `SIZING_NOTE_LAYOUT_BODY`. The car now carries the 4-LED dual triangle (`SIM_LED_LAYOUT_BODY`), so the closest-pair and worked-example numbers are for the older layout. See `../system.md`.

### 1. Parameters

| Symbol | Meaning | Value | Provenance |
|:--|:--|:--|:--|
| $W \times H$ | Image size used | $1280 \times 800$ px | OV9281 [2] |
| $p$ | Pixel pitch | $3\ \mu\text{m}$ | OV9281 [2] |
| $\Theta_h$ | Horizontal FOV | $60^\circ$ (alt. $50^\circ$) | Architecture proposal; sim camera model |
| $f$ | Focal length, px | $f = \tfrac{W/2}{\tan(\Theta_h/2)} = 1108.5$ ($1372.5$ at $50^\circ$) | Derived |
| $Z$ | Camera-to-beacon-plane range | $10$–$25$ m, nominal $15$ m | Architecture working band |
| $\mathbf{P}_i$ | LED layout (beacon frame, m) | $(0.18,0)$, $(-0.15,\pm0.10)$, $(-0.03,0)$ | Older sim car layout, now `SIZING_NOTE_LAYOUT_BODY` in `evader_py.estimation.example_coefficients`; not the layout on the car |
| $N$ | LED count | 4 | Sim car model |
| $d_{min}$ | Closest LED pair | $0.156$ m | Derived from $\mathbf{P}_i$ |
| $\rho_{rms}$ | $\sqrt{\sum_i \lVert \mathbf{P}_i - \bar{\mathbf{P}} \rVert^2}$ | $0.304$ m | Derived from $\mathbf{P}_i$ |
| $I_e$ | LED radiant intensity, on axis | $0.77$ W/sr (1 A), $1.15$ W/sr (1.5 A, 100 µs) | SFH 4715AS [7] |
| $\varphi_{1/2}$ | LED half angle | $40^\circ$ | SFH 4715AS [7] |
| $E_{band}$ | Solar irradiance in the filter band | $81.6$ W/m² (820–910 nm), $149.3$ W/m² (770–930 nm) | Integrated from ASTM G173 global tilt [8], [9] |
| $E_{dir}$ | Direct-beam irradiance in band | $75.8$ / $138.4$ W/m² | Same, direct column |
| $\theta_\odot$ | Sun apparent diameter | $1919''$ = $9.30$ mrad | NASA [12] |
| $\rho$ | Diffuse ground reflectance at 850 nm | $0.3$–$0.5$ | Assumed; [11] is qualitative only |
| $\rho_s$ | Specular reflectance (water, glass) | $0.02$–$0.04$ | Assumed |
| $D$ | LED spot diameter on the sensor | 3 px | Assumed (lens PSF plus slight defocus) |
| $\sigma_c$ | Per-LED centroid noise, 1σ | $0.1$–$0.3$ px | Assumed |
| $\eta$ | Quantum efficiency at 850 nm | $0.3$ | Assumed; [2] gives no number |
| $F_\#$ | Lens f-number | 2.0 | Assumed |

### 2. Camera model and intrinsics

Pinhole projection with intrinsic matrix $K$ and the radial–tangential
distortion model used by the calibration and PnP library [1]:

$$
\tilde{\mathbf{u}} = K\,[\,R \mid \mathbf{t}\,]\,\tilde{\mathbf{P}},\qquad
K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix},
$$

$$
x'' = x'\,\frac{1+k_1r^2+k_2r^4+k_3r^6}{1+k_4r^2+k_5r^4+k_6r^6} + 2p_1x'y' + p_2(r^2+2x'^2),\qquad r^2 = x'^2+y'^2 .
$$

With square pixels $f_x = f_y = f$. For a point $\mathbf{X}_c = (X, Y, Z)$ in
the camera frame, the projection Jacobian is

$$
J_\pi = \frac{\partial (u,v)}{\partial (X,Y,Z)} = \frac{f}{Z}
\begin{bmatrix} 1 & 0 & -X/Z \\ 0 & 1 & -Y/Z \end{bmatrix}.
$$

Derived geometry at range $Z$:

| Quantity | Formula | $Z=10$ | $Z=15$ | $Z=20$ | $Z=25$ |
|:--|:--|--:|--:|--:|--:|
| Ground sample distance | $g = Z/f$ | 9.0 mm | 13.5 mm | 18.0 mm | 22.6 mm |
| Footprint | $Wg \times Hg$ | 11.5 × 7.2 m | 17.3 × 10.8 m | 23.1 × 14.4 m | 28.9 × 18.0 m |
| Beacon length (0.33 m) | $0.33 f/Z$ | 36.6 px | 24.4 px | 18.3 px | 14.6 px |
| Closest LED gap | $s_{min} = f d_{min}/Z$ | 17.3 px | 11.5 px | 8.7 px | 6.9 px |

Vertical FOV is $2\arctan(H/2f) = 39.7^\circ$ and diagonal FOV $68.5^\circ$.
The LEDs stay separable while $s_{min} \ge D + \Delta$, which bounds range:

$$
Z_{max} = \frac{f\,d_{min}}{D+\Delta}.
$$

With $D = 3$ px and a 2 px gap, $Z_{max} = 34.6$ m at $60^\circ$ and
$42.9$ m at $50^\circ$.

### 3. Reprojection error to image-point noise

PnP returns the pose that minimizes the reprojection error [3]. With $N$
points, $2N$ image coordinates and 6 pose parameters, the least-squares
residual has $2N-6$ degrees of freedom. For independent centroid noise
$\sigma_c$ per axis,

$$
\mathbb{E}\big[\varepsilon_{rms}^2\big] = \frac{2N-6}{2N}\,\sigma_c^2
\quad\Longrightarrow\quad
\sigma_c = \varepsilon_{rms}\sqrt{\frac{2N}{2N-6}} .
$$

For $N = 4$, $\sigma_c = 2\,\varepsilon_{rms}$: the reported reprojection
error understates the centroid noise by half. A fifth LED gives
$\sigma_c = 1.58\,\varepsilon_{rms}$ and doubles the residual's degrees of
freedom. Systematic errors (principal point, distortion residual, LED layout
error) are partly absorbed into the pose and do not appear in
$\varepsilon_{rms}$ at all, so they are budgeted separately (§4).

Centroid precision scales as the inverse square root of the photons in the
spot when shot noise dominates, and as the inverse of the photons when
background dominates [4]. A spot spread over several pixels is what makes
sub-pixel centroiding possible [5]. In terms of the sensor model [6], with
$S$ signal electrons in a spot of $n_s \approx D^2$ pixels, background $B$
electrons per pixel and read noise $\sigma_d$,

$$
\mathrm{SNR}_{spot} = \frac{S}{\sqrt{S + n_s\,(B + \sigma_d^2)}},\qquad
\sigma_c \approx \frac{D}{\sqrt{12}\;\mathrm{SNR}_{spot}}\ \text{(order of magnitude)} .
$$

### 4. Image-point noise to car position

The ground position is the bearing to the beacon origin scaled by height,
$x = h\,\tan\alpha$ with $\tan\alpha = (u-c_x)/f$ after rotation into the
level frame. Differentiating gives the horizontal error of one fix as a sum
of independent terms:

$$
\sigma_x^2 =
\underbrace{\Big(\tfrac{Z}{f}\Big)^2\frac{\sigma_c^2}{N}}_{T_1\ \text{centroid}}
+\underbrace{\Big(\tfrac{Z}{f}\Big)^2\delta c^2}_{T_2\ \text{principal point, distortion}}
+\underbrace{\Big(\tfrac{r}{Z}\Big)^2\sigma_Z^2}_{T_3\ \text{range}}
+\underbrace{Z^2\sec^4\!\alpha\,\big(\sigma_\theta^2+\sigma_{mount}^2+\omega^2\delta t^2\big)}_{T_4\ \text{attitude, mount, timing}}
+\underbrace{r^2\sigma_\psi^2}_{T_5\ \text{yaw}}
+\underbrace{v^2\delta t^2}_{T_6\ \text{car motion}}
+\underbrace{\sigma_{p}^2}_{T_7\ \text{quad position}}
$$

where $r$ is the horizontal quad-to-car offset, $\sigma_\theta$ the roll or
pitch error of the flight controller attitude, $\sigma_{mount}$ the
camera-to-body rotation error, $\omega$ the body rate, $\delta t$ the frame
timestamp error, $\sigma_\psi$ the yaw error, $v$ the car speed and
$\sigma_p$ the quad's own position error.

Range from PnP follows from the image scale of the layout. A least-squares
similarity fit gives $\sigma_s/s = \sigma_c / (f\rho_{rms}/Z)$, so

$$
\sigma_Z = \frac{Z^2\,\sigma_c}{f\,\rho_{rms}} .
$$

| $Z$ | $T_1$ ($\sigma_c=0.3$) | $\sigma_Z$ ($\sigma_c=0.1$) | $\sigma_Z$ ($\sigma_c=0.3$) | $T_3$ at $r=3$ m, $\sigma_c=0.3$ |
|:--|--:|--:|--:|--:|
| 10 m | 1.4 mm | 0.03 m | 0.09 m | 0.027 m |
| 15 m | 2.0 mm | 0.07 m | 0.20 m | 0.040 m |
| 20 m | 2.7 mm | 0.12 m | 0.36 m | 0.053 m |
| 25 m | 3.4 mm | 0.19 m | 0.56 m | 0.067 m |

Consequences of the formula:

- $T_1$ is millimetres. Centroid noise does not limit horizontal position;
  it limits range ($\sigma_Z \propto Z^2$), which only matters off nadir
  through $T_3$.
- $T_4$ does not depend on $f$. At 15 m, 1° of attitude, mount or timing
  error is 0.26 m on the ground, and 1 px of principal-point error is
  13.5 mm.
- If height comes from PnP, $x = L\,u/s$ and focal-length error cancels. If
  height comes from the barometer, $\delta x = x\,\delta f/f$.
- Lens choice moves only $T_1$, $T_2$, $T_3$ and $Z_{max}$. A $50^\circ$
  lens cuts $\sigma_Z$ by 19 % at 15 m (0.16 m against 0.20 m) and shrinks
  the footprint to 14.0 × 8.7 m.

Inverting the budget for a total error $E$ gives the largest tolerable
angular error:

$$
\sigma_{\theta,tot} \le \frac{\sqrt{E^2 - T_1 - T_2 - T_3 - T_5 - T_6 - T_7}}{Z\,\sec^2\alpha}.
$$

At the find-car test criterion $E = 0.1$ m, $Z = 15$ m, $r = 3$ m,
$\sigma_c = 0.3$ px, $\delta c = 1$ px and $\sigma_p = 0.04$ m, the other
terms total 0.058 m and
$\sigma_{\theta,tot} \le 5.4$ mrad $= 0.31^\circ$, shared between attitude,
mount calibration and $\omega\,\delta t$. For reference only, the static
find-car simulation at 15 m reported 0.2–0.3 m peak east error and a mean
PnP range of 14.0–14.3 m against about 14.75 m expected. Through $T_4$ the
peak error equals $0.8^\circ$–$1.1^\circ$ of angular error; through $T_3$
the 0.45–0.7 m range offset contributes 0.09–0.14 m at $r = 3$ m.

### 5. IR emitter intensity versus sun

**Diffuse background.** A Lambertian ground of reflectance $\rho$ under
in-band irradiance $E_{band}$ has radiance $L_g = \rho E_{band}/\pi$. A
pixel sees ground area $g^2$; the LED is a point source of intensity $I_e$.
Both go through the same aperture, filter and quantum efficiency, so the
ratio of the LED's total signal to one pixel's background is

$$
\frac{S}{B} = \frac{\pi\, I_e\, g_\varphi(\alpha)}{\rho\, E_{band}\, g^2}
= \frac{\pi\, I_e\, g_\varphi(\alpha)\, f^2}{\rho\, E_{band}\, Z^2},
$$

independent of aperture, exposure, QE and pixel size. $g_\varphi(\alpha)$ is
the LED's relative intensity at the view angle off its axis ($\approx 1$
near nadir; the $34^\circ$ frame corner sits inside the $40^\circ$ half angle
[7]). The G173 reference is for a sun-facing surface under air mass 1.5 [8],
so $E_{band}$ from it is an upper bound for horizontal ground at most sun
angles.

| Band | $\rho$ | $Z$ | $S/B$ at 0.77 W/sr | $S/B$ at 1.15 W/sr |
|:--|:--|:--|--:|--:|
| 820–910 nm | 0.5 | 15 m | 324 | 484 |
| 820–910 nm | 0.5 | 25 m | 117 | 174 |
| 820–910 nm | 0.3 | 25 m | 194 | 290 |
| 770–930 nm | 0.5 | 15 m | 177 | 264 |
| 770–930 nm | 0.5 | 25 m | 64 | 95 |

Peak-pixel contrast against background is $C_0 = (S/B)/n_s$, about 36 at
15 m and 13 at 25 m for a 3 × 3 px spot in the 820–910 nm band. The LED
intensity needed for a chosen detection contrast $C_{min}$ is

$$
I_{e,min} = \frac{C_{min}\, n_s\, \rho\, E_{band}\, Z^2}{\pi\, f^2\, g_\varphi(\alpha)} .
$$

The filter passband enters linearly through $E_{band}$. The LED's 30 nm
FWHM [7] sits inside either band, so a passband narrowed toward
$\approx 30$ nm (835–865 nm, $E_{band} = 29.5$ W/m²) raises $S/B$ by
$2.8\times$ against 820–910 nm. The BP850 listing gives both a
820–910 nm useful range and a 160 nm FWHM [10]; which one applies is open.

**Specular glint.** A flat specular surface (water, windscreen, wet rock)
images the sun disk at radiance $L_\odot = \rho_s E_{dir}/\Omega_\odot$,
$\Omega_\odot = \pi\theta_\odot^2/4 = 6.80\times10^{-5}$ sr [12]. Glint
covers $f\theta_\odot \approx 10$ px of image diameter regardless of range,
and each glint pixel carries the equivalent of

$$
I_{glint,px} = \rho_s\,\frac{E_{dir}}{\Omega_\odot}\, g^2
$$

watts per steradian. At 15 m in the 820–910 nm band with $\rho_s = 0.02$
that is 4.1 W/sr per pixel, $5.3\times$ the LED's whole on-axis output; a
single glint pixel outshines a full LED and saturates. Water is dark in
diffuse NIR [11], so the failure is specular only. Glint appears in the
image only when the sun's zenith angle $\theta_s$ falls inside the camera's
half field along the sun azimuth plus the body tilt $\tau$:

$$
\theta_s \le \tfrac{\Theta}{2} + \tau,
$$

with $\Theta/2$ between $19.8^\circ$ (vertical) and $34.2^\circ$
(diagonal) at $60^\circ$ HFOV. Outside that cone flat glint never enters the
frame; rippled water spreads it into multiple sparkles nearer the
specular point.

**Exposure is set by saturation, not by sun.** At 15 m, $F_\# = 2$,
$\eta = 0.3$ and 0.81 optics transmission, the LED delivers
$\dot S = \eta I_e A_{ap}\tau/(Z^2 h\nu) \approx 7.7\times10^9$ e⁻/s at
0.77 W/sr [6]. Because $S/B$ does not depend on $t_{exp}$, the exposure is
the largest value that keeps the spot peak below full well $Q_{fw}$:

$$
t_{exp} \le \frac{Q_{fw}\, n_s}{\dot S}\quad(\text{peak pixel holds}\ \approx S/n_s).
$$

The OV9281 full well is not published in [2]; at any $Q_{fw}$ of order
$10^4$ e⁻ this lands near 10 µs, which also makes blur negligible (§6).

### 6. Motion blur and the maximum relative speed

The global shutter [2] integrates every pixel over the same interval, so a
moving LED becomes a uniform streak whose centroid is the mid-exposure
position. Motion blur spreads the spot's energy over more pixels and lowers
its SNR [13]; the streak blur kernel is a box of length $b$ [13]. The image
displacement during one exposure is

$$
b = f\,t_{exp}\Big(\frac{v_{rel}}{Z} + \omega\sec^2\alpha\Big)\ \text{px},
$$

with $v_{rel}$ the car's horizontal speed relative to the quad and $\omega$
the body rate about a horizontal axis. Linear blur adds no centroid bias, so
position error stays flat until one of two cliffs, after which no fix is
produced. Smear degrades sub-pixel centroiding [5] and a trailed image
makes attitude computation fail beyond the sensor's rate limit [13].

**Cliff 1, streak merge.** Two LEDs at gap $s_{min}$ merge when the streak
fills the gap:

$$
\Big(\frac{v_{rel}}{Z}+\omega\Big)t_{exp} \le \frac{d_{min}}{Z} - \frac{D}{f}
\quad\Longrightarrow\quad
v_{max} = \frac{d_{min} - DZ/f}{t_{exp}} - Z\omega .
$$

**Cliff 2, contrast loss.** The peak pixel falls by $D/(D+b)$. Detection
fails when the peak contrast drops below $C_{min}$:

$$
b_{max} = \frac{S/B}{D\,C_{min}} - D,
\qquad
v_{max} = \frac{b_{max}\,Z}{f\,t_{exp}} - Z\omega .
$$

$v_{max}$ for cliff 1 with $\omega = 0$ (m/s):

| $Z$ | 100 µs | 1 ms | 2 ms | 5 ms |
|:--|--:|--:|--:|--:|
| 10 m | 1291 | 129 | 64.6 | 25.8 |
| 15 m | 1156 | 116 | 57.8 | 23.1 |
| 25 m | 885 | 88.5 | 44.3 | 17.7 |

$\omega_{max}$ for cliff 1 with $v_{rel} = 0$ is $442^\circ$/s at 15 m and
1 ms. For cliff 2 at 15 m ($S/B = 324$) $b_{max}$ is 51 px at
$C_{min} = 2$ and 19 px at $C_{min} = 5$; at 25 m ($S/B = 117$) it falls to
16.5 px and 4.8 px, and with $C_{min}=5$ cliff 2 binds before cliff 1. For
a combined $v_{rel} = 20$ m/s and $\omega = 60^\circ$/s, cliff 1 holds for
$t_{exp} \le 3.2$ ms at 15 m and $\le 1.9$ ms at 25 m.

Timestamping enters separately as $T_4$ and $T_6$ in §4: stamping the
frame at exposure start instead of mid-exposure adds $\delta t = t_{exp}/2$.
At 15 m, $\omega = 30^\circ$/s and $\delta t = 10$ ms give 0.079 m, and
$v = 20$ m/s with the same $\delta t$ gives 0.20 m.

### 7. Field of view under pursuit tilt

The bore camera is fixed to the airframe, so every body tilt $\theta$ rotates
the optical axis by $\theta$. A multirotor holding altitude makes horizontal
acceleration only by tilting its thrust vector:

$$
\tan\theta = \frac{a_q + a_{drag}}{g},\qquad a_{drag} = c_d\,v_q^2,
$$

with $a_q$ the commanded horizontal acceleration, $v_q$ the airspeed and
$c_d$ the drag-to-mass coefficient. The lean is capped by the flight
controller's maximum lean angle in all flight modes, settable from $10^\circ$
to $80^\circ$ [14].

**Image shift.** A car at horizontal offset $x$ ahead of the quad, seen from
height $h$, lies at $\alpha = \arctan(x/h)$ from nadir. Tilting the body by
$\theta$ moves its image to

$$
u - c_x = f\tan(\alpha \pm \theta),
$$

so a car directly below shifts by $f\tan\theta$: 195 px at $10^\circ$, 403 px
at $20^\circ$ and 640 px (the full half-width) at $30^\circ$ with the
$60^\circ$ lens.

**The two terms add during pursuit.** To accelerate toward a car that is
ahead, the quad pitches toward it, which swings the downward axis away from
it. Braking for a car that has fallen behind does the same in reverse. A
lagging follower therefore always sees $\alpha + \theta$. For a guidance loop
with stiffness $\omega_n^2$ tracking a car that accelerates at $a_c$, the
steady lag is $x = a_c/\omega_n^2$ and the quad matches $a_c$, so the
beacon's angle from the optical axis is

$$
\beta(a_c) = \arctan\!\frac{a_c}{\omega_n^2 h} + \arctan\!\frac{a_c + c_d v^2}{g} + \arctan\!\frac{\ell}{2h},
$$

where $\ell = 0.33$ m is the beacon length. The car stays in the usable
frame while $\beta \le \beta_{use}$, with $\tan\beta_{use} = k\,\tan\beta_{axis}$,
$\beta_{axis}$ the half field along the pursuit direction and $k$ the usable
fraction of the half-frame. With the 20 % outer margin of the operational
concept ($k = 0.8$), $\beta_{use}$ is $24.8^\circ$ on the long (1280 px) axis
and $16.1^\circ$ on the short (800 px) axis at $60^\circ$ HFOV, and
$20.5^\circ$ / $13.1^\circ$ at $50^\circ$.

Largest car acceleration the frame can hold ($c_d v^2 = 0$, $h = 15$ m):

| Lens | Axis | Tilt only (car at nadir) | $\omega_n = 0.5$ | $\omega_n = 1$ | $\omega_n = 2$ rad/s |
|:--|:--|--:|--:|--:|--:|
| $60^\circ$ | long | $24.2^\circ$, 4.40 m/s² | 1.17 m/s² | 2.54 m/s² | 3.69 m/s² |
| $60^\circ$ | short | $15.5^\circ$, 2.72 m/s² | 0.74 m/s² | 1.61 m/s² | 2.31 m/s² |
| $50^\circ$ | long | $19.8^\circ$, 3.54 m/s² | 0.95 m/s² | 2.08 m/s² | 2.99 m/s² |
| $50^\circ$ | short | $12.5^\circ$, 2.17 m/s² | 0.60 m/s² | 1.30 m/s² | 1.86 m/s² |

At $h = 25$ m the lag term shrinks and the $\omega_n = 1$ values rise to
3.07 m/s² (long) and 1.95 m/s² (short) for $60^\circ$. Tilt alone sets a
hard ceiling, $a_{max} = g\tan(\beta_{use} - \arctan(\ell/2h))$, which no
guidance gain can lift. Cruise drag uses the same budget: the steady lean
$\arctan(c_d v^2/g)$ is subtracted before any pursuit acceleration is
available.

**Field of view or gimbal needed.** Inverting the condition for a design
tilt $\theta_d$ with the car at nadir:

$$
\tan\beta_{axis,req} = \frac{\tan\big(\theta_d + \arctan(\ell/2h)\big)}{k},
\qquad
f_{req} = \frac{n_{axis}/2}{\tan\beta_{axis,req}},
$$

with $n_{axis}$ the pixel count on the pursuit axis. Roll and pitch both
tilt the camera, so the short axis has to cover the same lean unless yaw is
slaved to put the pursuit direction on the long axis.

| Design tilt $\theta_d$ | HFOV if long axis limits | HFOV if short axis limits | $f$ (short axis) | $\sigma_Z$ vs. $60^\circ$ | $Z_{max}$ (§2) |
|:--|--:|--:|--:|--:|--:|
| $10^\circ$ | $26.4^\circ$ | $41.2^\circ$ | 1705 px | 0.65× | 53.3 m |
| $15^\circ$ | $38.6^\circ$ | $58.5^\circ$ | 1144 px | 0.97× | 35.7 m |
| $20^\circ$ | $50.4^\circ$ | $74.0^\circ$ | 850 px | 1.30× | 26.6 m |
| $30^\circ$ | $73.0^\circ$ | $99.6^\circ$ | 540 px | 2.05× | 16.9 m |

A wider lens buys tilt tolerance at the cost of every $f$-dependent term in
§4 and of $Z_{max}$: covering a $30^\circ$ lean on both axes doubles the PnP
range noise and pulls the separable-LED ceiling below the 25 m working
band. A 2-axis roll–pitch gimbal removes $\theta$ from $\beta$ entirely and
leaves only $\arctan(x/h)$; its residual pointing error enters §4 through
$\sigma_{mount}$ in $T_4$ instead of the flight controller attitude. A fixed
forward cant $\theta_0$ recentres the frame at one cruise lean but adds
$\theta_0$ to the offset in hover and in braking.

**Interactions.**

- *Accuracy.* The beacon at $\beta$ from the axis multiplies the angular
  term $T_4$ by $\sec^2\beta$: $1.08\times$ at $16.1^\circ$, $1.21\times$ at
  $24.8^\circ$, $1.33\times$ at $30^\circ$. The horizontal offset in $T_3$ is
  the true $x$, not the image offset, so range noise is not amplified by
  tilt.
- *LED intensity.* The LED's off-axis angle is the line-of-sight angle from
  vertical, $\arctan(x/h)$, which body tilt does not change; $g_\varphi$ in
  §5 depends on lag and car pitch, not on quad lean.
- *Glint.* The glint condition in §5 already carries the tilt:
  $\theta_s \le \Theta/2 + \tau$. A $20^\circ$ pursuit lean widens the sun
  zenith angles that can put a flat-surface glint in frame from
  $19.8^\circ$–$34.2^\circ$ to $39.8^\circ$–$54.2^\circ$, so most daytime
  sun angles become glint-capable while the quad leans toward the sun. A
  wider lens widens the cone further; a gimbal holds it at the hover value.
- *Blur.* Tilt transients add body rate $\omega$; §6 applies with the
  rate of the tilt manoeuvre.

### 8. Open questions

- OV9281 quantum efficiency at 850 nm, full-well capacity and minimum
  exposure for the chosen UVC module; these set $t_{exp}$ in §5.
- Which BP850 passband applies (820–910 nm useful range or 160 nm FWHM).
- Ground reflectance $\rho$ and specular $\rho_s$ for the test sites; no
  numeric source was found.
- Flight controller attitude error $\sigma_\theta$ and yaw error
  $\sigma_\psi$ in hover; $T_4$ dominates the budget and has no sourced
  value.
- Full form of the centroid-precision expression with background [4]; only
  its scaling is in evidence.
- Guidance stiffness $\omega_n$, the quad's drag coefficient $c_d$ and the
  lean limit configured for pursuit; §7 sizes the frame against them.

### 10. Revision History

| Revision | Date           | Author       | Description              |
|:---------|:---------------|:-------------|:-------------------------|
| 1.0 | November 28, 2026 | Claude Opus 5.5 | Initial sizing document, including field of view under pursuit tilt. |

## References

[1] OpenCV, "Camera Calibration and 3D Reconstruction," *OpenCV 4.14.0-pre documentation*. [Online]. Available: https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html. Accessed: Nov. 28, 2026.

[2] OMNIVISION Technologies, Inc., "OV9281: 1/4" B&W 1-Megapixel (1280 x 800) CMOS Image Sensor with OmniPixel3-GS Technology for Computer Vision Applications," OMNIVISION Technologies, Inc., Santa Clara, CA, USA, Product brief, Version 1.4, May 2024.

[3] OpenCV, "Perspective-n-Point (PnP) pose computation," *OpenCV 4.x documentation*. [Online]. Available: https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html. Accessed: Nov. 28, 2026.

[4] R. E. Thompson, D. R. Larson, and W. W. Webb, "Precise nanometer localization analysis for individual fluorescent probes," *Biophys. J.*, vol. 82, no. 5, pp. 2775–2783, May 2002, doi: 10.1016/S0006-3495(02)75618-X.

[5] C. C. Liebe, "Star trackers for attitude determination," *IEEE Aerosp. Electron. Syst. Mag.*, vol. 10, no. 6, pp. 10–16, 1995, doi: 10.1109/62.387971.

[6] European Machine Vision Association, "EMVA Standard 1288: Standard for Characterization of Image Sensors and Cameras, Release 4.0 Linear," European Machine Vision Association, Rep. no. Release 4.0 Linear, Jun. 2021.

[7] ams-OSRAM AG, "SFH 4715AS A01, OSLON Black (850 nm) - 80°, product datasheet," ams-OSRAM AG, Premstaetten, Austria, Version 1.5, Mar. 2024.

[8] National Renewable Energy Laboratory, "Reference Solar Spectral Irradiance: Air Mass 1.5," *Renewable Resource Data Center (RREDC)*. [Online]. Available: https://rredc.nrel.gov/solar/spectra/am1.5/. Accessed: Nov. 28, 2026.

[9] pvlib python Development Team, *pvlib*: Bundled data file pvlib/data/ASTMG173.csv, ASTM G173-03 reference spectra (Version 0.16.1). [Online]. Available: https://pypi.org/project/pvlib/0.16.1/. Accessed: Nov. 28, 2026.

[10] Graftek Imaging Inc., "Midwest Optical BP850-25.5, NIR, Bandpass filter, 820 to 910 nm, filter thread M25.5 x 0.5," *Graftek Imaging product page*. [Online]. Available: https://graftek.com/product/bp850-25-5/. Accessed: Nov. 28, 2026.

[11] Humboldt State University, "Spectral Reflectance," *GSP 216 Online Learning Module, Geospatial Analysis*. [Online]. Available: https://gsp.humboldt.edu/olm/Courses/GSP_216/lessons/reflectance.html. Accessed: Nov. 28, 2026.

[12] D. R. Williams, "Sun Fact Sheet," *NASA Space Science Data Coordinated Archive*. [Online]. Available: https://nssdc.gsfc.nasa.gov/planetary/factsheet/sunfact.html. Accessed: Nov. 28, 2026.

[13] W. Zhang, W. Quan, and L. Guo, "Blurred Star Image Processing for Star Sensors under Dynamic Conditions," *Sensors*, vol. 12, no. 5, pp. 6712–6726, 2012, doi: 10.3390/s120506712.

[14] ArduPilot Dev Team, "Complete Parameter List: Full Parameter List of Copter stable V4.0.5," *Copter documentation*. [Online]. Available: https://ardupilot.org/copter/docs/parameters-Copter-stable-V4.0.5.html. Accessed: Nov. 28, 2026.
