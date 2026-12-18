# Reading Ping360 images and estimating position

Start with one question when you see a bright mark. **How long did the sound travel before the receiver heard it?** The image gives you a bearing and a delay converted to distance. Finding the surface that produced that delay takes more evidence.

[Read a scan](#read-a-scan) · [Reflection and scattering](#reflections-and-multipath) · [Refraction and diffraction](#refraction-and-diffraction) · [Locate the sonar](#locate-the-sonar) · [Locate an object](#locate-an-object) · [Experiments](#experiments)

For individual buttons see the [control guide](controls.md). For equations, code and data flow see the [system guide](simulator-system.md).

## Read a scan

![Aligned top view and unfiltered combined sonar image of a pool with 20 objects](figures/pool-raw.png)

The left panel knows the scene. The right panel plots the simulated receiver samples. The green crosses on the right are **evaluation overlays** from Coords. Switch back to Play to judge the image without those clues.

1. **Start at the centre of the circle.** This is the sonar. Local +X points up and +Y left. Use Top and Align sonar to compare directions across panels. The two panels have different scales.
2. **Read distance radially.** With a 50 m outer ring the rings are 12.5 m apart. Here the sonar is centred in a 50 × 25 m pool. The side walls touch the first ring on the left and right. The end walls touch the second ring above and below. The pool occupies only part of the listening window.
3. **Read one spoke.** Click the upper wall and open Profile. Moving outward along one bearing means listening later after the same ping. A peak near 25 m represents about 33.8 ms of travel. The thin selection line and circle are interface marks.
4. **Compare neighbouring bearings.** A real wall can make a long line even when individual echoes fluctuate. Isolated speckles outside the rectangle can come from receiver noise. Structured returns beyond a wall can come from longer acoustic paths. Toggle Multipath and Volume to inspect the simulation labels. A real Ping360 supplies no such labels.
5. **Check the left panel mode.** Wavefront shows where a pulse has travelled at one instant. Ray paths follows selected routes that reach the receiver. The right image collects many delays and bearings. Watching a pulse disappear from the animation tells you little about which echoes passed the receiver threshold.

The two screenshots in this guide use the same stationary scene. Start from [pool.cfg](../examples/pool.cfg), choose 20 objects, irregular mix, obstacle seed 45, diffraction on and the 8-bit trial. Keep the display noise filter off. The geometry and receiver levels are simulation choices.

## Time of flight and apparent range

An active sonar emits a short acoustic pulse and listens for returning energy. The Ping360 rotates a single transducer mechanically. Each ping produces a series of return-strength samples at one head angle. The nominal beam spans 2° horizontally and 25° vertically, so a heading is a narrow horizontal sector with much less information about elevation. In the simulator the fan is sampled with weighted rays. The example uses 3 horizontal × 11 vertical rays per heading. [Ping360 specifications](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/) · [Ping360 protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/)

In monostatic sonar, the transmitter and receiver share essentially the same location. With constant sound speed $c$, the arrival time $t$ is set by the sum of the outward and return path lengths, $L_{\mathrm{out}}$ and $L_{\mathrm{ret}}$. The display converts that time to **apparent range** $r_{\mathrm{app}}$ by assuming a straight round trip.

$$
L = L_{\mathrm{out}} + L_{\mathrm{ret}},
\qquad
t = \frac{L}{c},
\qquad
r_{\mathrm{app}} = \frac{ct}{2} = \frac{L}{2}.
$$

For a wall 5 m away at normal incidence, both legs are 5 m. At the example sound speed, the expected delay is

$$
t = \frac{5\,\mathrm{m} + 5\,\mathrm{m}}{1480\,\mathrm{m/s}}
  \approx 6.76\,\mathrm{ms}.
$$

For a fixed measured delay, a 1% error in the assumed sound speed produces a 1% error in estimated range. For a path with several reflections, the same conversion still gives half the travelled distance. Its displayed location can therefore lie beyond the wall that first reflected the sound.

## Beamwidth and angle sampling

The mechanical heading changes in increments of 0.9°. That increment determines where adjacent profiles are centred. Beamwidth determines the angular region that can contribute to a single profile. A reflector can appear in neighbouring headings because the horizontal beam is about 2° wide.

For a flat cross-section perpendicular to the beam axis at distance $r$, an angular width $\theta$ gives an approximate footprint width $W$:

$$
W(r,\theta) = 2r\tan\!\left(\frac{\theta}{2}\right).
$$

At 5 m, that gives about **0.17 m horizontally** and **2.22 m vertically** for the nominal fan. This calculation treats the beam edges as geometric limits. The actual response varies smoothly across direction, while the default simulator uses a uniform fan. The optional tapered mode extends the sampled region and gradually reduces the weight toward its edges. A polar image collapses the elevation dimension, so returns from different heights can land at the same displayed heading and range. [Ping360 specifications](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/)

## Reflections and multipath

A smooth surface produces specular reflection. For an incoming unit direction $\mathbf d$ and a unit surface normal $\mathbf n$, the dot product gives the signed normal component. Subtracting that component twice reverses it and preserves the tangential component.

$$
\mathbf d_{\mathrm{ref}}
= \mathbf d - 2(\mathbf d\cdot\mathbf n)\,\mathbf n.
$$

A specular echo reaches a monostatic receiver from a single flat wall most readily near normal incidence. At an oblique angle the reflected ray can miss the receiver. Surface roughness spreads some energy away from the specular direction, which can produce a return even when the specular ray misses. Particles or bubbles give rise to volume scattering inside the water. The viewer traces geometric paths and adds an approximate edge contribution when enabled. It does not calculate the oscillating pressure field. [Aalto University, geometrical acoustics](https://research.cs.aalto.fi/acoustics/virtual-acoustics/research/room-acoustics-modeling/69-geometrical-acoustics.html)

The wavelength $\lambda$ is set by sound speed and acoustic frequency $f$.

$$
\lambda = \frac{c}{f}
= \frac{1480\,\mathrm{m/s}}{750\,000\,\mathrm{Hz}}
\approx 1.97\,\mathrm{mm}.
$$

Roughness matters relative to this wavelength and to the direction of incidence. For example, the same height variations introduce smaller reflected path differences at grazing incidence than at normal incidence. The simulator uses an exponential coherent-energy factor based on this relationship. Its fitted inputs would need measured pool data to support quantitative echo-strength predictions. [TU Delft, interaction of sound with the seafloor, §4.2.3](https://ocw.tudelft.nl/wp-content/uploads/Reader_chapter_4_01.pdf)

### What does diffuse scattering mean?

Imagine aiming at a tiled wall from the side. On a smooth patch, most reflected energy travels in the mirror direction. The receiver can miss a very strong reflection. Height variations across the illuminated patch change the distances travelled by different parts of the wave. Their phases line up less well in the mirror direction and some reflected energy spreads into other directions. This is **diffuse scattering**, sometimes called diffusion in discussions of room acoustics. Some of it can reach the sonar.

At 750 kHz the wavelength here is about 2 mm. A wall can look smooth to us while variations of tenths of a millimetre matter acoustically. In the simulator's [roughness model](simulator-system.md#weight-accepted-paths), a wall with 0.15 mm RMS height retains about 40% in the coherent factor at normal incidence. At 60° from the normal it retains about 80%. These are factors before losses and receiver geometry. The remaining share does not all reach the sonar.

That distinction explains two observations. A rougher wall can become easier to follow across headings while its brightest head-on return weakens. And a green dot under Wavefront can travel away from the sonar without ever producing a measurable echo. The green dots sample possible directions. The numerical receiver evaluates connections separately.

### What scatters inside the water?

Small bubbles and suspended material can send energy back before sound reaches a wall. The simulator separates a distributed water background from optional discrete point scatterers. Current shifts that pattern over time. Receiver noise can also brighten bins where there was no acoustic return. Inspect Volume, then All with receiver effects off, to separate these causes.

Many delayed contributions can overlap and form a decaying background called reverberation. A visible second wall is one possible structured multipath effect. A diffuse background can hide a weak object without drawing a second outline. See [DOSITS on scattering](https://dosits.org/tutorials/science/tutorial-scattering/) and [reverberation](https://dosits.org/science/movement/how-does-sound-move/reverberation/).

## Refraction and diffraction

| Effect | What changes physically | What the simulator shows |
| --- | --- | --- |
| Reflection | Sound returns from a boundary into the water | Reflected front and possible return routes |
| Diffuse scattering | A surface redistributes reflected energy across directions | Green direction samples and weighted diffuse returns |
| Refraction | A change in sound speed bends propagation | Optional local layer on direct diffuse object echoes. The bulk water is uniform |
| Diffraction | A wave spreads around an edge into a geometric shadow | Optional single-edge detour on a blocked diffuse return |

### Refraction separates speed error from path bending

Suppose one part of a wavefront enters slower water first. That part advances less while the rest continues faster. The front turns, and the ray bends toward the slower region. Temperature layers can create a continuous speed gradient. At a sharp interface between two fluids, Snell's law relates the angles measured from the interface normal to the two sound speeds through $\sin(\theta_1)/c_1 = \sin(\theta_2)/c_2$. A ray entering straight along the normal can change speed without turning. See [DOSITS on shallow-water propagation](https://dosits.org/science/advanced-topics/shallow-water-propagation/).

A uniform speed error is different. If the real round trip to a wall 25 m away takes 33.78 ms at 1480 m/s and the processor assumes a speed 1% higher, it plots the wall at 25.25 m. The ray can be perfectly straight. Changing the simulator's single speed changes both timing and conversion. To isolate a calibration error, keep the delays fixed and change only the conversion, as in the [range-scale experiment](benchmarks/README.md#receiver-sensitivity-2026-12-13). Current does not create a refracting sound-speed profile.

### Why a shadow can contain energy

A finite object blocks some direct paths. Sound can still reach the region behind it around an edge, via another wall, or above or below the object within the vertical fan. The first mechanism is diffraction. The others can fill the shadow even with diffraction disabled. A short wavelength relative to the obstacle generally gives a sharper geometric shadow.

An object by itself does not imply a change in the speed of the surrounding water. **Settings → AUV → Object refraction** tests a hypothetical layer with a different speed. See [DOSITS on refraction](https://dosits.org/science/movement/how-does-sound-move/refraction/) and the [implemented approximation](simulator-system.md#local-refraction).

In Scatter, Diffraction allows a diffuse return blocked on its way home to travel via a visible edge. The longer route arrives later and with reduced weight. It cannot illuminate every shadow. It leaves the outgoing Wavefront unchanged. Inspect the return kind in Details instead. The [system guide](simulator-system.md#decide-whether-an-echo-reaches-the-receiver) gives the limits of this approximation.

![Pool plan with a straight round trip and an extra wall reflection, beside a pulse whose overlap contributes 56% and 44% to adjacent range bins](figures/paths-and-bins.png)

**Left.** The straight path is 14 m in total and appears at 7 m. The dashed return via the upper wall gives a total path of about 17.63 m and appears at 8.82 m. This sketch isolates geometry. The dashed path arrives about 49° off the outgoing axis, which puts it outside the example receiver beam for that heading. Real echoes that do pass the receive gate can overlap at the same apparent range. Bright points and extended wall-like patterns can therefore arise from more than one reflection.

## Echo strength and two-way loss

An ideal point scatterer in freely spreading sound receives intensity proportional to the inverse square of its distance from the transmitter. The scattered sound spreads again on its way to the receiver. For equal leg lengths $r$, the resulting scaling is

$$
\frac{1}{L_{\mathrm{out}}^2}\frac{1}{L_{\mathrm{ret}}^2}
=\frac{1}{r^4},
\qquad L_{\mathrm{out}}=L_{\mathrm{ret}}=r.
$$

Under those assumptions, doubling range reduces intensity to one sixteenth, about 12 dB down before absorption. Absorption adds loss along both legs. The simulator represents that factor as $\exp(-\alpha L)$, with an energy attenuation coefficient $\alpha$ in inverse metres. Extended walls and pool reverberation can depart from simple point-scatterer scaling. The model combines spreading with route-specific reflection, scattering and capture terms. The real hardware supplies sampled return-strength bytes shaped by receiver response and gain. [Ainslie and Leighton, active sonar equation and two-way propagation loss, pp. 27–28](https://eprints.soton.ac.uk/398067/) · [Ping360 protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/)

## Pulse duration, range bins and the image

The simulator spreads each in-window arrival over a causal rectangular pulse. The pulse width on the range axis, $w$, comes from the transmit duration $\tau$. The bin spacing $\Delta r$ comes from the maximum range $R_{\max}$ and the number of bins $N$.

$$
w = \frac{c\tau}{2}
= \frac{1480\,\mathrm{m/s}\ \cdot\ 20\,\mu\mathrm{s}}{2}
= 14.8\,\mathrm{mm},
\qquad
\Delta r = \frac{R_{\max}}{N}
= \frac{50\,\mathrm{m}}{1200}
\approx 41.7\,\mathrm{mm}.
$$

Pulse width sets how far one arrival spreads in this model, and bin width sets how finely that spread is sampled. A short pulse can still cross a bin boundary. Two arrivals can also add energy to the same bin. Actual range resolution depends on the waveform, bandwidth and receiver processing as well as the sample interval.

**Right panel above.** In the older 20 m / 600-bin example with 33.3 mm bins, the 14.8 mm pulse starts just before a bin boundary. About 56% of its energy falls in the first bin and 44% in the next. The simulator assigns energy by this overlap and clips pulse tails at the maximum range. An arrival outside the receive window contributes zero to the profile.

![Polar plot of combined simulated returns across 400 headings, with wall-like traces and scattered points](figures/example-scan.png)

Each radial slice is a profile from one stationary heading. The plot uses `total_intensity` from an older 20 m range configuration at revision `2c57e17`, before analytic single-wall returns were added. For a bin with combined energy $E>0$, the plotted level uses the maximum combined energy $E_{\mathrm{peak}}$ across the entire scan.

$$
D = 10\log_{10}\!\left(\frac{E}{E_{\mathrm{peak}}}\right)\,\mathrm{dB}.
$$

The strongest bin is therefore 0 dB. At −20 dB a bin has 1% of the peak energy. The plot shows an 80 dB span, and rings mark 5 m increments of apparent range up to 20 m. The inner rectangle follows the main wall returns, while extra traces and dots illustrate multipath and particle returns. A new scan can have a different peak, so equal colours across scans can represent different energies.

## Locate the sonar

![Estimated pool for the same scan, with four fitted walls, 20 candidates, seven matches and zero tracks](figures/pool-estimate.png)

### From a line to a position

The circle stays centred on the sonar when you move. Watch the **walls move relative to the centre**. The algorithm looks for the same pattern that you see.

1. Combine the strength channels. Keep up to 24 strong local peaks per heading across the listening window. A noise spike and a real reflection compete on signal evidence.
2. Convert each range and bearing into a point in the horizontal plane. For bearing $a$ and apparent range $r$, the coordinates are $(r\cos a,r\sin a)$. This projection loses height information.
3. Try several orientations for a rectangle. A wall produces points with nearly the same distance **along its normal**, even though their radial ranges differ. Count supporting headings, check gaps and refine the lines. The viewer supplies the known pool length and width to test opposing pairs. A convincing line alone can still be a ghost.
4. Use the centre between opposite walls as the reference. White segments show the fitted wall support. Retained pixels come from measured bins near predicted wall ranges. Relaxed, Balanced and Strict change how much support is required and how wide a region is retained.

For a level sonar aligned with the pool, suppose the wall behind is 30 m away and the wall ahead is 20 m away. Their sum matches the known 50 m length. The sonar is closer to the positive wall, so its offset is **(30 − 20) / 2 = +5 m**. Repeat across the pool for Y. One supported pair constrains one axis. Moving parallel to a single long wall can leave its distance unchanged.

### Why centimetres can be misleading

A 4.17 cm bin describes one range sample. Many bearings place slightly different constraints on the same straight line. A fitted line can have finer precision than one bin. But a shared scale error, an incorrect wall pair or biased heading can affect many observations together. More samples need not remove that bias.

In the image, RMS 0.025 m measures scatter around fitted walls. Current error compares the inferred position with simulated truth. A displayed 0.0 cm is rounded. A low residual can occur for a clean but incorrect rectangle. Check missing fixes and worst errors alongside the median.

### What changes outside the pool?

| Available reference | What a scan can establish | Remaining ambiguity |
| --- | --- | --- |
| Known rectangular pool | Centre-relative displacement along supported wall axes | Symmetric walls can leave heading or axis identity ambiguous |
| One long quay wall | Perpendicular distance and wall orientation | Position along the wall |
| Unmapped stationary structures seen repeatedly | Relative motion if features can be matched | A global origin and heading require an external reference |
| Open water without stable returns | No wall-based position fix | Motion estimates accumulate drift between independent fixes |

A known pool gives a geometric reference. It does not give the estimator the sonar's current XY coordinates. The viewer uses simulated truth for scoring, exact relative poses for motion correction, and simulated motion for some continuity checks. These advantages matter when interpreting results.

For underwater navigation, an inertial measurement unit measures acceleration and rotation. A bottom-locked Doppler velocity log measures velocity relative to the bottom. Integrating these measurements can bridge gaps but errors accumulate. A surveyed acoustic beacon system, a match to a georeferenced map or a surface satellite fix can anchor position. These are possible extensions beyond the current wall estimator. See [MBARI’s seafloor mapping AUV](https://www.mbari.org/technology/seafloor-mapping-auv/).

## Locate an object

A wall fit can be excellent while individual objects remain hard to locate. Walls extend over many bearings. A small object at 20 m can share a beam about 70 cm wide with another reflector.

### Look for a bright face and a dark region behind it

Read from the centre outward. An echo may rise sharply at the front surface. Behind it, the object blocks paths that would otherwise return background energy. A sustained drop across neighbouring bearings suggests a shadow. A quiet patch alone could also mean that the beam missed a reflector or the receiver clipped a weak signal.

| Evidence | What the detector looks for | Typical ambiguity |
| --- | --- | --- |
| Echo | Groups of nearby strong peaks inside the fitted pool | Multipath can produce another cluster |
| Shadow | A consistent leading edge followed by weaker returns | Other paths can fill the shadow |
| Contour | Connected contrast edges, straight runs and corners | Two nearby surfaces can look like one L-shaped object |

Enabling several methods lets nearby evidence support one candidate. They use the same measurements, so agreement is useful but correlated. Invert raw contrast helps the eye inspect dark areas. Stack 3 still scans takes a median at each bearing and range for the combined image and contour input. A spike appearing once can vanish. An echo repeated at the same location survives, even if it is multipath.

### Read the counters in the screenshot

- **20 candidates** are proposed positions from one scan. There are also 20 simulated objects. The equal counts are coincidental.
- **Scan 7/20** means seven distinct proposals could be paired with distinct simulated objects within 1 m of their horizontal footprints. Thirteen proposals remain unmatched and thirteen objects have no match. The scorer uses the true sonar pose to evaluate these local proposals.
- **Mean 16.0 cm** averages centre errors for those seven matches. Misses contribute no distance. A return exactly on the face of a 2 m wide box can be 1 m from its centre.
- **Tracks 0/20** means no track has accumulated enough history. Replaying the same cached ping cannot confirm it. At the default threshold, four uninterrupted hits raise a new track from 30% to about 76%. Shadow-only tracks also need a changed viewpoint.

As the sonar moves, repeated observations are transformed into pool coordinates. A stationary object should stay close to one location in that frame. A ghost can move or disappear, although stable ghosts can persist. Errors in the sonar position also shift the object map. Compare Scan and Tracks separately. A track score describes persistence, while centimetres describe a geometric error.

## Experiments

| Try this | Watch for | Interpretation |
| --- | --- | --- |
| Move sonar 2 m along +X in the empty example pool | Forward wall moves 2 m nearer, opposite wall 2 m farther | Their sum stays constant and their difference changes by 4 m |
| Compare Direct, Multipath and All without moving | Extra outlines in All | Delayed paths share the same range axis as direct echoes |
| Enable 8-bit trial, then alternate Display noise filter Off and Strong | Background disappears but Coords stays unchanged | Pixel suppression happens after estimation |
| Play Object orbit with one selected object | Compare centre error and footprint gap from different angles | The bright face can change as the object stays still |
| Capture By angle and open Compare motion with History off | Walls may straighten while streaks or gaps remain | Reprojection uses simulated motion and cannot recreate missing measurements |

For a reproducible comparison, keep the scene and receiver seeds fixed and change one control at a time. The [receiver benchmark](benchmarks/README.md#receiver-sensitivity-2026-12-13) illustrates why a whole preset can give a different conclusion from changing only the 8-bit stage.
