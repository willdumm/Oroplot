# Automatic control points: literature review (November 2026)

The question: which features does the DEM predict that can also be recognised in a single
photo, and how can they be matched to give pixel ↔ 3D-point correspondences (control points,
CPs) for the existing solve? Our setting is a single photo, a rough prior (GPS-grade or
the output of a skyline search, 40–400 m and 0.5–2° off), a DEM as the only map (no
orthophoto, no photo database), and a browser/WASM deployment. The experiment that follows
this review is in [autocp.md](autocp.md).

Every citation was checked against a publisher, proceedings, DOI or catalogue record by web
search in November 2026; "verified" means authors, title, venue and year agree there. The
entries also in [../methods.md](../methods.md) were verified for that document. Where a
detail could not be checked it is marked. Cost figures for models are approximate and come
from the projects' own descriptions unless marked.

## 1. Mountain photo ↔ DEM

**Silhouette edge matching (Baboud et al., CVPR 2011).** The photo's edges are matched
against the silhouettes (occlusion contours) of the DEM rendered at a known position; the
orientation is searched with a robust edge-alignment metric, using every silhouette, not only
the skyline. *Transfers directly:* our renderer already stores every silhouette per azimuth
(`Panorama::ridges()`), so the rendered side is free. The weak point they report, and ours,
is the photo side: edge detectors fire on texture, snow lines and shadows. Cost: an edge
map and a correlation; no learning. This is candidate (a) below.

**Contour words (Baatz et al., ECCV 2012; Saurer et al., IJCV 2016).** Skyline segments are
quantised into "contour words" and indexed over a grid of rendered panoramas covering
Switzerland and the Alps; a query votes for viewpoints, followed by a geometric verification.
*Transfers:* the idea of local, invariant descriptors of curve shape, verified
geometrically. We already tried the global-search version (vote.md: a decent proposal
generator, a poor ranker). For CPs it would only label skyline points, which the skyline
term already uses.

**Learned photo ↔ render descriptors (LandscapeAR: Brejcha et al., ECCV 2020).** A network
trained on photo/render pairs (GeoPose3K-style data) gives local descriptors that match a
photo to a rendered DEM view; matches become 2D–3D correspondences through the render's
depth and go into PnP with RANSAC. *Transfers most directly to candidate (c)*: render at the
estimate, match, lift through depth, solve. Needs a trained model of its own (not a stock
matcher), so it is the most expensive route to reproduce. The same group's **semantic cues
paper (Brejcha & Čadík, 3DV 2018)** estimates orientation from semantic segmentation
(sky/terrain/water...) against rendered labels; and **CrossLocate (Tomešek, Čadík &
Brejcha, WACV 2022)** found that of the renderable modalities (semantics, silhouettes,
depth), rendered depth is the best one to match photos against, and that features learned for
photo ↔ photo matching do not transfer to photo ↔ render. **GeoPose3K (Brejcha & Čadík,
IVC 2017)** is our evaluation data.

**Peak identification apps.** *PeakFinder* (peakfinder.com, app) renders a 360° DEM
panorama with peak labels and lets the user align it with the camera by dragging; we found no
paper on its method. *PeakLens* (Fedorov, Frajberg & Fraternali, "A Framework for Outdoor
Mobile Augmented Reality and Its Application to Mountain Peak Detection", AVR 2016, LNCS,
pp. 281–301, doi:10.1007/978-3-319-40621-3_21; verified) aligns a DEM skyline with a
CNN skyline from the camera, in real time on a phone; the CNN skyline detector paper by
Frajberg, Fraternali & Torres was found in a repository but its venue was not checked
(unverified). **Porzi et al.** ("An automatic image-to-DEM alignment approach for annotating
mountains pictures on a smartphone", Machine Vision and Applications 28:101–115, 2017,
doi:10.1007/s00138-016-0808-0; verified) use a *learned* edge detector for mountain
profiles followed by alignment to the DEM, on a phone. *Transfer:* a small learned
contour/ridge detector is affordable on a phone, so also in WASM.

**User-driven geolocation (Tzeng, Zhai, Clements, Townshend & Zakhor, CVPR Workshops 2013,
pp. 237–244, doi:10.1109/CVPRW.2013.42; verified).** The user traces the skyline; concavity
features of DEM-rendered skylines are indexed over a desert region and matched (about 100 m
on 44 images). *Transfer:* a human in the loop for the photo side, the DEM for the rest:
matches our "ask for a landmark when ambiguous" plan.

**Chippendale, Zanin & Andreatta** ("Re-photography and Environment Monitoring Using a
Social Sensor Network", ICIAP 2009, LNCS, pp. 34–42, doi:10.1007/978-3-642-04146-4_6;
verified through Crossref) align Alpine photos with DEM renders by matching evident
geographic features (ridges, skyline) and then minimising reprojection error; the same group
used aligned photos to check and correct DEMs. *Transfer:* the render-then-align loop is ours.

**Skyline and geometry matching at CVPR/ICCV and robotics venues.**
- SKYLINE2GPS (Ramalingam, Bouaziz, Sturm & Brand, IROS 2010, pp. 3816–3823,
  doi:10.1109/IROS.2010.5649105; verified): urban skylines from upward-facing omnidirectional
  cameras against coarse 3D city models, with a shortest-path skyline extraction for
  degraded images.
- Geometric Urban Geo-Localization (Bansal & Daniilidis, CVPR 2014, pp. 3978–3985,
  doi:10.1109/CVPR.2014.508; verified): correspondence-free, purely geometric. Building
  corners from a DEM give point/ray features, candidate matches go through a two-point pose
  solver, and poses are ranked by projecting the skyline. *Transfer:* the closest analogue
  of "landmark hypotheses + minimal solver + skyline verification" (candidate (b)).

## 2. Cross-modal and cross-view matching

**Ground-to-aerial geolocalisation.** Workman, Souvenir & Jacobs (ICCV 2015, pp.
3961–3969; verified) learn a joint embedding of ground photos and aerial images; SAFA (Shi,
Liu, Yu & Li, NeurIPS 2019; verified) polar-transforms the aerial image so it resembles a
ground panorama before matching (top-1 recall 89.8% on CVUSA). *Transfer:* the lesson is to
warp the map into the camera's geometry before matching; for us the render at the estimate
already does that. These are retrieval methods (where am I within a city-sized area), not
correspondence methods, so they do not give CPs.

**Dense and sparse learned matchers between a photo and a render.**
- LoFTR (Sun, Shen, Wang, Bao & Zhou, CVPR 2021, pp. 8922–8931; verified): detector-free,
  transformer, coarse-to-fine dense matches. About 11 M parameters (from memory; the
  kornia "outdoor" weights are tens of MB). Plausible in ONNX/WASM, a few seconds per pair on
  CPU.
- LightGlue (Lindenberger, Sarlin & Pollefeys, ICCV 2023; verified): sparse matcher on top
  of SuperPoint/DISK/ALIKED keypoints, adaptive depth, Apache-2.0. Small and fast, but
  keypoint detectors trained on photos find few repeatable keypoints on a smooth shaded
  render.
- RoMa (Edstedt, Sun, Bökman, Wadenbäck & Felsberg, CVPR 2024, pp. 19790–19800,
  doi:10.1109/CVPR52733.2024.01871; verified): dense matcher on frozen DINOv2 features,
  state of the art on the extreme-viewpoint WxBS benchmark. Large (DINOv2-L backbone plus
  decoder, hundreds of MB): not browser-sized. A "tiny RoMa" on XFeat exists.
- MASt3R (Leroy, Cabon & Revaud, ECCV 2024, doi:10.1007/978-3-031-73220-1_5; verified):
  matching grounded in 3D pointmaps (DUSt3R), very robust; large (ViT-L) and licensed
  CC BY-NC-SA 4.0, so unusable in a product.

*Transfer:* these handle photo ↔ photo; CrossLocate's finding is that photo ↔ render is a
different problem. A shaded or depth render of the DEM has none of the photo's texture,
snow, forest or haze, and the matchers are trained for appearance. Expect matches only on
strong silhouettes, which candidate (a) gets without a network. This is why we did not
prototype a stock matcher first (see autocp.md, "Why not a learned matcher first").

**Monocular depth.** Depth Anything V2 (Yang et al., NeurIPS 2024; verified; 25 M to
1.3 B parameters), Metric3D v2 (Hu, Yin et al., IEEE TPAMI 46(12):10579–10596, 2024,
doi:10.1109/TPAMI.2024.3444912; verified) and MoGe (Wang et al., CVPR 2025, pp.
5261–5271; verified; affine-invariant point maps). *Transfer:* depth from the photo is the
modality CrossLocate says matches renders best. Two uses: (i) occlusion edges as
discontinuities of predicted depth, a much cleaner "photo ridge map" than raw gradients,
since texture and snow lines have no depth jump; (ii) depth *ordering* across an edge says
which side is nearer, which labels rendered ridges unambiguously. Absolute depth beyond a
few km is unreliable in all of them, so they cannot replace the DEM. Depth Anything V2-Small
(about 25 M parameters, about 100 MB in fp32 and less quantised) is the only one near
browser size; it runs in ONNX Runtime Web (WebGPU/WASM) in public demos (not checked by us).

**Learned edge detectors.** HED (Xie & Tu; arXiv 1504.06375 verified; ICCV 2015 from
memory, venue not confirmed by the search) and DexiNed (Soria, Riba & Sappa, WACV 2020;
verified; trained from scratch on their BIPED dataset). Both give cleaner, thinner edges
than gradients, but are trained on generic boundaries (they still fire on snow lines and
texture boundaries). A few to tens of MB; ONNX-exportable. Porzi et al. trained a contour
detector for exactly this task.

## 3. Terrain- and map-relative navigation (the requested analogues)

**TERCOM** (Golden, "Terrain Contour Matching (TERCOM): A Cruise Missile Guidance Aid",
Proc. SPIE 238, Image Processing for Missile Guidance, 1980, doi:10.1117/12.959127;
verified; full text not read). A radar altimeter measures a 1D terrain-height profile along
the track; it is correlated (mean absolute or squared difference) against a stored map
over a grid of along/cross-track offsets around the INS estimate, and the best offset
corrects the INS. Mission planners pick *fix areas* where the terrain is rough and unique
enough for a good fix. **DSMAC** (Carr & Sobek, "Digital Scene Matching Area Correlator
(DSMAC)", same SPIE volume, doi:10.1117/12.959130; verified; overview in Irani & Christ,
Johns Hopkins APL Technical Digest 15(3), year not checked) correlates a 2D sensed image of
the ground with stored reference scenes near the target; the references have to be
prepared for the expected season and time of day because scene contrast changes.

**Bayesian terrain navigation** (Bergman, Ljung & Gustafsson, "Terrain navigation using
Bayesian statistics", IEEE Control Systems Magazine 19(3):33–40, 1999,
doi:10.1109/37.768538; verified): a point-mass filter represents the multi-modal position
posterior on a grid; its shape says how good the fix is. Its weakness is cost in many
dimensions.

**Magnetic anomaly navigation.** Canciani & Raquet ("Absolute Positioning Using the
Earth's Magnetic Anomaly Field", NAVIGATION 63(2):111–126, 2016, doi:10.1002/navi.138;
verified): scalar magnetometer readings along the flight path matched to an anomaly map with
a particle filter aiding the INS; accuracy depends on map quality and altitude (the
dissertation reports about 13 m DRMS at low altitude). The MIT/USAF MagNav challenge
(Gnadt et al., "Signal Enhancement for Magnetic Navigation Challenge Problem",
arXiv:2007.12158, 2020; verified) is about removing the aircraft's own field before matching:
the measurement model, not the matcher, is the hard part.

**Gravity-map matching.** Underwater gravity-aided INS matches gravimeter readings to a
gravity anomaly map, classically with ICCP (iterated closest contour point: each reading
defines an iso-contour on the map, and the track is iteratively moved onto the nearest
points of those contours by a rigid transform, as in ICP), or with point-mass and Viterbi
filters. Reviews also stress suitable-area selection and the anomaly map's
characteristics. (Several papers found; none read in full, so no single citation is given:
unverified.)

**Planetary terrain-relative navigation.** The Mars 2020 Lander Vision System (Johnson,
Aaron, Chang, Cheng, Montgomery et al., "The Lander Vision System for Mars 2020 Entry Descent
and Landing", AAS Guidance and Control Conference 2017, AAS 17-036; record verified on
NASA NTRS, author list truncated there) matches descent images to an orbital map (built from
MRO CTX imagery: Cheng, Ansar & Johnson, Earth and Space Science 2021; verified), first a
coarse match of a few large patches over the whole uncertainty, then fine matching of many
small landmark patches warped into the camera's view with the current estimate, fused
with the IMU. It was the first use of a reference map during Mars EDL; targeting accuracy
was about 5 m (map paper). Crater-based navigation (Maass, Woicke, Oliveira, Razgus &
Krüger, "Crater Navigation System for Autonomous Precision Landing on the Moon", J.
Guidance, Control, and Dynamics 43(8):1414–1431, 2020, doi:10.2514/1.G004850; verified
through DLR and secondary listings) switches between crater matchers by navigation state:
"lost in space" identification by geometric invariants of crater constellations when the
prior is poor, and projection of catalogue craters with the predicted pose plus a local
search when it is good.

**Bathymetric TRN for underwater vehicles** (survey: Melo & Matos, "Survey on advances on
terrain based navigation for autonomous underwater vehicles", Ocean Engineering 139:250–264,
2017; verified; Nygren & Jansson, "Terrain navigation for underwater vehicles using the
correlator method", IEEE J. Oceanic Engineering 29(3):906–915, 2004; verified): multibeam
sonar patches are correlated against a bathymetric map, with point-mass or particle filters;
flat seabed gives no fix, and the filters must stay multi-modal until the terrain
disambiguates.

**UAV localisation against maps.** Goforth & Lucey ("GPS-Denied UAV Localization using
Pre-existing Satellite Imagery", ICRA 2019; verified): CNN features trained on satellite
imagery to be invariant to season and viewpoint, aligned frame-to-map, with a joint
optimisation over adjacent frames (under 8 m average error at 200 m altitude). Chen, Wu,
Mueller & Sreenath ("Real-time Geo-localization Using Satellite Imagery and Topography for
Unmanned Aerial Vehicles", IROS 2021, arXiv:2108.03344; verified): offline, render images
and depth from satellite imagery draped on topography at candidate poses; online, retrieve,
then match local descriptors and lift the matches through the rendered depth to 2D–3D
correspondences for a PnP. That is candidate (c) with an orthophoto we do not have.

### Transferable ideas

1. **Correlate a predicted signal against the measurement, in a window set by the prior.**
   TERCOM (1D profile), DSMAC and LVS (2D patches) all search offsets around the INS estimate,
   no wider. *Ours:* slide each rendered silhouette segment over a window whose size follows
   the expected parallax (`f · σ_pos / d`), not a global search.
2. **Many small local matches, then a consistency step.** LVS uses many small landmark
   patches, crater navigation uses catalogue craters, ICCP uses contours; outliers are
   removed by a geometric fit. *Ours:* one CP per short silhouette segment, then the robust
   solve (Huber plus inlier re-classification) or a RANSAC over CP sets.
3. **Warp the map into the sensor's geometry before matching** (LVS homography warp, SAFA's
   polar transform, render-at-estimate in LandscapeAR and Chen et al.). We render at the
   estimate for free.
4. **Two modes by prior quality** (crater navigation; TERCOM's acquisition vs track): an
   invariant/hashing mode when lost (our vote.md) and a project-and-search mode when the
   prior is good. CP detection belongs to the second mode: it refines combo's answer.
5. **Map distinctiveness decides the fix** (TERCOM fix-area selection, gravity
   suitable-area selection, bathymetric flat-seabed failures). *Ours:* the skyline's
   40–400 m valleys are exactly a non-distinctive "fix area". Near silhouettes have the
   parallax that distinguishes positions, so their CPs are worth most; we should predict
   the information content (Fisher information of the CPs about position) from the render
   and report it, rather than trust every fix.
6. **Keep the posterior multi-modal until the data disambiguates** (point-mass and particle
   filters in TERCOM-era TAN, MagNav, bathymetric TRN). *Ours:* score CP evidence over
   combo's place set or a grid of positions rather than committing to one place and
   refining it.
7. **The measurement model is often the hard part** (MagNav's aircraft field, DSMAC's
   season-specific references). *Ours:* the photo-side detector (which edges are terrain
   silhouettes) and DEM error near the camera are the analogues.

## 4. Ranked shortlist for our setting

Ranked by expected value for the cost, given a single photo, a prior good to 40–400 m,
DEM-only data and a browser target.

| rank | approach | photo side | map side | model size | expected value | risk |
|---|---|---|---|---|---|---|
| 1 | **(a) Silhouette-segment chamfer at the estimate** (Baboud + LVS + ICCP ideas): slide each rendered silhouette segment over a parallax-sized window against a photo edge map; one CP per distinctive segment; robust solve; iterate | gradient edges | `Panorama::ridges()` | none | medium–high if the photo's silhouettes are visible | photo edges are noisy; straight ridges ambiguous |
| 2 | (a) with a **better photo-side ridge map**: monocular-depth discontinuities (Depth Anything V2-Small) or a learned contour detector (Porzi et al., DexiNed) | small CNN/ViT | same | ~5–100 MB | high if (a) is photo-limited | browser runtime; model licence |
| 3 | **Landmark tracking** (crater "tracking mode", Bansal & Daniilidis): project distinctive DEM landmarks (peaks, cols, silhouette junctions and ends) and search locally with a curve-shape descriptor; RANSAC over CP subsets | edges / skyline | peaks, junctions | none | medium; fewer, more reliable CPs | few landmarks per photo |
| 4 | **Learned photo ↔ render matching** (LandscapeAR, Chen et al.; stock LoFTR/RoMa on a depth render) | learned | shaded/depth render | 45 MB (LoFTR) to >1 GB (RoMa, MASt3R) | uncertain: stock matchers are trained for photo ↔ photo (CrossLocate) | large models; would need training on GeoPose3K-like pairs |
| 5 | **Multi-modal scoring** (point-mass filter): evaluate CP evidence over combo's place set or a position grid, not only at one estimate | any of the above | — | none | high where the valley is the problem | solver work (overlaps the ctrl workspace) |

We prototyped rank 1 and measured its photo-limited ceiling with an oracle edge map from
the GeoPose3K depth map, which stands in for a perfect rank-2 detector: see
[autocp.md](autocp.md).
