# No-skyline detection, occluder handling, and reusable open-source code for mountain skyline detection

Scope: (a) deciding that a photo has no visible skyline; (b) handling occluders (aircraft wing/strut/window frame, clouds, haze); (c) open-source code worth reusing. Context: single photo + DEM pose estimation by skyline matching; many photos taken from a small aircraft; hand-built detector traces cloud edges when no skyline is visible.

Verification note: GitHub repo metadata (licence, language, last push, stars) was read directly from the GitHub API on 2026-12-10. Paper claims marked "(search summary)" came from search-engine snippets and were not read in the full text; treat them as lower confidence.

## 1. Horizon-absent / no-skyline detection and confidence in horizon detection

### Takeaway
Very little published work treats "no skyline in this image" as a first-class output. The few that do (UAV horizon trackers, one CVIU 2019 paper) use a confidence score on the best-found boundary plus a threshold, which is the same thing the project already tried and found not to separate cases. Mountain-geolocalization papers mostly sidestep the problem with a user in the loop or curated query sets. A benchmark dataset (GeoPose3K) does contain many images without a visible skyline, so it could be used to measure a no-skyline classifier.

### Cited Findings
- Ahmad et al., "edgeless" horizon detection (Computer Vision and Image Understanding, 2019, DOI 10.1016/j.cviu.2019.102879): reportedly attaches a confidence level to the found horizon, "which can be used to confirm the presence or absence of a horizon line", and handles partial horizon lines (search summary; the PDF text layer could not be extracted, so the mechanism is unverified) — [CVIU 2019 PDF](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)
- Ettinger et al., "Vision-guided flight stability and control for micro air vehicles": a sky/ground split chosen to minimise within-region colour covariance; reports horizon identification at 30 Hz with >99.9% correct identification and discusses the case where no horizon is visible (search summary) — [Ettinger PDF](https://www.eecis.udel.edu/~cer/arv/readings/paper_ettinger.pdf)
- nsbradford/HorizonCV implements Ettinger's criterion, F = [det(G) + det(S) + (sum eig G)^2 + (sum eig S)^2]^-1 over ground/sky colour covariances, and lists "Extreme attitude detection (when no horizon is visible)" and Kalman filtering as features (read from the README via GitHub API) — [nsbradford/HorizonCV](https://github.com/nsbradford/HorizonCV)
- US patent US12122511 (horizon detection for an aircraft) describes per-characteristic scores reflecting "a probability of a valid true horizon" aggregated into a total confidence (search summary of a patent, not peer reviewed) — [US12122511](https://patents.google.com/patent/US12122511)
- Maritime horizon detection: blurry sky/sea boundaries and occlusion by vessels/islands degrade detection; the Taihu dataset work thresholds a per-pixel CNN confidence map with non-maxima suppression (search summary) — [Coarse-Fine-Stitched, Sensors 2018](https://pmc.ncbi.nlm.nih.gov/articles/PMC6163531/)
- IceHorizon (arXiv 2608.07018, 2026): all tested horizon detection methods did better on ship-based than drone-based videos (search summary) — [IceHorizon](https://arxiv.org/pdf/2608.07018)
- GeoPose3K: a follow-up skyline paper states that many GeoPose3K images do not have visible skylines, making it hard for skyline extraction, and that scene-parsing networks fine-tuned for sky segmentation outperformed purpose-built skyline detectors there (search summary) — [Ahmad et al., arXiv 2107.10997](https://arxiv.org/abs/2107.10997); dataset: [GeoPose3K page](https://cphoto.fit.vutbr.cz/geoPose3K/), Brejcha and Čadík, Image and Vision Computing 2017, DOI 10.1016/j.imavis.2017.05.009 — [paper PDF](https://www.fit.vut.cz/research/publication-file/11463/geoPose3K_submission.pdf)
- Mountain geolocalization systems rely on user-in-the-loop skyline extraction or semi-automatic segmentation: Saurer, Baatz, Köser, Ladický, Pollefeys, "Image Based Geo-localization in the Alps", IJCV 116:213–225 (2016) add a semi-automatic dynamic-programming skyline segmentation and test >1,000 queries across Switzerland — [IJCV 2016](https://doi.pangaea.de/10.1007/s11263-015-0830-0); Baatz et al. ECCV 2012 — [ECCV 2012](https://link.springer.com/content/pdf/10.1007/978-3-642-33709-3_37.pdf); Tzeng et al. CVPRW 2013 have the user trace the skyline manually — [CVPRW 2013](https://openaccess.thecvf.com/content_cvpr_workshops_2013/W07/html/Tzeng_User-Driven_Geolocation_of_2013_CVPR_paper.html)
- Ahmad, Campr, Čadík, Bebis, "Comparison of Semantic Segmentation Approaches for Horizon/Sky Line Detection" (IJCNN 2017; arXiv 1805.08105): compares two dedicated skyline methods against FCN and SegNet fine-tuned for sky segmentation on ~3,000 images across geography, weather, lighting and season, and argues for learned (non-linear) sky segmentation — [arXiv 1805.08105](https://arxiv.org/abs/1805.08105)
- Horizon Lines in the Wild (Workman, Zhai, Jacobs, BMVC 2016): ~100K images with SfM-derived labels of the geometric horizon line (vanishing line), plus a CNN that regresses it — [HLW dataset](https://mvrl.cse.wustl.edu/datasets/hlw); [arXiv 1604.02129](https://arxiv.org/abs/1604.02129v1)

### Inferences
- A per-image confidence threshold on the best boundary is the only "no horizon" approach in the literature found. The project's negative result (frame-level confidence/blueness/contrast do not separate real from cloud-traced lines) is consistent with no published solution, not a missed trick.
- The most promising route is to make "no skyline" a model output rather than a threshold: e.g. a sky/non-sky segmentation network (learned; GeoPose3K results favour these) whose sky mask is checked against the DEM prediction (Section 3). A photo with no sky pixels (or with sky only above a cloud layer the DEM says should be terrain) is "no skyline".
- HLW's "horizon" is the geometric horizon (pitch/roll), not the terrain skyline; it is useful as a pitch/roll prior even when no skyline is visible, not as a skyline detector.
- GeoPose3K could serve as a labelled test set for the no-skyline decision, since it has per-image sky segmentation and depth, and includes images without a visible skyline.

### Gaps
- Could not read the CVIU 2019 paper text (PDF text extraction unavailable); exact title, how confidence is computed, and the threshold for absence are unverified.
- Found no paper that classifies "skyline visible / not visible" for mountain photos specifically, or reports precision/recall for that decision.
- Did not verify Ettinger's no-horizon handling in full text.

## 2. Rejecting wrong skylines at the pose-solve level (DEM consistency, robust matching, use of the DEM prediction)

### Takeaway
Aircraft horizon-profile navigation (Dumble and Gibbens; Grelsson and Felsberg / Saab) already uses a DEM-predicted horizon to refine or validate the detected one. Mountain geolocalization adds ridge lines and geometric-consistency scoring to rank poses when the skyline is unreliable. None found explicitly reports a test "should the frame top be terrain?" but the DEM render gives that directly.

### Cited Findings
- Dumble and Gibbens, "Efficient Terrain-Aided Visual Horizon Based Attitude Estimation and Localization", J. Intell. Robot. Syst. (2015): aligns the measured horizon profile to pre-computed DEM reference profiles to estimate position and attitude; argues horizon profiles give strong position information at low altitude where the visible terrain below is small (search summary) — [JIRS 2015](https://link.springer.com/doi/10.1007/s10846-014-0043-8); Dumble's 2013 thesis — [USyd thesis](https://ses.library.usyd.edu.au/handle/2123/9353?show=full)
- Grelsson, Felsberg, Isaksson, "Highly accurate attitude estimation via horizon detection" (J. Field Robotics, 2016): Canny edges + probabilistic Hough voting on aerial fisheye images; pitch/roll error SD 0.04°/0.05°; the 2013 conference version needs no sky/ground segmentation (search summary) — [typeset copy](https://typeset.io/pdf/highly-accurate-attitude-estimation-via-horizon-detection-39yjx0ajac.pdf); patent US9285460 (Saab Vricon, inventors include Grelsson and Felsberg) computes a second horizon estimate from a DEM to refine pitch/roll — [US9285460](https://patents.google.com/patent/US9285460)
- A ridge-line-based geolocalization paper: query skylines "may be blurred or invisible, due to occlusions, adverse weather conditions and atmospheric effects"; adds mountain ridge lines as features and scores geometric consistency of matched ridge lines to rank candidate poses (search summary; specific paper identity not confirmed among the results) — [Springer s41064-020-00093-1](https://link.springer.com/article/10.1007/s41064-020-00093-1)
- Chen et al. (ObjectVideo): even a few degrees of camera roll significantly changes skyline features and causes geolocation failures; they add roll handling (search summary) — [Chen et al. PDF](https://c4i.gmu.edu/~pcosta/F15/data/fileserver/file/472116/filename/Paper_1570111401.pdf)
- DEM-matching studies note snow and vegetation distort the photo skyline, and low-resolution satellite DEMs add error (search summary) — [Springer s41064-020-00093-1](https://rd.springer.com/content/pdf/10.1007/s41064-020-00093-1.pdf)
- Brejcha and Čadík (3DV 2018) align semantic segments of the query photo (sky, terrain, etc.) with semantic segments rendered from the DEM to recover orientation — [3DV 2018 poster](https://cphoto.fit.vutbr.cz/semantic-orientation/data/poster_semantic_orientation_3dv_2018.pdf)
- LandscapeAR (Brejcha, Lukáč, Hold-Geoffroy, Wang, Čadík, ECCV 2020) matches photos to rendered textured DEMs with learned cross-domain descriptors and includes "Structure from Motion with Terrain Reference" — [brejchajan/LandscapeAR](https://github.com/brejchajan/LandscapeAR)

### Inferences
- Concrete DEM-side checks the project can run with its rough pose (none of these is a published method, they follow from the sources above): (1) predicted sky fraction per column: if the DEM says terrain reaches the frame top in column x, a detected boundary there is wrong by construction; (2) expected skyline range: a detected line far below a DEM-predicted near ridge, or a line in a column where the DEM predicts sky to the horizon, is a cloud candidate; (3) per-column residuals between detected and rendered skyline over a pose neighbourhood, with robust (truncated) costs so that cloud-traced columns drop out rather than pull the pose.
- Semantic alignment (Brejcha 3DV 2018) is the closest published analogue to scoring a whole sky mask against a DEM render, which avoids committing to one boundary per column.
- Because aircraft poses have roll and pitch far from level, the Chen et al. roll sensitivity applies; a roll/pitch prior from IMU (Live Photo metadata if present) or HLW-style geometric horizon would help.

### Gaps
- No paper found that applies RANSAC or explicit outlier rejection to individual skyline columns/segments against a DEM render; follow-up queries ("skyline pose estimation RANSAC", "ridge-line geolocalization outlier") were not run because of the tool-call budget.
- Exact DEM resolution and accuracy figures for Dumble and Gibbens not found.

## 3. Occluder masking (wing, strut, window frame) via static parts across frames or learned masks

### Takeaway
The standard approach for a camera rigidly fixed to a vehicle is to mask pixels whose appearance stays constant while the background moves; this is well established in patents and in self-supervised depth work (self-occlusion masks for the car body), but mostly unpublished as a standalone academic method. A Live Photo (~3 s of video) gives enough frames for a temporal-variance mask if the aircraft moves relative to the terrain.

### Cited Findings
- US9390329 "Method and system for automatically locating static occlusions": accumulates detected foreground motion across frames into an accumulator and builds a static-occlusion mask from it — [US9390329](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9390329)
- US10497107 "generating a mask for a camera stream": dashboard-mounted camera; uses edge detection to find static regions in the camera's own view and excludes them — [US10497107](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10497107)
- US9454704: drive-recorder hood region excluded from monitoring; camera mounting varies by vehicle so a fixed hood mask cannot be assumed; template matching struggles because the hood reflects light — [US9454704](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9454704)
- Self-supervised depth work: "auto-mask" (drop pixels whose reprojection error exceeds the unwarped source) is common but fails on specular car-body self-occlusion; adding explicit self-occlusion masks improved results (search summary) — [arXiv 2405.14841](https://arxiv.org/html/2405.14841v3)
- Real-VAS (arXiv 2611.00430) tracks occluder masks across all frames with SAM2 — [Real-VAS](https://arxiv.org/pdf/2611.00430)
- A 2018 paper derives object masks from static-camera clips by frame subtraction, then trains Mask R-CNN on them (search summary) — [arXiv 1807.02996](https://arxiv.org/pdf/1807.02996v1.pdf)

### Inferences
- For Live Photos: compute per-pixel temporal standard deviation (after optional global alignment of the background) across the video frames; pixels with very low variance while the terrain shifts are aircraft structure. Specular wing surfaces may flicker, so combine with a spatial prior (wing at frame top, strut as a long straight band) and morphological closing.
- Because the camera is hand-held inside the cabin, the wing/strut is not static in image coordinates unless the phone is held still; "rigid with the aircraft" is the better model: register frames on the occluder region versus the terrain region and assign pixels by which motion model fits.
- For single stills, a learned mask (e.g. a promptable segmenter like SAM2 seeded at the frame top) or a sky-segmentation network that labels the wing as non-sky are the available options; the per-column boundary search then must treat occluder pixels as "unknown", not as terrain.

### Gaps
- No academic paper found that masks aircraft wings/struts in passenger or cockpit photos specifically.
- Did not find a published evaluation of temporal-variance masks on handheld (non-rigid) cameras.

## 4. Cloud vs terrain discrimination and haze-robust boundary detection

### Takeaway
Sky/cloud datasets SWIMSEG/HYTA are upward-looking whole-sky-imager patches with no terrain, so they help with "cloud vs clear sky" but not "cloud vs mountain". Snow peaks and clouds cannot be separated by a single colour threshold. Multi-frame parallax from aircraft motion is used in atmospheric science to get cloud height, which supports using Live Photo frames to separate far terrain (consistent with DEM-predicted parallax) from clouds (own motion). Dark channel prior is known to fail on sky and to scale with distance, so it can cue distant haze but not separate sky from hazed ridges reliably.

### Cited Findings
- SWIMSEG: 1,013 sky/cloud patches, 600x600, from the WAHRSIS whole-sky imager in Singapore (Oct 2013–Jul 2015), binary sky/cloud maps; HYTA is a 32-image sky/cloud benchmark; labels are 0 = clear sky, 1 = cloud — [Dev, Lee, Winkler, arXiv 1606.03669](https://arxiv.org/pdf/1606.03669); [color-space study arXiv 1701.04520](https://arxiv.org/pdf/1701.04520); [Papers with Code SWIMSEG](https://astro.paperswithcode.com/dataset/swimseg)
- Aerial photos of snow-capped Ecuadorian volcanoes: "any method based on a single threshold will fail to discriminate clouds from snowy mountain peaks"; authors used MLP classifiers (search summary) — [AMT preprint amt-2018-284](https://amt.copernicus.org/preprints/amt-2018-284/amt-2018-284-manuscript-version4.pdf)
- Airborne cloud height: a single camera plus aircraft motion supplies the parallax needed for cloud height — [AMT preprint amt-2018-284](https://amt.copernicus.org/preprints/amt-2018-284/amt-2018-284-manuscript-version4.pdf); MISR/MINX notes apparent cloud displacement mixes wind motion with height parallax — [MINX doc](https://acd-ext.gsfc.nasa.gov/anonftp/acd/tropo/tlk/misr/minx/MINX_Doc5.pdf); ISPRS paper reconstructs cloud height from oblique helicopter frames and a short motion-imagery sequence — [Theiss & Henry, ISPRS](https://www.isprs.org/proceedings/XXXVI/5-C55/papers/theiss_henry_1.pdf)
- Multi-frame planar parallax (recursive extension of Irani et al.) for real-time reconstruction of distant scenes — [Berkeley EECS-2009-180](https://www2.eecs.berkeley.edu/Pubs/TechRpts/2009/EECS-2009-180.pdf)
- Dark channel prior (He, Sun, Tang, TPAMI): most haze-free outdoor patches have a near-zero channel; the prior is "not a good prior for the sky regions"; transmission t = exp(-beta d) ties haze to depth — [He et al. PAMI 2010](https://people.csail.mit.edu/kaiming/publications/pami10dehaze.pdf); dehazing variants explicitly segment sky first (MeanShift + edges) because DCP fails there — [arXiv 2007.06492](https://arxiv.org/abs/2007.06492v1); hard sky segmentation is unreliable in dense haze, a soft mask is used instead — [arXiv 2403.12054](https://arxiv.org/html/2403.12054v1)
- Cloud segmentation for edge devices: SCANet (arXiv 2504.14178), code listed at Att100/SCANet (GitHub API: no licence, no language detected, last push 2025-03-15, 0 stars) — [arXiv 2504.14178](https://arxiv.org/abs/2504.14178v1); [Att100/SCANet](https://github.com/Att100/SCANet)

### Inferences
- Parallax test for Live Photos: with a rough pose and DEM, the image motion of a true far skyline between frames is predictable (mostly rotation, tiny translation parallax); clouds at lower range show larger translation parallax and also drift with wind. Columns whose boundary moves inconsistently with the DEM-predicted ridge motion are cloud candidates. This follows from the parallax sources but has not been validated for this use.
- Dark channel / transmission could score how "far" a region is: a hazed far ridge has high dark channel close to the atmospheric light; a cloud is near atmospheric light too, so DCP alone will not split them, consistent with the project's failed frame-level statistics.
- SWIMSEG/HYTA are of limited direct relevance (no terrain, upward-looking), but could be used to train a cloud-vs-clear-sky texture term above a candidate boundary.

### Gaps
- Found no paper that segments clouds from mountains in oblique ground-to-air or air-to-air photos with a learned model and reports accuracy.
- Found no haze-robust skyline detector evaluated specifically on faint far ranges; GeoPose3K/CH1 include varied weather but per-condition accuracy was not found.

## 5. Open-source code inventory (licence, language, maintenance, portability)

### Takeaway
Permissively licensed, usable options are few: the MIT xiongzhu666 sky segmenter (C++/ncnn, small 2 MB u2netp model public, high-accuracy model withheld) and Google's archived Apache-2.0 sky-optimization page (no model code verified). The best mountain-skyline codebases (Ahmad shallow learning, LandscapeAR) are non-commercial-research-only; YUNet is AGPL-3.0. Nothing found is in Rust; ONNX-exported segmenters are the practical path to Rust (ort / tract) and iOS (Core ML).

### Cited Findings
| Repo | What | Licence (GitHub API) | Lang | Last push | Notes |
|---|---|---|---|---|---|
| [xiongzhu666/Sky-Segmentation-and-Post-processing](https://github.com/xiongzhu666/Sky-Segmentation-and-Post-processing) | U²-Net sky segmentation + mask refinement (from arXiv 2006.10172) | MIT | C++ (OpenCV, ncnn) | 2023-11-22 | 246 stars; public 2 MB u2netp demo model; 167 MB ONNX on Baidu; high-precision model not public (README) |
| [JianyuanWang/skyseg (HF)](https://huggingface.co/JianyuanWang/skyseg/tree/main) | skyseg.onnx (~176 MB) redistributed, attributed to xiongzhu666 | MIT per search summary (not verified on the page) | ONNX | — | Used by VGGT/StreamVGGT for sky masking — [StreamVGGT visual_util.py](https://huggingface.co/spaces/lch01/StreamVGGT/blame/bff84d83b9dd2aa7054f68619febfe50c2709810/visual_util.py) |
| [kuazhangxiaoai/SkylineDet-YOLOv11Seg](https://github.com/kuazhangxiaoai/SkylineDet-YOLOv11Seg) | YUNet (YOLOv11+UNet) sky segmentation / skyline; trained on GeoPose3K, validated on CH1 and Skyfinder | AGPL-3.0 | Python (ultralytics fork) | 2026-06-29 | Reports IoU 0.9858, 1.36 px mean error on CH1 — [arXiv 2502.12449](https://arxiv.org/abs/2502.12449) |
| [TouqeerAhmad/skyline_detection](https://github.com/TouqeerAhmad/skyline_detection) | Shallow-learned edge filters + DP skyline (IJCNN 2021) | Custom BSD-like, clause 3: "Redistributions must be pursued only for non-commercial research collaboration and demonstration purposes" | Python + Matlab (DP part) | 2022-02-15 | Resource-efficient; datasets Basalt, Web, CH1, GeoPose3K — [arXiv 2107.10997](https://arxiv.org/abs/2107.10997) |
| [brejchajan/LandscapeAR](https://github.com/brejchajan/LandscapeAR) | Photo-to-rendered-DEM matching with learned descriptors, SfM with terrain reference (ECCV 2020) | Same non-commercial custom licence (CPhoto@FIT Brno) | Python | 2022-02-23 | Relevant for DEM-side verification |
| [nsbradford/HorizonCV](https://github.com/nsbradford/HorizonCV) | Ettinger covariance horizon, Kalman filter, no-horizon (extreme attitude) detection | None (all rights reserved by default) | Python | 2022-11-05 | Straight-line horizon only |
| [kamaing/HorizonCV](https://github.com/kamaing/HorizonCV) | Fork/variant of the above | None | Python | 2023-07-06 | 0 stars |
| [scottworkman/deephorizon](https://github.com/scottworkman/deephorizon) | HLW geometric-horizon CNN models and weights (BMVC 2016) | None | Python (Caffe-era) | 2022-04-28 | Geometric horizon, not skyline |
| [jiupinjia/SkyAR](https://github.com/jiupinjia/SkyAR) | Sky matting for video sky replacement ("Castle in the Sky", arXiv 2010.11800) | None | Python/PyTorch | 2026-10-28 | 2,027 stars; video-consistent sky masks |
| [google/sky-optimization](https://github.com/google/sky-optimization) | Project page for mobile sky segmentation in low light (CVPRW 2020) | Apache-2.0 | — | archived 2021 | Paper reports sky pipeline <0.5 s per image on a phone — [CVPRW 2020 paper](https://openaccess.thecvf.com/content_CVPRW_2020/papers/w31/Liba_Sky_Optimization_Semantically_Aware_Image_Processing_of_Skies_in_Low-Light_CVPRW_2020_paper.pdf) |
| [Parskatt/skyseg](https://github.com/Parskatt/skyseg) | Python sky mask tool (0 = sky, 255 = non-sky) | None | Python | 2025-11-21 | 8 stars |
| [Realcat/skywater_seg (HF)](https://huggingface.co/Realcat/skywater_seg) | SegFormer-B2 sky/water/person, FP16 ONNX | Not verified | ONNX | — | ~3 ms CoreML on Apple Silicon, ~188 ms CPU (search summary of model card) |

### Inferences
- For a Rust/wasm/iOS pipeline, the realistic reuse is a sky-segmentation network exported to ONNX (run with `ort` or `tract` in Rust, Core ML on iOS, onnxruntime-web/WebGPU in browser), with the project's own DP boundary and DEM checks on top. The MIT xiongzhu666 small u2netp model is the only clearly permissive mountain-capable option found; its quality on aircraft-window photos is untested.
- Licences without an explicit file (HorizonCV, deephorizon, SkyAR, Parskatt/skyseg, SCANet) give no reuse rights; use them only as references for algorithms.
- AGPL-3.0 (YUNet) would impose source-release obligations on a network-served app; the non-commercial custom licences (Ahmad, LandscapeAR) prohibit commercial use.

### Gaps
- Did not verify the licence shown on the Hugging Face skyseg and skywater_seg model cards directly, nor the latency claims.
- Did not test any model on the project's aircraft photos; no published benchmark covers aircraft-interior occluders.
- No Rust crate for horizon/skyline detection was found (not specifically searched on crates.io).
