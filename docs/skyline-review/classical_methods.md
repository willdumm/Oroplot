# Classical (non-deep-learning) skyline / horizon detection in mountain photographs

Scope note: about 19 tool calls. The two Bebis-group papers (Ahmad et al. CVIU 2020 and Ahmad et al. arXiv 2021) were read in full text. They supply most of the quantitative numbers, and their related-work sections describe several other methods (Baatz, Saurer, Hung, Shen & Wang, Boroujeni, Thurrowgood, Ettinger, Todorovic, Porzi). Where a method's details come only from a citing paper's description and not from the original, that is marked "(secondary)".

Error metric used throughout the Bebis-group results: mean over columns of |detected row - ground-truth row|, averaged over images (pixels). These are **means**. The project's own figures are a median (4.7 px), a p90 (59 px) and a fraction within 5 px, so they can't be compared directly.

---

## 1. Dynamic-programming / shortest-path skyline extraction (Lie et al. 2005 and successors)

### Takeaway
Lie et al. (2005) set the template: treat each column as a stage of a multistage graph, make edge pixels the cheap nodes, use |Δrow| link costs within a window δ, and find the shortest left-to-right path with DP. Every later mountain-skyline method in this line keeps that DP and changes only the node cost: gradient terms, SVM/CNN-classified edges, dense classifier score maps, then learned linear filters. Without learning, edge-only DP is clearly worse: 5.6 / 9.2 px mean error on Basalt / Web, against under 1 px for the learned variants. The project's design (region log-odds unary + edge bonus + truncated-linear DP + EM refit) is closer to Saurer et al.'s classifier-data-term DP and to Ahmad's "edge-less" DCSI than to Lie et al.

### Cited Findings
- **Lie, W.-N., Lin, T. C.-I., Lin, T.-C., Hung, K.-S. "A robust dynamic programming algorithm to extract skyline in images for navigation." Pattern Recognition Letters 26(2):221–230, 2005, DOI 10.1016/j.patrec.2004.08.021.** Bibliographic details verified from two sources: [Bohrium](https://www.bohrium.com/paper-details/a-robust-dynamic-programming-algorithm-to-extract-skyline-in-images-for-navigation/812334636108611587-2594) and the [Ahmad et al. 2021 reference list](https://arxiv.org/pdf/2107.10997). Target application: navigation of mobile vehicles or planes in mountainous terrain. Edge detection and binary thresholding are applied to luminance, and a multistage graph is built from the edge map ([Bohrium abstract](https://www.bohrium.com/paper-details/a-robust-dynamic-programming-algorithm-to-extract-skyline-in-images-for-navigation/812334636108611587-2594)).
- **Lie et al. cost terms**, as restated by Ahmad et al.:
  - Node cost Ψ = l (low) for edge pixels and ∞ for non-edge pixels.
  - Link cost Φ = |i−k| if both nodes are edges and |i−k| ≤ δ, otherwise ∞. This is a linear smoothness penalty with a hard window δ.
  - Gaps are bridged by a gap-filling step: if no edge lies within δ in column j+1, the method searches a window of δ and a "tolerance-of-gap" (tog) columns ahead and inserts high-cost dummy nodes.
  - End-column nodes get a cost that increases with vertical position, which biases the path toward the top of the image.
  Sources: [Ahmad et al. 2021](https://arxiv.org/pdf/2107.10997); [Ahmad et al. CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf).
- **Documented failure modes of Lie et al.** ([Ahmad et al. CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)):
  - Edge-based methods "do not make any distinction between edges that belong to the horizon or those belonging to … clouds". Gap filling can therefore join horizon edges to cloud edges.
  - The top-of-image bias makes it miss the true horizon "if the true horizon line is below the clouds" (their Fig. 7).
  - Gaps longer than tog are never filled.
  - Connecting only stage j to stage j+1 fails on steep peaks. Allowing connections within the same stage fixes this, at a cost in time (their Fig. 9).
- **Yang, Kim & Kim (VISAPP 2007), "Robust skyline extraction algorithm for mountainous images",** is an early successor. It notes that Lie et al.'s DP can return a false skyline because the result depends on the cost function ([SciTePress](https://www.scitepress.org/Papers/2007/20416)). I did not read its full method.
- **Ahmad gradient-based nodal cost (no learning):**
  - Gr = w1·d∇ + (1−w1)·(1−∇), where ∇ is the normalised gradient magnitude and d∇ = |∇(i,j) − ∇(i,j+1)| rewards continuity of gradient magnitude along the path.
  - Result: Basalt 3.99 ± 6.35 px; Web 11.86 ± 26.81 px (max 121 px). Lie et al. edges only: Basalt 5.55 ± 9.46; Web 9.15 ± 17.92 (max 93 px).
  - Source: [Ahmad et al. 2021 Table I](https://arxiv.org/pdf/2107.10997).
- **Gradient terms hurt in clouds:** adding gradient information "tends to harm the overall accuracy … because there are edges, due to clouds, with strong magnitudes near the horizon which become part of the DP solution" ([Ahmad et al. CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Saurer et al. (IJCV 2016, "Image based geo-localization in the Alps", 116(3):213–225)** minimise an energy with DP (secondary, from [Ahmad, Campr, Čadík, Bebis, arXiv 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105)):
  - The data term comes from a pixel-wise classifier on contextual and superpixel features.
  - The smoothness term assumes the image gradient at the skyline is orthogonal to the contour.
  - Users add foreground/background strokes on hard images. About 40% of CH2 needed manual input.
  - Citation details are from the [Ahmad 2021 reference list](https://arxiv.org/pdf/2107.10997).
- **Baatz et al. (ECCV 2012, pp. 517–530)** segmented sky with DP based on Lie et al., using gradient magnitude plus classification. About half of the CH1 images needed manual interaction (secondary, [Ahmad et al. 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105); venue and pages from the [ECCV proceedings page](https://projet.liris.cnrs.fr/imagine/pub/proceedings/ECCV-2012/html/7573/75730517.htm)).

### Inferences
- The project's per-column cost (sum of log-odds above the row, minus an edge bonus) with truncated-linear smoothness is essentially Saurer et al.'s formulation (classifier data term + DP). The differences are that the classifier is self-trained per image from the top and bottom bands and refit by EM, not trained offline, and the unary integrates evidence over the whole column rather than scoring only the boundary pixel. Integrating region evidence like this should resist isolated cloud edges better than any boundary-pixel cost from Lie or Ahmad.
- Truncated-linear smoothness already avoids two of Lie's problems: the hard δ window and the stage-only connections that fail on steep peaks.
- Both Baatz and Saurer needed human interaction on 40–50% of Swiss images. This is a sobering baseline for fully automatic classical methods on CH1/CH2-type data.

### Gaps
- I did not read the Lie et al. 2005 full text, so the exact edge detector and thresholds, the δ/tog values and the reported accuracy are unverified beyond Ahmad's restatement.
- I did not read the Baatz 2012 and Saurer 2016 originals. The data-term features and smoothness weights above are second-hand.

---

## 2. Edge-based detectors with machine-learned edge classification (Ahmad/Bebis; Hung et al.; Porzi et al.)

### Takeaway
The Bebis group's series (2013–2021) prunes or scores edges with a classifier and then runs Lie-style DP:
- **MSEE:** Canny edges that persist over a range of thresholds.
- **SIFT+HOG SVM edge classification.**
- **"Edge-less" dense classifier score maps (DCSI)** from an SVM or CNN on 16×16 intensity patches.
- **Fusion** of DCSI with edges.
- **BLADE-style shallow learned filters** chosen by structure tensor.

On their own small datasets these reach under 1 px mean error. They generalise poorly: trained on CH1 and tested on the 2,895-image GeoPose3K subset, DCSI scores a mean error of about 100 px, against about 44 px for Saurer's ALE pipeline and about 30–35 px for fine-tuned FCNs. Their confidence measure, a normalised path score fed to a Bayesian classifier, is analogous to the project's min-marginal confidence.

### Cited Findings
- **Paper series** (citations from the reference list of [Ahmad et al. 2021](https://arxiv.org/pdf/2107.10997); IJAIT entry also on [dblp](https://dblp.uni-trier.de/rec/journals/ijait/AhmadBRNF15.html)):
  - Ahmad, Bebis, Regentova, Nefian, "A machine learning approach to horizon line detection using local features", ISVC 2013.
  - Ahmad, Bebis, Regentova, Nefian, Fong, "An experimental evaluation of different features and nodal costs for horizon line detection", ISVC 2014.
  - Ahmad et al., "Coupling dynamic programming with machine learning for horizon line detection", Int. J. Artificial Intelligence Tools 24(4), 2015.
  - Ahmad, Bebis, Nicolescu, Nefian, Fong, "An edge-less approach to horizon line detection", ICMLA 2015.
  - Ahmad et al., "Fusion of edge-less and edge-based approaches for horizon line detection", IISA 2015.
  - Ahmad, Bebis, Nicolescu, Nefian, Fong, "Horizon line detection using supervised learning and edge cues", Computer Vision and Image Understanding 191:102879, 2020 (DOI 10.1016/j.cviu.2019.102879; verified from the PDF header, [CVIU2019.pdf](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
  - Ahmad, Emami, Čadík, Bebis, "Resource Efficient Mountainous Skyline Extraction using Shallow Learning", arXiv 2107.10997, July 2021 ([arXiv](https://arxiv.org/pdf/2107.10997)). The IJCNN21 PDF on the Bebis site suggests it appeared at IJCNN 2021 ([unr.edu](https://www.cse.unr.edu/~bebis/IJCNN21.pdf)), but I did not open it to confirm.
- **MSEE + classification:** Canny is run at many thresholds and only stable edges are kept (MSEE). Each MSEE pixel is classified as skyline or not; SIFT-HOG gave the lowest false-negative rate. The node cost is then either binary (l or ∞) or the classifier score S on positive edges, optionally blended with Gr (Ψ = w2·S + (1−w2)·Gr) ([Ahmad et al. 2021](https://arxiv.org/pdf/2107.10997)).
- **Edge-less DCSI:** the classifier scores every pixel (SVM or CNN on normalised intensities) and the score sets the node cost directly (Ψ = S). The motivation is that edge maps "contain gaps and do not distinguish between horizon and other edges" such as clouds. The mDCSI variant keeps only the best m scores per column for speed ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Fusion:** Ψ = S + b on Canny or MSEE edge pixels, otherwise S. On the Switzerland (CH1) set, 45% of horizons were detected with sub-pixel mean error and 67% within 5 px mean error (CVIU 2020, Fig. 14).
- **Training set size:** CVIU 2020 trained on only 9 Basalt Hills images. They note that Hung et al. 2013 reported a mean error over 3 px with 333 training images, but on 240-px-wide images against Ahmad's 1388-px-wide ones ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Shallow learning (2021):**
  - Method: Canny edges; for each edge pixel a 7×7 linear filter is chosen from a bank indexed by the quantised structure tensor (orientation 16 bins, strength 6, coherence 3). The score is blended with gradient strength (Ψ = v(1−score) + (1−v)(1−√λ1)), then DP.
  - Size and speed: 57 KB of model, 10.6 s per 519×1388 image on a CPU, against 20.45 s for Horizon-DCSI and over 500 MB for the FCNs.
  - Stated failure causes: (1) a weak skyline edge missed by Canny gets no score; (2) poorly populated filter bins; (3) a cheaper non-skyline left-to-right path exists.
  - Source: [Ahmad et al. 2021](https://arxiv.org/pdf/2107.10997).
- **Absence of a skyline and partial skylines:** the CVIU 2020 framework attaches a confidence to each solution, "the normalized sum of classification scores along the path found by dynamic programming". A Bayesian (Gaussian) classifier on that score decides whether a horizon is present ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Hung, Y.-L., Su, C.-W., Chang, Y.-H., Chang, J.-C., Tyan, H.-R. "Skyline localization for mountain images", IEEE ICME 2013, San Jose, DOI 10.1109/ICME.2013.6607424** ([ISC record](https://manuscript.isc.ac/Inventory/49/635384.htm)). An SVM on colour and statistics features predicts part of the skyline, and DP / shortest path links the fragments (abstract). According to CVIU 2020 (secondary), the features are colour plus the variance above and below each key-point.
- **Porzi et al. 2014 (ICDSC, "Learning contours for automatic annotations of mountains pictures on a smartphone")** threshold Sobel output and classify the remaining edges with Random Ferns (secondary, [CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf); citation from [Ahmad 2021 refs](https://arxiv.org/pdf/2107.10997)).

**Quantitative results: Basalt Hills (36 test images) and Web (80 images), mean ± sd of per-image mean absolute error in px** ([Ahmad et al. 2021 Table I](https://arxiv.org/pdf/2107.10997), compiled from the original papers)

| Method | Basalt µ | Basalt σ | Basalt max | Web µ | Web σ | Web max |
|---|---|---|---|---|---|---|
| Edges only (Lie et al. 2005) | 5.55 | 9.46 | 49.31 | 9.15 | 17.92 | 93.02 |
| Gr gradient cost (Ahmad) | 3.99 | 6.35 | 31.33 | 11.86 | 26.81 | 121.48 |
| SIFT+HOG classified edges | 0.57 | 1.02 | 3.58 | 0.87 | 1.03 | 7.05 |
| SIFT+HOG scores | 0.41 | 0.81 | 3.08 | 0.97 | 1.57 | 12.19 |
| SIFT+HOG scores + Gr | 0.43 | 0.81 | 3.08 | 1.30 | 3.98 | 34.95 |
| SVM-mDCSI | 1.01 | 0.29 | 1.76 | 1.28 | 1.20 | 6.21 |
| CNN-mDCSI | 0.75 | 0.23 | 1.28 | 1.41 | 1.49 | 10.79 |
| SVM-DCSI + Gr | 0.60 | 0.29 | 1.31 | 4.86 | 15.98 | 98.46 |
| SVM-DCSI + MSEE edges | 0.73 | 0.32 | 2.07 | 0.85 | 0.89 | 5.05 |
| SVM-DCSI + Canny edges | 0.77 | 0.35 | 2.07 | 0.78 | 0.76 | 4.84 |
| Shallow learning (2021, trained on CH1) | 1.45 | 1.55 | 5.69 | 7.85 | 32.64 | 203.34 |

**Cross-dataset generalisation of the shallow-learning method, mean ± sd in px** ([Ahmad 2021 Table IV](https://arxiv.org/pdf/2107.10997))

| Trained on | CH1 | Basalt | Web |
|---|---|---|---|
| CH1 | — | 1.33 ± 1.45 | 7.85 ± 32.64 |
| Basalt | 109.84 ± 144.34 | — | 14.62 ± 54.81 |
| Web | 101.87 ± 140.18 | 1.27 ± 1.39 | — |

### Inferences
- The best edge-classifier numbers come from small, homogeneous sets: Basalt is one site, Web is 80 images. They should not be read as GeoPose3K performance (see §5).
- Two ideas the project could borrow cheaply:
  1. **MSEE-style edge stability:** keep only edges that survive many Canny thresholds. This is a cheap prior against soft cloud edges, because cloud edges tend to be diffuse.
  2. **A path-score-based presence/absence classifier.** The project already has min-marginals; a calibrated "no skyline visible" decision is the missing piece for the "terrain fills the top of the frame" failure.
- The evidence that gradient terms pull the DP onto cloud edges is a caution for the project's edge bonus. Weighting the bonus by the region log-odds contrast, rather than by raw gradient magnitude, matches what Ahmad found works (classified edges beat raw gradient).

### Gaps
- I did not read the Hung et al. 2013 full text; its datasets and exact accuracy are unverified beyond the "over 3 px with 333 training images" remark in CVIU 2020.

---

## 3. Segmentation-based approaches (region statistics, sky detection heuristics, graph cut, haze cues)

### Takeaway
Classical sky/ground segmentation goes back to the MAV-attitude work of Ettinger et al. (2002/2003): split the image along a line to minimise sky and ground colour covariance. It then generalised in four directions:
- statistical colour + wavelet texture priors (Todorovic et al. 2003, HMT + EM);
- SVM pixel classifiers (McGee et al. 2005);
- gradient-energy curves (Shen & Wang 2013);
- region-feature SVMs that use haze cues such as dark channel and colour attenuation (Song et al. 2018).

The project's per-image sky/ground histograms seeded from the image bands, refit by EM, are a non-parametric version of the Ettinger/Todorovic idea, with the boundary restricted to one row per column and solved by DP.

### Cited Findings
- **Ettinger, Nechyba, Ifju, Waszak, "Vision-guided flight stability and control for micro air vehicles", IROS 2002; journal version Advanced Robotics 2003:**
  - Statistical assumptions about sky and ground pixels; the criterion minimises intra-class variance of the sky and ground colour distributions over candidate lines ([NASA NTRS report](https://ntrs.nasa.gov/api/citations/20020024081/downloads/20020024081.pdf); [Delaware copy](https://www.eecis.udel.edu/~cer/arv/readings/paper_ettinger.pdf)).
  - Reported 30 Hz with ">99.9% correct horizon identification" on its flight data ([paper](https://www.eecis.udel.edu/~cer/arv/readings/paper_ettinger.pdf)).
  - Linear horizon only.
  - The IROS 2002 venue is from the [Ahmad 2021 refs](https://arxiv.org/pdf/2107.10997).
- **Todorovic, Nechyba, Ifju, "Sky/ground modeling for autonomous MAV flight", ICRA 2003:**
  - The authors note that Ettinger's Gaussian assumption fails in some scenes ([ICRA 2003 PDF](https://web.engr.oregonstate.edu/~sinisa/research/publications/icra2003.pdf)).
  - Per CVIU 2020 (secondary): colour (hue, intensity) and complex-wavelet texture train a Hidden Markov Tree by EM, followed by Bayesian segmentation. Both colour and texture were "critical" ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Other segmentation methods** (summarised in [CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf), secondary):
  - McGee et al. 2005 (ICRA): SVM on YCbCr, then morphology, then Hough for a linear horizon.
  - Thurrowgood et al. 2009 (IROS): an RGB projection that minimises sky/ground class overlap.
  - Boroujeni et al. 2012 (CRV): clustering, assuming a bright "light field" just above the horizon.
  - de Croon et al. 2011: shallow decision trees on many features, with non-linear horizons.
  - Braun & Singhof 2015: seed region growing from the top row.
  - Fefilatyev et al. 2006: SVM / J48 / naive Bayes on texture features; fails in fog and with water reflection.
- **Shen, Y., Wang, Q. "Sky Region Detection in a Single Image for Autonomous Ground Robot Navigation", Int. J. Advanced Robotic Systems 10(10), 2013, DOI 10.5772/56884:**
  - Gradient information plus energy-function optimisation; works on greyscale.
  - Accuracy over 95% on 1,000 test images, about 150 ms for 640×480 on a single laptop core.
  - Sources: [Bohrium abstract](https://www.bohrium.com/paper-details/sky-region-detection-in-a-single-image-for-autonomous-ground-robot-navigation/813188240424042500-2842); per CVIU 2020 it redefines Ettinger's energy to allow general curves.
  - On the HazySky benchmark (below) it was the weakest baseline: sky precision 80.1%, misclassification rate (MCR) 10.05% ([Song et al. 2018](https://www.mdpi.com/1424-8220/18/4/1060)).
- **Zafarifar, B., de With, P.H.N. "Blue Sky Detection for Picture Quality Enhancement", ACIVS 2006, LNCS pp. 522–532** ([dblp](https://dblp.uni-trier.de/rec/conf/acivs/ZafarifarW06.html)):
  - The sky probability map combines colour, texture, gradient and vertical position.
  - By design it gives clouds low sky probability (secondary, via [Nice et al. 2019, arXiv 1910.03182](https://arxiv.org/pdf/1910.03182)).
- **Song, Luo, Ma, Hui, Chang, "Sky Detection in Hazy Image", Sensors 18(4):1060, 2018** ([MDPI](https://www.mdpi.com/1424-8220/18/4/1060)):
  - Method: over-segmentation into regions (gPb hierarchy or Felzenszwalb-Huttenlocher), then nine features per region:
    - dark channel (haze density);
    - brightness and saturation (colour-attenuation depth);
    - hue disparity against the semi-inverse image;
    - saturation;
    - contrast energy, Canny density and colour gradient;
    - max and min normalised height.
  - Two imbalanced SVMs label regions as confident sky, confident non-sky or uncertain. Uncertain regions go to the nearer reference feature.
  - Results (on its 500-image HazySky set): MCR 4.35%, against 6.62% for Lu et al. and 10.05% for Shen & Wang.
  - On a SkyFinder subset: MCR 9.63%, against 19.5–25.1% for baselines; the baseline numbers were taken from another paper, not rerun.
  - Stated weaknesses: night scenes, and hand-tuned thresholds.
- **Dehazing papers that segment sky first** (Otsu, K-means on grey-level PDF, Meanshift + edges) use the fact that bright sky violates the dark channel prior. Examples are [Li et al. arXiv 2007.06492](https://arxiv.org/pdf/2007.06492) and [Anan et al., PMC7996863](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7996863/). These are dehazing-oriented and report no skyline accuracy.

### Inferences
- The dark channel, min(R,G,B) over a patch, is a direct haze-density cue. Distant hazy ridges have a high but not maximal dark channel and lower brightness than the sky directly above them. The project's "darker than the sky-brightness fit" residual already captures part of this. Adding dark channel, saturation and the colour-attenuation (brightness − saturation) cue as extra channels in the per-image sky/ground histograms is the closest literature-backed extension for faint far ranges.
- Zafarifar's blue-sky model deliberately assigns clouds to non-sky, which would put the boundary on cloud edges. That is the wrong prior for this project. An explicit "cloud" class or a texture/saturation cue would be needed instead.
- Song et al. found that region-level (superpixel) features beat pixel features under haze. A superpixel-pooled unary could cut noise in the per-column log-odds.

### Gaps
- No primary source found for **GrabCut / graph-cut / CRF sky segmentation evaluated on mountain skylines**. Saurer et al.'s user strokes are the nearest, and they use DP, not graph cut. The project's EM-refit colour model is structurally GrabCut-like (iterated colour-model fitting plus a global solver), but I found no mountain-skyline paper that reports GrabCut accuracy.
- The Shen & Wang full text was not read; the exact energy form is unverified.
- No paper found that uses the dark channel specifically to locate the skyline (not to dehaze) with skyline-accuracy numbers.

---

## 4. Horizon detection from aerial / UAV / maritime imagery (relevant to small-aircraft photos)

### Takeaway
Aerial horizon detection mostly assumes a straight horizon line (Hough on Canny edges, Otsu + Hough, or sky/ground covariance criteria) and targets attitude, not the terrain profile. The most relevant work for photos from a small aircraft over mountains is Grelsson, Felsberg & Isaksson. They find a coarse horizon by Canny + probabilistic Hough voting in fisheye images, then refine pitch and roll by registering the edge pixels to the DEM-generated geometric horizon (SRTM3), including atmospheric refraction. Dumble & Gibbens (2012, 2015) do terrain-aided horizon-profile attitude estimation.

### Cited Findings
- **Grelsson, B., Felsberg, M., Isaksson, F., "Highly accurate attitude estimation via horizon detection", Journal of Field Robotics, 2016, vol. 33 no. 7** (per [search abstract](https://www.aminer.org/pub/56d8e4c0dabfae2eee29dde7/highly-accurate-attitude-estimation-via-horizon-detection) and the [typeset copy](https://typeset.io/pdf/highly-accurate-attitude-estimation-via-horizon-detection-39yjx0ajac.pdf)):
  - Canny + probabilistic Hough voting give an approximate attitude and horizon. Extracted edge pixels are then registered to the DEM geometric horizon from SRTM3, accounting for refraction.
  - The earlier conference version ("Probabilistic Hough Voting for Attitude Estimation from Aerial Fisheye Images") reported automated-vs-manual attitude deviation under 1° ([Springer listing](https://www.springerprofessional.de/probabilistic-hough-voting-for-attitude-estimation-from-aerial-f/4119066)).
  - Patents are assigned to Saab Vricon ([US9285460](https://patents.google.com/patent/US9285460)).
  - **Year conflict:** Ahmad 2021's reference list cites it as JFR 2015 ([arXiv](https://arxiv.org/pdf/2107.10997)). This is probably online-first 2015 against the 2016 print issue; I did not resolve it.
- **Dumble, S.J., Gibbens, P.W.:**
  - "Horizon profile detection for attitude determination", J. Intelligent & Robotic Systems 68(3):339–357, 2012.
  - "Efficient terrain-aided visual horizon based attitude estimation and localization", JIRS 78(2):205–221, 2015.
  - Citation details only, from the [Ahmad 2021 references](https://arxiv.org/pdf/2107.10997); method not read.
- **Linear-horizon methods:**
  - Classical UAV and maritime horizon detectors are mostly "Canny edge detector and … Hough transform to identify line candidates" ([IceHorizon, arXiv 2608.07018](https://arxiv.org/pdf/2608.07018)).
  - Maritime surveys group methods as projection-based, region-based and hybrid ([Petković et al., Trans. Maritime Science, via hrcak](https://hrcak.srce.hr/file/344905)).
  - Ahmad et al. note that "earlier methods … mostly suffer from the assumption that the horizon boundary is linear" ([IISA15](https://www.cse.unr.edu/~bebis/IISA15.pdf)).
  - Shen et al. 2013 (hierarchical Canny + Hough, then non-linear refinement) were evaluated only on synthetic Google-Maps images (secondary, [CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Liu & Su 2014** (described in CVIU 2020, secondary) fuse a textured DEM, an airport model, GPS, AHRS and vision to estimate a linear horizon in low visibility ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).

### Inferences
- Grelsson et al.'s two-stage design (coarse detection, then direct registration of edge pixels to a DEM horizon) is the closest published analogue to the project's whole pipeline. It suggests a fallback for haze: skip an explicit skyline when detection is weak, and score DEM-rendered horizon candidates directly against edge or region evidence. This "render then verify" step avoids committing to a wrong skyline from clouds.
- None of the aerial methods found handles **aircraft parts (wing/strut) in frame** explicitly. In MAV work the airframe is usually out of view.

### Gaps
- Grelsson's headline numerical accuracy (attitude error in degrees) was not retrieved.
- No classical paper found that masks a vehicle occluder in skyline or horizon detection.

---

## 5. Reported accuracy on mountain datasets (CH1/CH2, Basalt Hills, Web, GeoPose3K)

### Takeaway
On GeoPose3K the only classical skyline-specific numbers come from Ahmad, Campr, Čadík & Bebis (2018). They used 2,895 Flickr/GeoPose3K images with DEM-rendered ground truth and models trained on CH1:
- Saurer-style ALE DP: 43.96 px mean error (σ 86).
- Edge-less DCSI: 99.74 px (σ 160).
- Shallow learned filters: 105.7 px (σ 164).
- Fine-tuned FCNs: 31–42 px.

These are means over images of the per-image mean column error. The authors say GeoPose3K is hard for skyline detectors because many images have no fully visible left-to-right skyline.

### Cited Findings
- **Datasets** (all from [Ahmad et al. 2021](https://arxiv.org/pdf/2107.10997)):
  - **Basalt Hills:** 45 annotated images from a rover-like robot; 9 train, 36 test.
  - **Web:** 80 web images.
  - **CH1** (Baatz et al. ECCV 2012) and **CH2** (Saurer et al. IJCV 2016): about 1,000 images in total. Sky segmentation is available for 203 CH1 images.
  - **GeoPose3K** (Brejcha & Čadík, Image and Vision Computing 66:1–14, 2017): over 3,000 images with GPS, orientation and DEM-synthesised semantic labels.
  - On GeoPose3K: "many images do not have visible skylines", so it is better suited to sky segmentation and DEM alignment than to skyline detectors that assume a visible left-to-right skyline.
- **Ahmad, Campr, Čadík, Bebis, "Comparison of semantic segmentation approaches for horizon/sky line detection", IJCNN 2017** (venue per [Ahmad 2021 ref 30](https://arxiv.org/pdf/2107.10997); arXiv 1805.08105, [ar5iv](https://ar5iv.labs.arxiv.org/html/1805.08105)). Results on 2,895 GeoPose3K images; accuracy = pixel accuracy, Dist = mean absolute column error in px:

| Method | Acc (no PP) | Dist µ (no PP) | Dist σ | Acc (PP-I) | Dist µ (PP-I) | Dist σ (PP-I) |
|---|---|---|---|---|---|---|
| Horizon-ALE-CH1 (Saurer-style classical DP) | 0.9428 | 44.67 | 87.43 | 0.9403 | 43.96 | 86.04 |
| Horizon-DCSI-CH1 (Ahmad edge-less SVM+DP) | 0.8756 | 99.43 | 160.52 | 0.8727 | 99.74 | 160.25 |
| FCN8s-SiftFlow-s (pretrained) | 0.9438 | 37.94 | 67.61 | 0.9446 | 31.40 | 55.05 |
| FCN8s-Pascal (pretrained) | 0.9083 | 29.89 | 50.72 | 0.9108 | 32.16 | 57.51 |
| FCN8s-SiftFlow-s-CH1 (fine-tuned) | 0.9379 | 61.50 | 96.01 | 0.9421 | 37.95 | 69.44 |
| SegNet-CH1 | 0.8290 | 90.39 | 81.53 | 0.8279 | 114.89 | 99.02 |

- **Shallow learned filters (CH1-trained) on the same 2,895 images:** accuracy 0.8652, Dist 105.71 ± 164.22 px ([Ahmad 2021 Table V](https://arxiv.org/pdf/2107.10997)).
- **CH1 (Switzerland), fusion approach:** 45% of images under 1 px mean error and 67% under 5 px ([CVIU 2020 Fig. 14](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Hung et al. 2013:** "more than 3 pixels" mean error on 240-px-wide images (as reported in [CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).

### Inferences
- The project's detector (median 4.7 px, p90 59 px, 46% of columns within 5 px on GeoPose3K) uses different statistics from these tables. Mean-of-means is dominated by the heavy tail that the project's p90 also shows. To compare like with like, compute the per-image mean absolute column error averaged over images, ideally on the same 2,895-image subset. A result well below 44 px would beat the best classical baseline (Saurer-style ALE). A result near 30 px would match the pretrained FCNs of 2017.
- The CH1 fusion figure (67% of images under 5 px mean) is per image, not per column. It is not directly comparable to "46% of columns within 5 px".

### Gaps
- Per-image error distributions for ALE/DCSI on GeoPose3K (medians, percentiles) are not reported; only µ and σ.
- No classical result found on CH2 with skyline ground truth (CH2 lacks it; the authors planned to annotate it).

---

## 6. Explicit handling of haze, clouds and occluders

### Takeaway
No classical paper found models occluders (vehicle parts) explicitly. Methods deal with clouds in three ways: (a) classify edges or pixels as horizon vs not (Ahmad, Hung, Porzi); (b) avoid relying on raw gradient strength (Ahmad shows gradient terms pull DP onto cloud edges); (c) build cloud appearance into a sky model with texture (Todorovic). Haze is handled explicitly only in sky-detection or dehazing work: dark channel, colour attenuation and hue disparity features (Song et al. 2018). The "light field above the horizon" assumption (Boroujeni) is implicitly a haze cue. The main occluder-adjacent mechanism is skyline presence/absence and partial-skyline detection from a confidence score (CVIU 2020).

### Cited Findings
- **Clouds as the main failure of edge DP:**
  - Lie et al. joins cloud and horizon edges via gap filling, and its top bias picks clouds over a lower true horizon ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
  - The CVIU 2020 abstract: edge methods "do not discriminate between edges belonging to horizon boundary and others due to clouds or other natural phenomenon".
- **Gradient magnitude terms degrade accuracy** because of strong cloud edges near the horizon ([CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Partial horizon / no horizon:** the CVIU 2020 framework can "confirm the presence or absence of a horizon line" and "is also capable of dealing with partial horizon line" ([CVIU 2020 abstract](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).
- **Haze-specific sky detection features** (dark channel, brightness−saturation, hue disparity): [Song et al. 2018](https://www.mdpi.com/1424-8220/18/4/1060).
- **Fog breaks linear-horizon classifiers** (Fefilatyev et al. 2006, 2 of 10 failures due to fog or reflections; secondary via [CVIU 2020](https://www.cse.unr.edu/~bebis/CVIU2019.pdf)).

### Inferences
- **Wing/strut in the top band:** none of the literature addresses this. The project's seeding from the top band is the weak point. Robust options consistent with the classical toolbox:
  - seed sky from the brightest low-texture region, not a fixed band;
  - add a third "occluder" class whose pixels are excluded from both models;
  - allow the DP to mark columns "invalid / no skyline" via an extra state, following the CVIU 2020 absence/partial idea at column granularity.
  These are my inferences, not published methods.
- **Terrain filling the top of the frame:** the same absence/partial machinery applies. Lie-style top bias makes this worse, so avoid any row prior favouring the top.

### Gaps
- No classical method found that is evaluated specifically on cloud-heavy or haze-heavy mountain subsets with skyline-error numbers.
- No classical method found that handles aircraft-mounted camera occluders.

---

## 7. Open-source implementations

### Takeaway
The only open-source classical/shallow mountain-skyline implementation found is the Bebis group's `TouqeerAhmad/skyline_detection`. It has Python/OpenCV shallow-learning filters, a MATLAB DP, and `Horizon_DCSI.py`, the edge-less SVM trained on CH1. It includes ground truth for Basalt, CH1 subsets and Web. Its licence could not be identified.

### Cited Findings
- `https://github.com/TouqeerAhmad/skyline_detection` (linked from [Ahmad 2021](https://arxiv.org/pdf/2107.10997)):
  - Contents: `train.py` / `test.py` for the shallow filters; DP in MATLAB (tested on 2016); `Horizon_DCSI.py`; ground-truth folders for Basalt, CH1 subsets and web_dataset; GeoPose3K images used for testing.
  - The README says the CH1 copy is for convenience and that the original copyrights apply.
  - A LICENSE file exists, but the fetch did not show its type ([GitHub](https://github.com/TouqeerAhmad/skyline_detection)).
- `nsbradford/HorizonCV` on GitHub reimplements the Ettinger covariance-determinant criterion for a linear horizon ([GitHub](https://www.github.com/nsbradford/HorizonCV)). Licence not checked.

### Gaps
- The licence of `skyline_detection` is unknown; open its LICENSE file directly.
- No open implementations found for Lie et al. 2005, Hung et al. 2013, Saurer et al. 2016 (ALE), or Grelsson et al.
