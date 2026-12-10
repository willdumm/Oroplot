# Learned sky segmentation and skyline detection for iPhone and browser (as of 2026-12-10)

Scope note: 18 tool calls were used. Items marked **UNVERIFIED** come from background knowledge, not from a primary source fetched in this session. Treat them as leads to check, not facts.

## Datasets and benchmarks (SkyFinder, ADE20K, Cityscapes, GeoPose3K, CH1/CH2)

### Takeaway
SkyFinder is the main sky/non-sky benchmark. It is webcam imagery, so there is one fixed mask per camera, and it has no mountain or haze subset. The mountain skyline sets used in this literature are CH1, CH2 and GeoPose3K-derived Flickr images. Their ground truth comes from DEM renders, which is close to this project's setting. The general-purpose sets (ADE20K, Cityscapes) are licensed for non-commercial use only, and that affects any weights trained on them.

### Cited Findings
- SkyFinder (Mihail et al., WACV 2016, "Sky Segmentation in the Wild: An Empirical Study") has about 90,000 labelled outdoor images from the AMOS webcam archive, with hand-made sky/ground masks for each camera. — [Skyfinder project page](https://cs.valdosta.edu/~rpmihail/skyfinder); [Zenodo record](https://zenodo.org/record/5884485)
- The images come from 53 AMOS webcams, and each camera's stable image sequence shares one mask. A 2017/2018 study could get only 45 of the 53 cameras. — [Zenodo](https://zenodo.org/record/5884485); [Segmenting Sky Pixels in Images, arXiv 1712.09161](https://arxiv.org/abs/1712.09161)
- That study (arXiv 1712.09161) fine-tuned RefineNet on SkyFinder and reports a 12.26% improvement in misclassification rate over the off-the-shelf model. This figure comes from a search summary: the PDF did not parse, so the details are **not verified**. — [arXiv 1712.09161](https://arxiv.org/abs/1712.09161)
- HazySky (Sensors 2018, "Sky Detection in Hazy Image") built its own 500-image hazy/foggy dataset, evaluated on it and on SkyFinder, and argues that existing sky detectors struggle with haze. — [MDPI Sensors 18(4):1060](https://www.mdpi.com/1424-8220/18/4/1060); [PMC5948826](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC5948826/)
- CH1: about 200 training images (203 in the methods section), used to train or fine-tune skyline models. In Ahmad et al. 2018 the test set is 2,895 Flickr mountain images whose ground-truth skylines were **rendered from DEMs** using GPS and camera intrinsics (a GeoPose3K-style construction). CH2 (948 images) is the Saurer et al. test set. — [Ahmad, Campr, Čadík, Bebis, arXiv 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105)
- YUNet (2025) used CH1 (165 images, resized to 1024×679) only for testing skyline detection. — [YUNet, arXiv 2502.12449](https://arxiv.org/html/2502.12449v1)
- A shallow-learning skyline paper (arXiv 2107.10997) evaluates on GeoPose3K. It states that scene-parsing networks adapted for sky segmentation outperform it, while it is comparable to dedicated skyline detectors such as Horizon-DCSI-CH1. — [arXiv 2107.10997](https://arxiv.org/pdf/2107.10997)
- ADE20K has 150 classes, 35 of them "stuff" classes (wall, sky, road). The original authors note that the best-segmented categories are stuff classes such as sky, building and road. In the common 0-indexed 150-class list, sky is index 2. — [Zhou et al., arXiv 1608.05442](https://arxiv.org/pdf/1608.05442); [Ultralytics ADE20K config](https://docs.ultralytics.com/datasets/semantic/ade20k)
- ADE20K licence: MIT CSAIL does not own the image copyrights. The terms allow non-commercial research and educational use only, and a for-profit employer is also bound by them. — [ADE20K terms](https://ade20k.csail.mit.edu/terms)
- Cityscapes licence: free for non-commercial purposes only. Commercial use of the dataset "or any derivative work" is prohibited. — [Cityscapes licence](https://www.cityscapes-dataset.com/license/)
- SkyMatte is a newer dataset of high-quality sky alpha mattes, built for sky-replacement matting. — [SkyMatte project page (NTU)](https://www.csie.ntu.edu.tw/~cyy/skymatte) (contents and licence not read)

### Inferences
- None of these benchmarks covers photos taken from inside an aircraft (wing, strut, window frame), and none has a haze-graded mountain split. The project would need its own labelled test set, which DEM-rendered skylines on its own Kodiak photos could supply, as CH1/GeoPose3K do.
- Whether model weights trained on ADE20K or Cityscapes are a "derivative work" is a legal question. Cityscapes' wording explicitly covers derivative works, so weights trained on Cityscapes are the riskier case for a commercial app.
- SkyFinder's fixed-camera, one-mask-per-camera design means a high IoU there (e.g. 0.986) mostly reflects consistent large-area labelling, not accurate skyline pixels on far, faint ridges.

### Gaps
- Licence terms for SkyFinder, GeoPose3K and CH1/CH2 were not checked.
- I did not confirm whether GeoPose3K ships per-pixel semantic labels or only depth/pose.
- Basalt Hills appears neither in Ahmad et al. 2018 nor in anything else I read. Its existence and contents are **unverified**.

## Dedicated sky / skyline networks

### Takeaway
The published mountain-skyline results put fine-tuned general segmentation networks (FCN, DeepLab, PSPNet, YOLO-seg variants) at about 1–2 px mean skyline error on CH1 after post-processing. The sky-replacement networks (SkyAR) target matting quality, not geometric accuracy, and carry non-commercial licences.

### Cited Findings
- Ahmad et al. (arXiv 1805.08105, 2018) compare DCSI (SVM plus DP), ALE (Saurer et al., energy minimisation plus DP), FCN-8s/16s/32s and SegNet, testing on 2,895 mountain images. Without post-processing: FCN8s-SiftFlow-s reaches accuracy 0.9438 with a mean pixel distance of 37.9 px; Horizon-ALE-CH1 0.9428 / 44.7 px; FCN8s-Pascal 0.9083 / 29.9 px; DCSI 0.8756 / 99.4 px; SegNet-CH1 0.8290 / 90.4 px. After post-processing, FCN8s-SiftFlow-s reaches 0.9563 accuracy. — [arXiv 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105)
- Failure modes reported in that paper: "sky holes" inside non-sky regions and non-sky "flying objects" in the sky (physically implausible topology), and poor results from SegNet trained on urban data (domain shift). Its metric assumes one horizon pixel per column, which is less accurate for steep peaks. — [arXiv 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105)
- YUNet (Feb 2025) is a YOLOv11-seg variant with VanillaNet backbones in n/s/m/l/x sizes. Trained on SkyFinder (77,535 training / 13,914 test images), YUNet-x reaches IoU 0.9858, Dice 99.25% and accuracy 99.57%. Skyline extraction is edge detection on the mask. On CH1 the mean skyline error is 1.36 px (σ 1.05, maximum 9.24); MSSDN does slightly better at 1.25 px. Baselines include DeepLabv3, FCN8s/16s/32s, PSPNet, Shallow Learning and DCNN-DSI. The paper gives no parameter counts or speed. It is internally inconsistent about whether training used SkyFinder or GeoPose3K, and it does not discuss haze or clouds. — [arXiv 2502.12449](https://arxiv.org/html/2502.12449v1)
- YUNet code is at github.com/kuazhangxiaoai/SkylineDet-YOLOv11Seg. The paper states no licence. — [arXiv 2502.12449](https://arxiv.org/html/2502.12449v1)
- SkyAR / "Castle in the Sky" (Zou, arXiv 2010.11800) includes a sky matting network. The README licence is **CC BY-NC-SA 4.0 (non-commercial)**, and the README warns that the network was trained only on daytime images. — [SkyAR GitHub](https://github.com/jiupinjia/SkyAR); [arXiv 2010.11800](https://ar5iv.labs.arxiv.org/html/2010.11800)

### Inferences
- The best reported numbers (about 1.3 px on CH1) come from mask-plus-edge pipelines. That fits the project's design of using a learned sky-probability map as the per-pixel cost in the existing column DP, which already guarantees a single boundary per column and so removes the "sky holes" and "flying objects" failure mode.
- YUNet is built on Ultralytics YOLOv11. Ultralytics code is AGPL-3.0 (**UNVERIFIED** in this session), which would matter for a closed iOS app.

### Gaps
- Porzi et al. 2016 ("deep horizon learning") was not fetched, so I have no verified numbers for it.
- MSSDN's paper, size and licence were not identified.
- No dedicated sky network I found reports latency on a phone or in a browser.

## General segmentation models with a sky class (SegFormer, DeepLab, SAM family, etc.)

### Takeaway
ADE20K-trained models output a "sky" class directly, but the official NVIDIA SegFormer weights are non-commercial. Keras-hub publishes SegFormer ADE20K weights under MIT. Promptable models in the SAM family have permissive licences (SAM 2.1 under Apache-2.0, MobileSAM under Apache-2.0 or MIT depending on the source) and could support user hints, but they have no "sky" semantics and their encoders are heavy at 1024².

### Cited Findings
- NVlabs SegFormer README: "SegFormer may be used non-commercially, meaning for research or evaluation purposes only. For business inquiries, please visit … NVIDIA Research Licensing." — [NVlabs/SegFormer](https://github.com/NVlabs/SegFormer)
- The Hugging Face nvidia/mit-b0 card says "license: other" and points to the NVIDIA licence. Third-party conversions of NVIDIA's ADE20K checkpoints mark them as non-commercial (LicenseRef-NVIDIA-Source-Code-License-NC). — [nvidia/mit-b0](https://huggingface.co/nvidia/mit-b0); [nvidia/segformer-b0-finetuned-ade-512-512](https://huggingface.co/nvidia/segformer-b0-finetuned-ade-512-512); [LibreYOLO SegFormer-b0](https://huggingface.co/LibreYOLO/LibreSegformerb0-sem); [fastforks/segformer](https://huggingface.co/fastforks/segformer)
- Keras `segformer_b1_ade20k_512`: the card says the weights are "released under the MIT License", with code under Apache-2.0, 13.68M parameters, fine-tuned on ADE20K at 512×512. The card does not say whether the weights were converted from NVIDIA's checkpoints, so their provenance is **unverified**. (The card text also says "MiT-B0 backbone" although the name says b1.) — [keras/segformer_b1_ade20k_512](https://huggingface.co/keras/segformer_b1_ade20k_512)
- **UNVERIFIED (from memory of the SegFormer paper, arXiv 2105.15203):** SegFormer-B0 has about 3.8M parameters and 37.4 ADE20K mIoU; B5 has about 85M parameters and about 51 mIoU. Check the paper's Table 1 before quoting.
- MobileSAM: about 10.1M parameters and 40.7 MB, against 78.1 MB for SAM2-t and 162 MB for SAM2-b (Ultralytics comparison). A Core ML conversion of MobileSAM is about 19 MB, needs iOS 17+ and peaks at about 300 MB of RAM. — [Ultralytics MobileSAM docs](https://docs.ultralytics.com/models/mobile-sam); [MobileSAM-CoreML](https://huggingface.co/mlboydaisuke/MobileSAM-CoreML)
- MobileSAM licence: one model listing says Apache-2.0 with commercial use allowed; Qualcomm AI Hub gives the source model as Apache-2.0. The sources are not fully consistent, and one copy cites MIT. — [fastforks/mobile-sam](https://huggingface.co/fastforks/mobile-sam); [Qualcomm AI Hub MobileSAM](https://aihub.qualcomm.com/models/mobilesam)
- SAM 2.1 weights are Apache-2.0, according to a NOTICE in a derived repository; Meta's repository was not fetched. — [sam2-lite NOTICE](https://huggingface.co/Pablopigue/sam2-lite)
- Original SAM takes more than 10 s on an iPhone CPU. On iPhone 12 with Core ML at 1024×1024, the RepViT-SAM encoder runs in 48.9 ms, while MobileSAM and ViT-B ran out of memory in that benchmark. — [arXiv 2312.05760](https://arxiv.org/html/2312.05760v2)
- Apple's DeepLabV3 Core ML model: DeepLabV3.mlmodel is 8.6 MB, the FP16 version 4.3 MB and the Int8 LUT version 2.3 MB. Apple's page states neither classes nor latency. The source is TF models research/deeplab, which is PASCAL VOC (21 classes, **no sky class**; the VOC class list is UNVERIFIED here but standard). — [Apple Core ML Models](https://developer.apple.com/machine-learning/models/)
- Apple DETR-ResNet50 semantic segmentation (COCO 2017): 43M parameters, an 85.5 MB F16 package, 34 ms on iPhone 16 Pro and 51 ms on iPhone 13 Pro Max. — [Apple Core ML Models](https://developer.apple.com/machine-learning/models/). (UNVERIFIED: whether its label set includes COCO-stuff "sky". COCO panoptic has "sky-other-merged", but I did not check which head Apple exported.)
- Apple's Hugging Face models apple/deeplabv3-mobilevit-{xx-small,small} ship a Core ML .mlpackage. They are fine-tuned on PASCAL VOC at 512×512 (1.9M / 2.9M / 6.4M parameters for XXS / XS / S), so they have **no sky class**. — [apple/deeplabv3-mobilevit-small](https://huggingface.co/apple/deeplabv3-mobilevit-small); [apple/deeplabv3-mobilevit-xx-small](https://huggingface.co/apple/deeplabv3-mobilevit-xx-small)

### Inferences
- The off-the-shelf mobile options from Apple and Google are trained on VOC or COCO-things, not on an ADE20K/COCO-stuff label set, so none of them outputs sky. The realistic paths are (a) an ADE20K-class model with a clean licence (Keras SegFormer, provenance to be confirmed), or (b) fine-tuning a small permissively licensed backbone (MobileNet, MobileViT or similar) on sky masks. (b) also deals with the aircraft-interior domain.
- A SAM-family model prompted with points or a box (e.g. a user tap in the sky, or a box from the DEM-predicted horizon band) could give a class-agnostic sky mask. Its known weakness on low-contrast boundaries (**UNVERIFIED**) may hurt it on hazy far ridges.

### Gaps
- No primary source fetched gives per-class sky IoU on ADE20K for any model.
- BiSeNet, PIDNet, Mask2Former, OneFormer and CLIPSeg were not researched within the call budget: no numbers or licences.
- EfficientSAM's licence and phone latency were not found.

## Apple on-device options (Vision, Core Image, Core ML gallery)

### Takeaway
Vision has no public sky-segmentation request. iPhone camera captures can carry a sky semantic-segmentation matte as HEIC auxiliary data, readable through Core Image, but this applies only to photos captured by Apple's camera pipeline on supported devices, not to arbitrary images. Apple uses sky segmentation internally (Photographic Styles).

### Cited Findings
- Apple's research says person, skin and **sky** segmentation power Photographic Styles. — [Apple ML Research](https://machinelearning.apple.com/research/salient-object-segmentation)
- A developer forum thread shows a sky matte being loaded from a HEIC through Core Image's auxiliary semantic-segmentation sky-matte option. The poster's AVCapture session listed only hair, skin, teeth and glasses as available matte types, and producing the sky matte from their own capture remained unresolved. — [Apple Developer Forums thread 735020](https://developer.apple.com/forums/thread/735020); [AVSemanticSegmentationMatte docs](https://developer.apple.com/documentation/avfoundation/avsemanticsegmentationmatte)
- The Vision framework's public segmentation covers people (VNGeneratePersonSegmentationRequest) and foreground subject lifting. — [Vision: segmenting individuals](https://developer.apple.com/documentation/vision/segmenting-and-colorizing-individuals-from-a-surrounding-scene); [Vision: visual effects on foreground subjects](https://developer.apple.com/documentation/vision/applying-visual-effects-to-foreground-subjects)

### Inferences
- For photos shot with the iPhone Camera app, an embedded sky matte may already exist in the HEIC at no cost. It is worth checking whether the project's Kodiak HEICs carry `kCGImageAuxiliaryDataTypeSemanticSegmentationSkyMatte` (the exact constant name is **UNVERIFIED**). It would not exist for Live Photo video frames, for imported JPEGs, or on the web.

### Gaps
- I could not confirm from current documentation which iOS version and devices write the sky matte, or whether that requires Portrait or other modes.

## Browser options (MediaPipe, ONNX Runtime Web, TF.js, WebGPU)

### Takeaway
None of MediaPipe's image segmenter models has a sky class. ONNX Runtime Web with WebGPU is the general route for running a custom ONNX sky model in the browser. I found no SegFormer-in-browser latency figures, so the project would need to benchmark it.

### Cited Findings
- MediaPipe Image Segmenter models (Pixel 6 latency, CPU/GPU):
  - SelfieSegmenter: 256², background/person, 33/35 ms
  - HairSegmenter: 512², 58/52 ms
  - SelfieMulticlass: 256², 6 classes (background, hair, body-skin, face-skin, clothes, others), 218/71 ms
  - DeepLab-V3: 257², float32, classes "including background, person, cat, dog, and potted plant", 124/103 ms

  No sky class is listed. The page states no sizes or licences. — [MediaPipe Image Segmenter guide](https://developers.google.com/edge/mediapipe/solutions/vision/image_segmenter)
- MediaPipe's DeepLab-V3 has the PASCAL VOC 21-class label set (0–20) according to a secondary tutorial, which would mean no sky. — [theneuralbase tutorial](https://theneuralbase.com/mediapipe/learn/intermediate/multi-class-segmentation/)
- ONNX Runtime Web added a WebGPU backend in release 1.17 (Feb 2024) and demonstrated Segment Anything on both the WASM and WebGPU backends. — [Microsoft Open Source blog](https://opensource.microsoft.com/blog/2024/02/29/onnx-runtime-web-unleashes-generative-ai-in-the-browser-using-webgpu/)
- An empirical study finds in-browser inference latency averages 16.9× native on CPU and 30.6× native on GPU across general DL models. — [Anatomizing Deep Learning Inference in Web Browsers, arXiv 2402.05981](https://arxiv.org/html/2402.05981v2)
- A blog claims WebGPU is 10–15× faster than WASM. Its methodology is unverified. — [SitePoint](https://www.sitepoint.com/webgpu-vs-webasm-transformers-js/)

### Inferences
- MediaPipe would only help as a runtime (via a custom TFLite model with metadata), not as a source of a ready-made sky model.
- The project's web page is Rust compiled to wasm. The ML part would probably run in JS through ORT-Web or WebGPU, with its probability map handed to the wasm DP. A small model at about 256–512 px input is the plausible size class.

### Gaps
- I found no measured latency for any sky or semantic-segmentation model in ORT-Web or TF.js on a phone browser (Safari iOS WebGPU in particular).

## Known failure modes: haze, distant ridges, boundary sharpness, aerial domain shift

### Takeaway
The literature confirms haze, domain shift and topological artefacts as problems but offers little quantitative evidence for faint distant ridges or aircraft-interior occluders. The project's existing DP constraint (one boundary per column, within a row band) directly addresses the topological artefacts.

### Cited Findings
- Hazy-sky detection: existing sky detectors struggle where haze affects the sky region, which motivated a dedicated 500-image hazy dataset. — [Sensors 2018, PMC5948826](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC5948826/)
- Domain shift: SegNet trained on urban street scenes performs poorly on mountains. FCN produces sky holes and floating non-sky blobs. — [arXiv 1805.08105](https://ar5iv.labs.arxiv.org/html/1805.08105)
- Accuracy near the boundary is the hardest part even for YUNet, and harsh weather and lighting are named as challenges. — [arXiv 2502.12449](https://arxiv.org/html/2502.12449v1)
- SkyAR's matting network was trained on daytime images only and may fail at night. — [SkyAR GitHub](https://github.com/jiupinjia/SkyAR)

### Inferences
- A hazy far ridge that is nearly the colour of the sky is likely to be labelled as sky by ADE20K-style models, because their annotations rarely separate faint background ranges. The learned mask would then follow a nearer ridge. This is consistent with, but not proven by, the HazySky findings. Fine-tuning on the project's own photos with DEM-rendered skylines as labels (the CH1/GeoPose3K approach) is the direct remedy.
- Aircraft structure (wing, strut, frame) would be "non-sky" for a generic model. That is correct for masking but wrong for skyline extraction. A separate "occluder" class, or a column-validity mask, would be needed.

### Gaps
- I found no paper evaluating sky segmentation on photos taken from aircraft cabins, or a quantified haze-versus-error relationship for distant ridges.

## Licences summary (commercial use)

### Takeaway
Treat as **non-commercial** unless separately licensed: NVIDIA SegFormer weights; SkyAR (CC BY-NC-SA 4.0); ADE20K and Cityscapes data, and possibly weights derived from them. **Permissive** (verify before shipping): Keras-hub SegFormer ADE20K weights (MIT, provenance unclear), SAM 2.1 (Apache-2.0), MobileSAM (Apache-2.0 or MIT). **Unknown**: YUNet code, Apple's DeepLabV3 and MediaPipe models (no sky class anyway), EfficientSAM.

### Cited Findings
- NVIDIA SegFormer: non-commercial, for research or evaluation. — [NVlabs/SegFormer](https://github.com/NVlabs/SegFormer)
- SkyAR: CC BY-NC-SA 4.0. — [SkyAR GitHub](https://github.com/jiupinjia/SkyAR)
- ADE20K: non-commercial research and education only. — [ADE20K terms](https://ade20k.csail.mit.edu/terms)
- Cityscapes: non-commercial; derivative works are also barred from commercial use. — [Cityscapes licence](https://www.cityscapes-dataset.com/license/)
- Keras SegFormer ADE20K: weights MIT, code Apache-2.0. — [keras/segformer_b1_ade20k_512](https://huggingface.co/keras/segformer_b1_ade20k_512)
- SAM 2.1: Apache-2.0 (via a derived repository's NOTICE). — [sam2-lite](https://huggingface.co/Pablopigue/sam2-lite)
- MobileSAM: Apache-2.0 per the listings, with some inconsistency. — [fastforks/mobile-sam](https://huggingface.co/fastforks/mobile-sam); [Qualcomm AI Hub](https://aihub.qualcomm.com/models/mobilesam)

### Inferences
- Even MIT-licensed weights trained on ADE20K inherit the question of ADE20K's terms. The cleanest commercial path is to fine-tune a permissively licensed ImageNet or self-supervised backbone on project-owned photos labelled from DEM renders.

### Gaps
- The licences of Meta's SAM2 repository and of the EfficientSAM, YUNet and SkyFinder data were not read from primary sources.
