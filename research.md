# Drone Computer Vision & 3D Reconstruction — Complete Technical Research

> **Document Purpose**: Deep technical research covering every algorithm, tool, and pipeline needed to capture drone video/images and reconstruct a 3D model of the environment. Written for a hackathon team making real engineering decisions.

---

# SECTION 1 — THE COMPLETE ENGINEERING PIPELINE

## 1.1 High-Level Architecture

The entire problem can be understood as a single data-processing pipeline. A drone flies over an area, its camera captures images, and software converts those images into a 3D model.

```
┌─────────────────────────────────────────────────────────────────┐
│                        DRONE PLATFORM                          │
│                                                                 │
│  ┌──────────┐  ┌─────┐  ┌─────┐  ┌──────────┐  ┌───────────┐ │
│  │ RGB      │  │ IMU │  │ GPS │  │ Flight   │  │ Companion │ │
│  │ Camera   │  │     │  │     │  │Controller│  │ Computer  │ │
│  └────┬─────┘  └──┬──┘  └──┬──┘  └────┬─────┘  └─────┬─────┘ │
│       │            │        │           │              │        │
└───────┼────────────┼────────┼───────────┼──────────────┼────────┘
        │            │        │           │              │
        ▼            ▼        ▼           │              │
┌───────────────────────────────┐         │              │
│   Image / Video Capture       │◄────────┘              │
│   (H.264 or RAW frames)      │                         │
└───────────┬───────────────────┘                         │
            │                                             │
            ▼                                             │
┌───────────────────────────────┐                         │
│   Transfer to Processing      │◄────────────────────────┘
│   (SD card, WiFi, or USB)     │
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Frame Extraction            │  ← FFmpeg: extract frames from video
│   & Quality Filtering         │  ← Remove blurry/redundant frames
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Camera Calibration          │  ← Compute intrinsic parameters
│   (Focal length, distortion)  │  ← Chessboard / ChArUco pattern
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Feature Detection           │  ← ORB, SIFT, AKAZE
│   Find distinctive points     │  ← Corners, blobs, edges
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Feature Matching            │  ← BFMatcher, FLANN
│   Connect same points across  │  ← Lowe's ratio test
│   multiple images             │  ← RANSAC outlier rejection
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Camera Pose Estimation      │  ← Essential/Fundamental matrix
│   Where was the camera for    │  ← PnP solver
│   each image?                 │  ← RANSAC
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Structure from Motion (SfM) │  ← Incremental or Global SfM
│   + Bundle Adjustment         │  ← Minimize reprojection error
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Sparse 3D Point Cloud      │  ← ~10K–100K 3D points
│   Skeleton of the scene       │
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Multi-View Stereo (MVS)     │  ← PatchMatch depth estimation
│   Dense depth from photos     │  ← Requires GPU (CUDA)
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Dense Point Cloud           │  ← Millions of 3D points
│   Detailed shape of scene     │  ← Open3D for processing
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Mesh Reconstruction         │  ← Poisson / Delaunay
│   Surface from points         │  ← Watertight triangle mesh
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Texture Mapping             │  ← Project photos onto mesh
│   Color the surface           │  ← UV unwrapping + atlas
└───────────┬───────────────────┘
            │
            ▼
┌───────────────────────────────┐
│   Final 3D Model              │  ← OBJ, PLY, glTF
│   Viewable in MeshLab,        │
│   Blender, web viewer         │
└───────────────────────────────┘
```

## 1.2 Sensor Roles — What Each Component Does

| Component | What It Provides | Necessary? | Notes |
|:---|:---|:---|:---|
| **RGB Camera** | Color images / video of the scene | **YES — Essential** | The primary data source for everything |
| **IMU** (Inertial Measurement Unit) | Angular velocity + linear acceleration at 100–1000 Hz | **Highly Recommended** | Contains accelerometer + gyroscope. Already on every flight controller |
| **Accelerometer** | Linear acceleration in 3 axes (X, Y, Z) | Part of IMU | Measures gravity direction + motion forces |
| **Gyroscope** | Angular velocity in 3 axes (roll, pitch, yaw) | Part of IMU | Measures rotation speed. Critical for stabilization |
| **Magnetometer** | Compass heading (magnetic north reference) | Optional | Helps with absolute yaw. Susceptible to magnetic interference from motors |
| **Barometer** | Atmospheric pressure → approximate altitude | Optional | Useful for altitude hold. ±1–3m accuracy |
| **GPS** | Global position (latitude, longitude, altitude) | **Recommended** | Gives absolute position. ±2–5m accuracy (standard), ±2cm (RTK) |
| **RTK GPS** | Centimeter-accurate global position | Optional (advanced) | Required for survey-grade georeferenced models |
| **LiDAR** | 3D point cloud via laser ranging | Optional | Gives direct depth. Expensive. Not needed for photogrammetry |
| **Depth Camera** (RGB-D) | Per-pixel depth + color | Optional | Intel RealSense D455, Luxonis OAK-D. Useful for indoor SLAM |
| **Stereo Camera** | Two cameras → compute depth via disparity | Optional | ZED 2i, custom stereo rigs. Better for real-time depth |
| **Flight Controller** | Autopilot: stabilization, navigation, motor control | **YES — Essential** | Pixhawk, Cube Orange. Runs PX4 or ArduPilot firmware |
| **Companion Computer** | Runs CV algorithms, SLAM, recording | **Depends** | Jetson, RPi. Needed for onboard processing; not needed for offline |
| **Ground Station** | Mission planning, telemetry monitoring, video display | **Recommended** | QGroundControl or Mission Planner. Laptop or tablet |

### What Is Actually Necessary for Our Hackathon?

**Minimum viable setup:**
1. **A drone with an RGB camera** — even a cheap action camera or smartphone
2. **A way to record video** — onboard SD card
3. **A laptop with an NVIDIA GPU** — for offline processing

**Everything else is an enhancement.** GPS helps with georeferencing. IMU helps with pose estimation. A companion computer enables onboard processing. But a working 3D reconstruction can be produced from **nothing but a video file**.

---

# SECTION 2 — DRONE COMPUTER VISION ALGORITHMS: FEATURE DETECTION

Feature detection is the foundational step. Before you can do anything — matching, pose estimation, SLAM, 3D reconstruction — you need to find "interesting" points in each image.

## 2.1 What Is a Feature?

A **feature** is a distinctive, identifiable point in an image that can be reliably found again in other images of the same scene. Good features are:
- **Repeatable**: Found in the same physical location across different viewpoints
- **Distinctive**: Different from surrounding pixels
- **Localized**: Precisely positioned

Common features include **corners** (where two edges meet), **blobs** (regions that differ from surroundings), and **edges**.

## 2.2 Algorithm Deep-Dive

### Harris Corner Detector (1988)

**What it does**: Detects corners by analyzing how the image intensity changes when a small window slides in all directions.

**Mathematical intuition**: For a small window $W$ centered at pixel $(x, y)$, compute the **structure tensor** (also called the second-moment matrix or Harris matrix):

$$M = \sum_{(u,v) \in W} \begin{bmatrix} I_x^2 & I_x I_y \\ I_x I_y & I_y^2 \end{bmatrix}$$

where $I_x$ and $I_y$ are image gradients (partial derivatives) in the x and y directions.

The eigenvalues $\lambda_1, \lambda_2$ of $M$ tell you:
- Both small → flat region (no feature)
- One large, one small → edge (not a good feature)
- Both large → **corner** (good feature!)

Harris computes a **corner response function** to avoid explicit eigenvalue computation:

$$R = \det(M) - k \cdot (\text{trace}(M))^2 = \lambda_1 \lambda_2 - k(\lambda_1 + \lambda_2)^2$$

where $k$ is typically 0.04–0.06. If $R$ is large and positive, it's a corner.

**Input**: Grayscale image
**Output**: List of corner pixel coordinates + response scores
**Advantages**: Simple, well-understood, fast
**Disadvantages**: Not scale-invariant (misses features if image is resized), not rotation-invariant
**Computational cost**: Low
**OpenCV**: `cv2.cornerHarris()`
**Hackathon suitability**: ❌ Not recommended alone — lacks scale invariance needed for drone imagery

---

### Shi-Tomasi Corner Detector (1994)

**What it does**: Improvement over Harris. Uses $\min(\lambda_1, \lambda_2)$ as the quality criterion instead of Harris's $R$ function.

**Mathematical intuition**: A point is a good feature if:

$$\min(\lambda_1, \lambda_2) > \text{threshold}$$

This is more intuitive and produces better-distributed corners.

**Input**: Grayscale image
**Output**: List of N best corner coordinates (sorted by quality)
**Advantages**: Better corner selection than Harris, widely used in tracking (KLT tracker)
**Disadvantages**: Still not scale-invariant
**Computational cost**: Low
**OpenCV**: `cv2.goodFeaturesToTrack()`
**Hackathon suitability**: ✅ Good for optical flow tracking, but not for cross-image matching

---

### FAST (Features from Accelerated Segment Test, 2006)

**What it does**: Extremely fast corner detector. Tests whether pixels in a circle around a candidate point are all brighter or all darker than the center.

**Mathematical intuition**: Consider a circle of 16 pixels around candidate point $p$ with intensity $I_p$. If at least $N$ contiguous pixels (usually $N=12$) on the circle are all brighter than $I_p + t$ or all darker than $I_p - t$, then $p$ is a corner.

Uses a decision tree (machine-learned from training images) to reject non-corners in just 2–3 pixel comparisons.

**Input**: Grayscale image
**Output**: Corner locations
**Advantages**: **Extremely fast** — 10–20× faster than other detectors. Ideal for real-time
**Disadvantages**: Not scale-invariant, no orientation, produces many features in textured areas, no built-in descriptor
**Computational cost**: **Very low** (fastest detector available)
**OpenCV**: `cv2.FastFeatureDetector_create()`
**Hackathon suitability**: ✅ Great as the detector component inside ORB

---

### SIFT (Scale-Invariant Feature Transform, 2004)

**What it does**: Detects features that are invariant to scale changes, rotation, and partially invariant to illumination changes and viewpoint changes.

**Mathematical intuition**:
1. **Scale-space construction**: Build a pyramid of progressively blurred images using Gaussian blur at different scales $\sigma$. Compute Difference-of-Gaussians (DoG):
$$D(x, y, \sigma) = L(x, y, k\sigma) - L(x, y, \sigma)$$
where $L(x, y, \sigma) = G(x, y, \sigma) * I(x, y)$ is the Gaussian-blurred image.

2. **Keypoint detection**: Find local extrema in 3D (x, y, scale) — points that are maxima or minima compared to their 26 neighbors (8 spatial + 9 above + 9 below in scale).

3. **Keypoint refinement**: Sub-pixel localization using Taylor expansion. Reject low-contrast points and edge responses.

4. **Orientation assignment**: Compute gradient orientations in a region around each keypoint, build a histogram, assign the dominant orientation. This makes SIFT rotation-invariant.

5. **Descriptor**: 128-dimensional floating-point vector based on gradient histograms in 4×4 sub-regions around the keypoint.

**Input**: Grayscale image
**Output**: Keypoint locations (x, y, scale, orientation) + 128-dim float descriptors
**Advantages**: Gold standard accuracy, scale + rotation invariant, robust to illumination
**Disadvantages**: **Computationally expensive**, patent expired in 2020 (now free), large descriptor size
**Computational cost**: **High** (slowest of all listed detectors)
**OpenCV**: `cv2.SIFT_create()`
**Hackathon suitability**: ✅ **RECOMMENDED for offline photogrammetry** (COLMAP uses SIFT). Not recommended for real-time drone processing

---

### SURF (Speeded-Up Robust Features, 2006)

**What it does**: Faster approximation of SIFT using integral images and box filters.

**Mathematical intuition**: Approximates the Laplacian of Gaussian (used in SIFT) with box filters computed via integral images. Uses Haar wavelet responses for the 64-dim descriptor.

**Input**: Grayscale image
**Output**: Keypoint locations + 64-dim float descriptors
**Advantages**: 3–5× faster than SIFT, good accuracy
**Disadvantages**: **Still patented** (non-free module in OpenCV), less accurate than SIFT
**Computational cost**: Medium-High
**OpenCV**: `cv2.xfeatures2d.SURF_create()` (requires `opencv-contrib-python`)
**Hackathon suitability**: ❌ Not recommended — patented, and ORB is faster while SIFT is more accurate

---

### ORB (Oriented FAST and Rotated BRIEF, 2011)

**What it does**: Free, fast alternative to SIFT/SURF. Combines FAST detector with BRIEF descriptor, adding rotation invariance.

**Mathematical intuition**:
1. **Detection**: Uses FAST at multiple scales (image pyramid) for scale invariance
2. **Orientation**: Computes the **intensity centroid** — the vector from the corner to the center of mass of a patch — to assign an orientation angle
3. **Descriptor**: Uses **rotated BRIEF** (rBRIEF) — a binary descriptor computed by comparing pairs of pixel intensities in a pattern rotated by the keypoint's orientation

The descriptor is a **256-bit binary string** (32 bytes). Matching uses **Hamming distance** (count differing bits) instead of Euclidean distance — this is extremely fast because it maps to a single CPU instruction (`POPCNT`).

**Input**: Grayscale image
**Output**: Keypoint locations + 256-bit binary descriptors
**Advantages**: **Very fast**, free, compact descriptor, excellent for real-time
**Disadvantages**: Less robust than SIFT for large viewpoint changes, fewer features than SIFT
**Computational cost**: **Low** (10–100× faster than SIFT)
**OpenCV**: `cv2.ORB_create(nfeatures=2000)`
**Hackathon suitability**: ✅ **RECOMMENDED for real-time SLAM and visual odometry**

---

### AKAZE (Accelerated-KAZE, 2013)

**What it does**: Detects features in nonlinear scale spaces (preserving edges better than Gaussian blurring used by SIFT).

**Mathematical intuition**: Instead of Gaussian blur (which blurs edges), AKAZE uses **nonlinear diffusion** (Perona-Malik equation) that smooths flat areas while preserving edges:

$$\frac{\partial L}{\partial t} = \nabla \cdot (c(x,y,t) \cdot \nabla L)$$

where $c$ is a conductivity function that reduces diffusion at edges.

Uses **Modified-Local Difference Binary (M-LDB)** descriptors — binary descriptors that exploit gradient information.

**Input**: Grayscale image
**Output**: Keypoint locations + binary descriptors (variable size, typically 486 bits)
**Advantages**: Better edge preservation than SIFT, free, binary descriptor (fast matching)
**Disadvantages**: Slower than ORB, less widely adopted
**Computational cost**: Medium
**OpenCV**: `cv2.AKAZE_create()`
**Hackathon suitability**: ✅ Good alternative to ORB when better feature quality is needed

---

### BRISK (Binary Robust Invariant Scalable Keypoints, 2011)

**What it does**: Scale-invariant feature detection with binary descriptors.

**Mathematical intuition**: Detects corners using FAST at multiple scales (scale-space FAST on an image pyramid). Computes a 512-bit binary descriptor by sampling pixel pairs on concentric circles around the keypoint.

**Input**: Grayscale image
**Output**: Keypoint locations + 512-bit binary descriptors
**Advantages**: Scale-invariant, rotation-invariant, fast binary matching
**Disadvantages**: Larger descriptor than ORB, slightly slower, less popular
**Computational cost**: Low-Medium
**OpenCV**: `cv2.BRISK_create()`
**Hackathon suitability**: ✅ Viable alternative, but ORB is generally preferred

---

## 2.3 Feature Detector Comparison Table

| Detector | Scale Invariant | Rotation Invariant | Descriptor Type | Descriptor Size | Matching Distance | Speed | Robustness | Free/Open | Best Use Case |
|:---|:---:|:---:|:---|:---|:---|:---|:---|:---:|:---|
| **Harris** | ❌ | ❌ | None | — | — | Fast | Low | ✅ | Simple corner detection |
| **Shi-Tomasi** | ❌ | ❌ | None | — | — | Fast | Low | ✅ | Optical flow tracking |
| **FAST** | ❌ | ❌ | None | — | — | **Fastest** | Low | ✅ | Real-time detection only |
| **SIFT** | ✅ | ✅ | Float | 128 × 32-bit | Euclidean | **Slow** | **Highest** | ✅ | Offline photogrammetry |
| **SURF** | ✅ | ✅ | Float | 64 × 32-bit | Euclidean | Medium | High | ❌ Patent | Not recommended |
| **ORB** | ✅ | ✅ | Binary | 256-bit | Hamming | **Fast** | Good | ✅ | **Real-time SLAM** |
| **AKAZE** | ✅ | ✅ | Binary | 486-bit | Hamming | Medium | High | ✅ | Quality-sensitive matching |
| **BRISK** | ✅ | ✅ | Binary | 512-bit | Hamming | Fast | Good | ✅ | Alternative to ORB |

## 2.4 Recommendation

| Scenario | Recommended Detector | Reason |
|:---|:---|:---|
| **Offline 3D reconstruction** (COLMAP) | **SIFT** | Highest accuracy, COLMAP uses SIFT by default |
| **Real-time SLAM on drone** | **ORB** | Fast, ORB-SLAM3 is built on it |
| **Good quality + reasonable speed** | **AKAZE** | Better than ORB at large viewpoint changes |
| **Optical flow tracking** | **Shi-Tomasi** (GFTT) | Optimal for KLT tracker initialization |

---

# SECTION 3 — FEATURE DESCRIPTORS AND MATCHING

## 3.1 Descriptors

A **descriptor** is a numerical summary of the patch around a keypoint. It allows us to determine whether two keypoints in different images represent the same physical point.

| Descriptor | Type | Size | Matching Metric | Speed | Distinctiveness |
|:---|:---|:---|:---|:---|:---|
| SIFT | Float vector | 128 × float32 = 512 bytes | Euclidean (L2) | Slow | Highest |
| ORB (rBRIEF) | Binary string | 256 bits = 32 bytes | Hamming | **Fastest** | Good |
| BRISK | Binary string | 512 bits = 64 bytes | Hamming | Fast | Good |
| AKAZE (M-LDB) | Binary string | 486 bits ≈ 61 bytes | Hamming | Fast | High |

**Binary descriptors** are matched with **Hamming distance** — counting the number of different bits. This is done with a single CPU instruction (`POPCNT`), making it orders of magnitude faster than Euclidean distance for float descriptors.

## 3.2 Matching Techniques

### Brute-Force Matcher (BFMatcher)
Compares every descriptor in image A against every descriptor in image B. Guaranteed to find the best match, but $O(n \cdot m)$ where $n$ and $m$ are feature counts.

```python
# For binary descriptors (ORB, BRISK, AKAZE):
bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
matches = bf.match(des1, des2)

# For float descriptors (SIFT):
bf = cv2.BFMatcher(cv2.NORM_L2)
matches = bf.knnMatch(des1, des2, k=2)
```

### FLANN (Fast Library for Approximate Nearest Neighbors)
Uses hierarchical data structures (KD-trees for float descriptors, LSH for binary) to find approximate nearest neighbors much faster than brute-force. Essential when feature counts are large (>5000).

```python
# FLANN for SIFT
index_params = dict(algorithm=1, trees=5)  # KDTree
search_params = dict(checks=50)
flann = cv2.FlannBasedMatcher(index_params, search_params)
matches = flann.knnMatch(des1, des2, k=2)
```

### KNN Matching + Lowe's Ratio Test
Instead of finding just the single best match, find the **k=2** nearest neighbors. Then apply **Lowe's ratio test**:

$$\text{Accept match if } \frac{d_1}{d_2} < 0.75$$

where $d_1$ is the distance to the best match and $d_2$ is the distance to the second-best match. If the best match is significantly better than the second-best, it's likely correct. This single filter eliminates 90%+ of false matches.

```python
# Lowe's ratio test
good_matches = []
for m, n in matches:
    if m.distance < 0.75 * n.distance:
        good_matches.append(m)
```

### Cross-Check Matching
Match A→B and B→A. Only keep matches that are mutual. Effective but slower (2× the work).

## 3.3 Conceptual Example: Matching Across Frames

Imagine the drone captures two overlapping photos of a building:

```
Frame 1 (Position A)           Frame 2 (Position B, moved 5m right)
┌──────────────────┐           ┌──────────────────┐
│  ●₁ window corner│           │  window corner ●₁ │
│       ●₂ door    │           │     ●₂ door       │
│  ●₃ roof edge    │           │  ●₃ roof edge     │
│                  │           │           ●₄ tree  │
└──────────────────┘           └──────────────────┘
```

- Feature ●₁ appears in both frames at different pixel positions (because the camera moved)
- The **descriptor** at ●₁ in Frame 1 will be very similar to the descriptor at ●₁ in Frame 2
- The matcher finds that descriptor₁(Frame1) is closest to descriptor₁(Frame2)
- With enough matched points (minimum 8 for fundamental matrix), we can compute the camera's movement

## 3.4 Common Problems and Solutions

| Problem | Cause | Solution |
|:---|:---|:---|
| **Motion blur** | Drone moving fast during exposure | Use faster shutter speed (≥1/500s), global shutter camera, gimbal stabilization |
| **Lighting changes** | Sun position, clouds, shadows | Use descriptors robust to illumination (SIFT, AKAZE), histogram equalization preprocessing |
| **Repeated textures** | Windows on building, roof tiles, crop rows | Increase ratio test strictness (0.7 instead of 0.8), use geometric verification (RANSAC) |
| **Large viewpoint changes** | Drone changed angle significantly between shots | Use SIFT (most viewpoint-tolerant), increase image overlap to 75%+ |
| **Low-texture surfaces** | Water, sky, blank walls | These areas simply cannot produce features. Combine with depth sensors or ensure other textured areas are visible |
| **Fast drone movement** | Large displacement between consecutive frames | Increase frame rate, reduce speed, or use optical flow prediction |
| **Rolling shutter** | Sensor reads rows sequentially, causing skew | Use global shutter camera, or calibrate rolling shutter model |
| **Camera vibration** | Motor vibrations transmitted to camera | Use vibration dampening mounts, gimbal, or gyro-based stabilization |

---

# SECTION 4 — OPTICAL FLOW

## 4.1 What Is Optical Flow?

**Optical flow** is the apparent motion of pixels between two consecutive frames. For each pixel (or selected pixels), optical flow estimates a displacement vector $(u, v)$ showing where that pixel "moved" in the next frame.

$$\text{Pixel at } (x, y) \text{ in frame } t \rightarrow \text{Pixel at } (x+u, y+v) \text{ in frame } t+1$$

### The Brightness Constancy Assumption

Optical flow assumes that a pixel's intensity doesn't change between frames:

$$I(x, y, t) = I(x + u, y + v, t + 1)$$

Taking a first-order Taylor expansion:

$$I_x u + I_y v + I_t = 0$$

This is one equation with two unknowns ($u, v$) — the **aperture problem**. Different algorithms solve this differently.

## 4.2 Algorithms

### Lucas-Kanade (Sparse Optical Flow)
Assumes all pixels in a small window (e.g., 15×15) have the same displacement. This gives an overdetermined system solvable by least squares:

$$\begin{bmatrix} u \\ v \end{bmatrix} = (A^T A)^{-1} A^T b$$

where $A$ contains spatial gradients and $b$ contains temporal gradients.

**Tracks selected points** (typically Shi-Tomasi corners), not every pixel.

### Pyramidal Lucas-Kanade
Builds an image pyramid (downsampled copies) and computes optical flow from coarsest to finest level. This handles large displacements that the basic Lucas-Kanade misses.

**This is the standard optical flow used in drone vision.**

```python
# Lucas-Kanade optical flow in OpenCV
lk_params = dict(winSize=(21, 21), maxLevel=3,
                 criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

p0 = cv2.goodFeaturesToTrack(old_gray, maxCorners=200, qualityLevel=0.01, minDistance=10)
p1, status, err = cv2.calcOpticalFlowPyrLK(old_gray, new_gray, p0, None, **lk_params)
```

### Farnebäck (Dense Optical Flow)
Computes flow for **every pixel** by approximating each neighborhood with a polynomial and estimating displacement from polynomial coefficient changes. Much slower but gives complete motion field.

```python
flow = cv2.calcOpticalFlowFarneback(old_gray, new_gray, None, 0.5, 3, 15, 3, 5, 1.2, 0)
```

### Deep Learning Optical Flow (RAFT, FlowNet, GMFlow)
Neural networks trained on synthetic datasets. RAFT (Recurrent All-Pairs Field Transforms) is the current state of the art. Handles occlusions, large displacements, and textureless regions much better than classical methods, but requires a GPU.

## 4.3 Sparse vs Dense Optical Flow

| Property | Sparse (Lucas-Kanade) | Dense (Farnebäck / RAFT) |
|:---|:---|:---|
| Tracks | Selected points only | Every pixel |
| Speed | **Fast** (real-time on CPU) | Slow (GPU needed for real-time) |
| Output | Motion vectors for ~100–500 points | Full motion field (W×H vectors) |
| Use case | Feature tracking, VO, drone stabilization | Motion segmentation, scene flow |

## 4.4 Optical Flow vs Feature Matching

| | Feature Matching | Optical Flow |
|:---|:---|:---|
| **Between** | Any two images (can be far apart) | Consecutive frames only |
| **Handles** | Large viewpoint changes | Small frame-to-frame motion |
| **Speed** | Slower (detect + describe + match) | Faster (just track existing points) |
| **Best for** | SfM, photogrammetry | Visual odometry, tracking |

**For our project**: Use **feature matching** for offline SfM/photogrammetry. Use **optical flow** (Lucas-Kanade) for real-time visual odometry or tracking on the drone.

---

# SECTION 5 — VISUAL ODOMETRY

## 5.1 What Is Visual Odometry?

**Visual Odometry (VO)** estimates the camera's motion (position and orientation over time) by analyzing consecutive images. It answers: "How did the camera move between frame $t$ and frame $t+1$?"

The output is a trajectory — a sequence of camera poses (position + rotation) over time.

## 5.2 Types

| Type | Sensors | Scale Recovery | Accuracy |
|:---|:---|:---|:---|
| **Monocular VO** | Single RGB camera | ❌ No (scale ambiguous) | Good (relative) |
| **Stereo VO** | Two cameras (known baseline) | ✅ Yes (from baseline) | Better |
| **RGB-D VO** | RGB + depth camera | ✅ Yes (from depth) | Best (short range) |

## 5.3 The Complete VO Process

```
Frame t, Frame t+1
     │
     ▼
┌─────────────────────┐
│ Feature Detection    │  ← ORB, FAST, SIFT
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Feature Matching /   │  ← BFMatcher or Optical Flow
│ Tracking             │     (LK tracks existing points)
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Outlier Rejection    │  ← RANSAC
│ (remove bad matches) │
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Essential Matrix (E) │  ← From matched points
│ or Fundamental (F)   │     using calibrated camera
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Decompose E → R, t  │  ← Extract rotation + translation
│ Camera motion        │     (4 possible solutions, pick correct)
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Triangulation        │  ← Compute 3D positions of matched points
│ 3D landmark creation │
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│ Trajectory Update    │  ← Concatenate: T_total = T_total × T_new
│ Cumulative pose      │
└─────────────────────┘
```

## 5.4 Key Mathematical Concepts

### Fundamental Matrix ($F$)

Relates corresponding points between two uncalibrated cameras:

$$\mathbf{x'}_i^T F \mathbf{x}_i = 0$$

where $\mathbf{x}_i$ and $\mathbf{x'}_i$ are matching pixel coordinates in image 1 and image 2 (in homogeneous form). Requires **8 point correspondences** (8-point algorithm) or 7 with RANSAC.

### Essential Matrix ($E$)

Same as Fundamental but for **calibrated** cameras (when camera intrinsics $K$ are known):

$$E = K'^T F K$$

Or directly: $\mathbf{\hat{x}'}^T E \mathbf{\hat{x}} = 0$ where $\hat{x} = K^{-1} x$ are normalized coordinates.

$E$ encodes the relative rotation $R$ and translation $t$ between cameras:

$$E = [t]_\times R$$

where $[t]_\times$ is the skew-symmetric matrix of $t$. Decompose $E$ using SVD to recover $R$ and $t$.

### Homography ($H$)

Maps points between two images when the scene is **planar** (or camera undergoes pure rotation):

$$\mathbf{x'} = H \mathbf{x}$$

$H$ is a $3 \times 3$ matrix. Useful for flat terrain viewed from a drone looking straight down.

### RANSAC (Random Sample Consensus)

Feature matching always produces outliers (wrong matches). RANSAC handles this:

1. Randomly select minimum number of matches (e.g., 5 for Essential matrix)
2. Compute the model (e.g., Essential matrix) from this sample
3. Count how many other matches agree with the model (**inliers**)
4. Repeat N times, keep the model with the most inliers
5. Re-estimate the model using all inliers

**RANSAC is absolutely critical.** Without it, a single wrong match can completely destroy your pose estimate.

```python
# Essential matrix with RANSAC in OpenCV
E, mask = cv2.findEssentialMat(pts1, pts2, K, method=cv2.RANSAC, prob=0.999, threshold=1.0)
_, R, t, mask = cv2.recoverPose(E, pts1, pts2, K)
```

### PnP (Perspective-n-Point)

Given $n$ 3D-2D point correspondences (3D points from triangulation, 2D points in current image), estimate the camera pose. Used after initialization when you already have a 3D map.

$$\text{Solve for } [R | t] \text{ given: } s \cdot \mathbf{x}_i = K [R | t] \mathbf{X}_i$$

```python
success, rvec, tvec, inliers = cv2.solvePnPRansac(object_points, image_points, K, dist_coeffs)
```

### Triangulation

Given two camera poses and matching 2D points, compute the 3D position of the point by finding where the two viewing rays intersect:

```python
points_4d = cv2.triangulatePoints(P1, P2, pts1.T, pts2.T)
points_3d = points_4d[:3] / points_4d[3]  # Convert from homogeneous
```

## 5.5 Monocular Scale Ambiguity

This is a fundamental problem. With a single camera, you can compute the **direction** of translation but not the **magnitude**. A scene that is 1 meter away looks identical to a scene that is 100 meters away if the camera moves proportionally.

**Solutions:**
1. **IMU integration**: Accelerometer provides absolute acceleration → integrate twice for displacement → gives metric scale
2. **GPS**: Provides absolute position → compute displacement between frames
3. **Known object size**: If you know the real-world size of something in the scene
4. **Height sensor**: Barometer or downward-facing rangefinder gives altitude → ground scale

This is why **Visual-Inertial Odometry (VIO)** is strongly preferred for drones — the IMU solves the scale problem.

---

# SECTION 6 — SLAM ALGORITHMS

## 6.1 What Is SLAM?

**Simultaneous Localization and Mapping (SLAM)** solves two problems at once:
- **Localization**: Where is the drone right now?
- **Mapping**: What does the environment look like?

Unlike pure Visual Odometry, SLAM also:
- Builds and maintains a **persistent map** of the environment
- Performs **loop closure** — recognizes when you return to a previously visited location and corrects accumulated drift
- Performs **global optimization** of the entire trajectory and map

## 6.2 SLAM System Comparison

| System | Sensors | Architecture | Real-Time | Map Output | License | Maintenance | ROS 2 |
|:---|:---|:---|:---:|:---|:---|:---|:---:|
| **ORB-SLAM3** | Mono/Stereo/RGB-D + optional IMU | Keyframe BA (g2o) | ✅ | Sparse point cloud | GPLv3 | Stagnant (community forks) | Community |
| **VINS-Fusion** | Mono/Stereo + IMU + optional GPS | Sliding-window (Ceres) | ✅ | Sparse + trajectory | GPLv3 | Low activity | Community |
| **OpenVINS** | Mono/Stereo + IMU (multi-camera) | MSCKF + EKF | ✅ | Sparse + trajectory | GPLv3 | **Active** | **Official** |
| **RTAB-Map** | Mono/Stereo/RGB-D/LiDAR + IMU + GPS | Memory graph + DBoW | ✅ | Dense point cloud, OctoMap, mesh | **BSD-3** | **Active** | **Official** |
| **Kimera** | Stereo + IMU | Factor graph (GTSAM) + TSDF | ✅ | Semantic mesh | BSD-3 | Maintenance (→Hydra) | Community |
| **FAST-LIO2** | LiDAR + IMU | IEKF + ikd-Tree | ✅ | Dense LiDAR map | GPLv3 | Active (HKU) | Community |
| **Basalt** | Mono/Stereo + IMU | Square-root factor graph | ✅ | Sparse + trajectory | BSD-3 | Stable | Community |
| **COLMAP** | Images (offline) | Incremental SfM + BA | ❌ | Sparse/Dense point cloud | BSD-3 | **Active** | N/A |

## 6.3 Detailed System Profiles

### ORB-SLAM3
- **Repository**: https://github.com/UZ-SLAMLab/ORB_SLAM3
- **What it does**: The most complete open-source visual SLAM system. Handles monocular, stereo, RGB-D cameras, all with optional IMU.
- **Key innovation**: Multi-map Atlas system — stores disconnected submaps and merges them on loop closure.
- **Hardware**: Needs a decent CPU. Runs on Jetson Orin at 30–60 FPS. Marginal on Jetson Nano (~10–15 FPS). Won't run well on Raspberry Pi 4.
- **Pros**: Excellent accuracy, robust relocalization, multi-sensor support
- **Cons**: GPLv3 license, upstream development stagnant, requires community forks for ROS 2
- **Hackathon verdict**: **RECOMMENDED** if you have a Jetson Orin or good laptop

### OpenVINS
- **Repository**: https://github.com/rpng/open_vins
- **Documentation**: https://docs.openvins.com/
- **What it does**: Visual-Inertial Odometry using an Extended Kalman Filter (MSCKF architecture). Designed specifically for resource-constrained robots.
- **Key innovation**: Bounded, deterministic compute time (unlike optimization-based systems that can spike). Online calibration of camera-IMU extrinsics and time delays.
- **Hardware**: Runs on **Raspberry Pi 4** at 20–30 Hz. Runs on RPi 5 at 30–40 Hz with minimal CPU.
- **Pros**: Lightest compute of any VIO system, official ROS 2, actively maintained, auto-calibration
- **Cons**: Only trajectory output (no dense map), doesn't do loop closure by itself
- **Hackathon verdict**: **RECOMMENDED** for SWaP-constrained drones. Best for VIO on limited hardware

### RTAB-Map
- **Repository**: https://github.com/introlab/rtabmap
- **ROS wrapper**: https://github.com/introlab/rtabmap_ros
- **What it does**: Full SLAM with memory management. Produces dense point clouds, 2D/3D occupancy grids, and textured meshes. Supports nearly every sensor type.
- **Key innovation**: Weight-based memory manager keeps working memory bounded, transferring old nodes to long-term storage. Prevents RAM exhaustion during long missions.
- **Hardware**: Needs Jetson Orin for full capability. RPi 5 can run in lightweight mode at 10–15 Hz.
- **Pros**: Most complete output (point clouds, meshes, occupancy grids), BSD-3 license, native ROS 2
- **Cons**: Best used with a fast VIO frontend feeding it, complex to configure
- **Hackathon verdict**: **RECOMMENDED** as mapping backend paired with OpenVINS for VIO

### COLMAP (Offline SfM — not real-time SLAM)
- **Repository**: https://github.com/colmap/colmap
- **What it does**: Gold-standard offline Structure-from-Motion and Multi-View Stereo pipeline. Generates camera poses and 3D point clouds from unordered photo collections.
- **Key innovation**: Extremely robust incremental SfM with careful feature matching strategies. The foundation for NeRF and 3D Gaussian Splatting research.
- **Hardware**: Sparse SfM runs on CPU. Dense MVS **requires NVIDIA CUDA GPU** (4+ GB VRAM).
- **Pros**: Highest quality reconstruction, exhaustive matching, excellent documentation
- **Cons**: Not real-time, requires NVIDIA GPU for dense reconstruction
- **Hackathon verdict**: ✅ **TOP RECOMMENDATION for offline 3D reconstruction from drone footage**

## 6.4 Top 3 Recommendations for Hackathon

| Rank | System | Use Case | Why |
|:---|:---|:---|:---|
| **#1** | **COLMAP** | Offline 3D reconstruction from drone video/photos | Best quality, well-documented, straightforward pipeline |
| **#2** | **ORB-SLAM3** | Real-time visual SLAM on companion computer | Most complete feature set, works with monocular camera |
| **#3** | **OpenVINS** | Lightweight real-time VIO for navigation | Runs on anything, bounded compute, official ROS 2 |

---

# SECTION 7 — 3D RECONSTRUCTION FROM DRONE VIDEO

This is the core of your hackathon project. Here's exactly how images become 3D models.

## 7.1 Structure from Motion (SfM)

SfM recovers the 3D structure of a scene and camera poses from a collection of 2D images.

### Incremental SfM (used by COLMAP)

1. **Initialize**: Pick two images with good overlap, compute Essential matrix, triangulate initial 3D points
2. **Register next image**: Find 2D-3D correspondences (matching 2D features to existing 3D points), solve PnP for camera pose
3. **Triangulate new points**: Create new 3D points from newly matched features
4. **Bundle Adjustment**: Jointly optimize ALL camera poses and ALL 3D points to minimize total reprojection error:

$$\min_{R_i, t_i, X_j} \sum_{i,j} \rho\left(\left\| \pi(R_i, t_i, X_j) - x_{ij} \right\|^2\right)$$

where $\pi$ projects 3D point $X_j$ into camera $i$, $x_{ij}$ is the observed 2D position, and $\rho$ is a robust loss function (Huber or Cauchy) that handles outliers.

5. **Repeat** steps 2–4 for remaining images

### Global SfM (used by OpenMVG)

Instead of adding images one by one:
1. Solve all pairwise relative rotations
2. Solve for global rotations simultaneously (rotation averaging)
3. Solve for global translations (translation averaging)
4. Triangulate and run Bundle Adjustment

**Faster** than incremental (no repeated BA), less drift, but less robust to outliers.

### Bundle Adjustment

The most computationally expensive step. Solves a massive nonlinear least-squares problem using the **Levenberg-Marquardt** algorithm. The system can have thousands of cameras and millions of 3D points.

Why "bundle"? Because it adjusts the "bundles" of rays from each camera to each 3D point simultaneously.

COLMAP uses the **Ceres Solver** library for this.

## 7.2 Multi-View Stereo (MVS)

SfM produces a **sparse** point cloud (thousands of points). MVS produces a **dense** point cloud (millions of points) by estimating depth for (almost) every pixel in every image.

### How MVS Works

1. For each reference image, select neighboring source images (from SfM camera poses)
2. For each pixel in the reference image, search along the **epipolar line** in source images for the best matching location
3. The PatchMatch algorithm efficiently propagates good depth hypotheses to neighboring pixels
4. Check **multi-view consistency** — a depth estimate is valid only if it agrees across multiple source views
5. Fuse all per-image depth maps into a single dense point cloud

### PatchMatch Stereo (used by COLMAP)
- Random initialization of depth + normal hypotheses
- Iterative propagation: good hypotheses spread to neighbors
- Random perturbation: try variations of current hypothesis
- **Runs on GPU** — CUDA required

## 7.3 Point Cloud Processing

After MVS, you have a dense point cloud — millions of 3D points with colors. Before meshing, clean it up:

- **Statistical Outlier Removal**: Remove points whose distance to neighbors is statistically unusual
- **Radius Outlier Removal**: Remove points with too few neighbors within a given radius
- **Voxel Downsampling**: Reduce point count by averaging points within each voxel grid cell
- **Normal Estimation**: Compute surface normal at each point (required for Poisson reconstruction)

```python
import open3d as o3d

pcd = o3d.io.read_point_cloud("dense_cloud.ply")

# Statistical outlier removal
pcd_clean, ind = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)

# Voxel downsampling
pcd_down = pcd_clean.voxel_down_sample(voxel_size=0.02)

# Normal estimation
pcd_down.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
```

## 7.4 Mesh Reconstruction

### Poisson Surface Reconstruction **RECOMMENDED**

Creates a smooth, watertight mesh from a point cloud with normals. Solves a Poisson equation to find the surface where the divergence of the indicator function matches the input normals.

**Pros**: Smooth output, handles noise, fills holes, watertight
**Cons**: Can create extra surfaces to close the mesh, requires good normals

```python
mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd_down, depth=9)
# Trim low-density vertices (removes spurious surfaces)
vertices_to_remove = densities < np.quantile(densities, 0.01)
mesh.remove_vertices_by_mask(vertices_to_remove)
```

### Ball Pivoting Algorithm (BPA)
A ball of given radius "rolls" over the point cloud; wherever it contacts 3 points, a triangle is formed.

**Pros**: Preserves fine details, no spurious geometry
**Cons**: Sensitive to point density, doesn't fill holes, requires careful radius selection

### Delaunay Triangulation
Computes the Delaunay tetrahedralization of the 3D points, then extracts the surface using graph cuts (visibility constraints).

**Pros**: Fast, used by OpenMVS
**Cons**: Requires good point distribution

### Marching Cubes
Used for implicit surface reconstruction (volumetric). Converts a volumetric representation (TSDF, SDF) into a triangle mesh by testing each voxel for surface crossings.

## 7.5 Texture Mapping

After mesh reconstruction, project original images onto the mesh surface:

1. **View selection**: For each mesh face, select the best source image (considering resolution, viewing angle, and occlusion)
2. **UV unwrapping**: Flatten the 3D mesh faces into 2D texture coordinates
3. **Color projection**: Sample pixel colors from selected source images and write them into the texture atlas
4. **Seam leveling**: Blend color differences at boundaries between different source images

OpenMVS's `TextureMesh` produces high-quality textured OBJ files.

---

# SECTION 8 — PHOTOGRAMMETRY SOFTWARE

## 8.1 Tool Comparison

| Tool | License | SfM | MVS | Textured Mesh | GPU Required | Python API | Video Input | Processing Speed (100 imgs) | Hackathon Suitability |
|:---|:---|:---:|:---:|:---:|:---:|:---:|:---:|:---|:---|
| **COLMAP** | BSD-3 | ✅ | ✅ | Basic (vertex color) | CUDA for MVS | ✅ (pycolmap) | Via extractor | 25–45 min | ✅ **Top pick** |
| **OpenDroneMap** | AGPLv3 | ✅ | ✅ | ✅ OBJ/glTF | Optional | ✅ (PyODM) | ✅ Auto FFmpeg | 15–30 min | ✅ **Easiest** |
| **Meshroom** | MPLv2 | ✅ | ✅ | ✅ Full UV | CUDA required | ✅ | ✅ Native | 25–50 min | ✅ Visual pipeline |
| **Open3D** | MIT | ❌ | ❌ | ✅ (from clouds) | Optional | ✅ First-class | RGB-D only | N/A | ✅ Post-processing |
| **OpenMVS** | AGPLv3 | ❌ | ✅ | ✅ High quality | CUDA optional | Via CLI | Frames only | Depends on SfM | ✅ Pair with COLMAP |
| **OpenMVG** | MPLv2 | ✅ | ❌ | ❌ | No | ✅ | Frames only | 10–20 min | ✅ Fast SfM |
| **RealityCapture** | Free (<$1M rev) | ✅ | ✅ | ✅ Best quality | CUDA required | Via CLI | ✅ Native | **3–8 min** | ✅ **Best quality** |
| **Metashape** | Commercial ($179+) | ✅ | ✅ | ✅ Full | CUDA optional | ✅ Python | ✅ Native | 15–30 min | ⚠️ Costs money |
| **Pix4D** | Commercial ($350/mo) | ✅ | ✅ | ✅ Full GIS | CUDA recommended | REST API | Indirect | 10–25 min | ❌ Expensive |

## 8.2 Recommendations

| Category | Recommendation | Why |
|:---|:---|:---|
| **Best open-source** | **COLMAP + OpenMVS** | COLMAP for SfM, OpenMVS for dense mesh + texturing. Full pipeline, no cost |
| **Easiest to use** | **OpenDroneMap (WebODM)** | Web interface, Docker deploy, handles everything including video input. One command |
| **Best quality** | **RealityCapture** | Now free for individuals. Fastest and highest quality. Requires NVIDIA GPU |
| **Best for automation** | **COLMAP** (CLI) or **OpenDroneMap** (PyODM) | Both have full CLI/API for scripted pipelines |
| **Limited hardware** | **OpenDroneMap** | Can run on CPU (no CUDA required), Docker-based |

---

# SECTION 9 — VIDEO → 3D SPECIFIC PIPELINES

## Pipeline A: Drone Video → COLMAP → Open3D → 3D Model **RECOMMENDED**

```
Drone Video (.mp4)
  │
  ▼  FFmpeg
Extracted Frames (every 1s or 30th frame)
  │
  ▼  Python (Laplacian variance)
Quality-Filtered Frames (remove blurry)
  │
  ▼  COLMAP feature_extractor
SIFT Features extracted
  │
  ▼  COLMAP sequential_matcher (for video) or exhaustive_matcher
Feature Matches
  │
  ▼  COLMAP mapper
Sparse Reconstruction (camera poses + sparse point cloud)
  │
  ▼  COLMAP patch_match_stereo (CUDA GPU)
Dense Depth Maps
  │
  ▼  COLMAP stereo_fusion
Dense Point Cloud (.ply)
  │
  ▼  Open3D
Cleaned Point Cloud (outlier removal + downsampling)
  │
  ▼  Open3D Poisson Reconstruction
Mesh (.ply)
  │
  ▼  OpenMVS TextureMesh (or Meshroom Texturing)
Textured 3D Model (.obj + .mtl + texture.png)
```

**Hardware**: Laptop with NVIDIA GPU (RTX 3060 or better)
**Software**: FFmpeg, Python, COLMAP, Open3D, OpenMVS
**Processing time**: 30–90 minutes for ~200 frames
**Hackathon feasibility**: ✅ **Highly recommended** — most realistic and demonstrable

## Pipeline B: Drone Images → OpenDroneMap → Textured Model

```
Drone Photos (or video auto-extracted)
  │
  ▼  docker run opendronemap/odm
Complete automated pipeline:
  - Feature extraction
  - Matching
  - SfM
  - MVS
  - Mesh + Texture
  - Orthophoto + DEM
  │
  ▼
outputs/odm_texturing/odm_textured_model_geo.obj
outputs/odm_orthophoto/odm_orthophoto.tif
outputs/odm_dem/dsm.tif
```

**Hardware**: Any computer with 16+ GB RAM. GPU optional.
**Software**: Docker, OpenDroneMap
**Processing time**: 30–180 minutes
**Hackathon feasibility**: ✅ **Easiest — one Docker command**

## Pipeline C: Drone Video → SLAM → Live Point Cloud

```
Drone Camera (live feed)
  │
  ▼  ROS 2 camera driver
Live frames at 30 FPS
  │
  ▼  ORB-SLAM3 / OpenVINS
Real-time camera pose + sparse 3D map
  │
  ▼  RViz2 visualization
Live 3D point cloud display
```

**Hardware**: Jetson Orin Nano/NX onboard drone
**Software**: ROS 2, ORB-SLAM3, RViz2
**Processing time**: Real-time
**Hackathon feasibility**: ⚠️ Complex setup, impressive demo but hard to get working quickly

## Pipeline D: Drone Video + IMU + GPS → Georeferenced 3D Map

```
Camera + IMU + GPS data
  │
  ▼  VINS-Fusion / OpenVINS
Visual-Inertial Odometry (metric scale from IMU)
  │
  ▼  GPS fusion (VINS-Fusion globalFusion)
Georeferenced trajectory
  │
  ▼  COLMAP (with known poses)
Dense reconstruction with real-world coordinates
```

**Hardware**: Jetson Orin + GPS + IMU
**Hackathon feasibility**: ⚠️ Requires significant sensor integration work

## Pipeline E: RGB Camera + LiDAR → Fused 3D Reconstruction

```
Livox Mid-360 LiDAR + Camera + IMU
  │
  ▼  FAST-LIO2 / FAST-LIVO2
LiDAR-inertial odometry + dense colored point cloud
  │
  ▼  Direct output
High-quality 3D map with centimeter accuracy
```

**Hardware**: LiDAR sensor ($300–1500) + Jetson Orin
**Hackathon feasibility**: ❌ Expensive hardware, complex integration

---

# SECTION 10 — DRONE VIDEO RECORDING ALGORITHMS

## 10.1 Video Encoding Comparison

| Codec | Compression Ratio | Typical Bitrate (1080p30) | Latency | CPU/GPU Need | HW Encoder Support | Drone Recommendation |
|:---|:---|:---|:---|:---|:---|:---|
| **H.264/AVC** | ~100:1–150:1 | 4–8 Mbps | Ultra-low (<10 ms) | Low | **Universal** | ✅ **Default choice** |
| **H.265/HEVC** | ~200:1–300:1 | 2–4 Mbps | Low (15–35 ms) | Medium | Good (Jetson, Ambarella) | ✅ For 4K recording |
| **AV1** | ~250:1–350:1 | 1.5–3 Mbps | High | High | **No HW encode** on drones | ❌ Not ready for drones |
| **MJPEG** | ~10:1–20:1 | 30–60 Mbps | Near-zero (<5 ms) | Lowest | Universal | ✅ For CV frame feeding |

### Key Concepts

**I-frames** (Intra): Complete frames, compressed independently (like JPEG). Large but can be decoded alone.
**P-frames** (Predicted): Store only changes from previous frame. Small.
**B-frames** (Bidirectional): Store changes from both previous AND next frames. Smallest but add latency.
**GOP** (Group of Pictures): The pattern of I/P/B frames. Typical: IPPPPPPPPPPPPPPI (GOP=15).
**Keyframe interval**: How often an I-frame appears. For streaming: every 1–2 seconds. For recording: every 1–5 seconds.

**For drone recording**: Use **H.264** with `tune=zerolatency`, `bf=0` (no B-frames) for live streaming. Use **H.265** at higher quality for onboard recording.

## 10.2 Keyframe / Frame Selection for 3D Reconstruction

Not every video frame is useful. Too many similar frames waste processing time. Too few miss coverage.

### Selection Strategies

| Method | How It Works | Quality | Complexity |
|:---|:---|:---|:---|
| **Uniform sampling** | Every Nth frame (e.g., every 30th) | Okay | Trivial |
| **Blur detection** | Reject frames with Laplacian variance < threshold | Good | Low |
| **Motion-based** | Track optical flow magnitude; select when motion exceeds threshold | Good | Medium |
| **Feature overlap** | Estimate feature overlap between consecutive selected frames; target 70–80% | Best | Medium |

### Recommended Approach for Hackathon

```python
import cv2
import numpy as np

def laplacian_variance(image):
    """Higher = sharper. Typical threshold: 100-150"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return cv2.Laplacian(gray, cv2.CV_64F).var()

cap = cv2.VideoCapture("drone_flight.mp4")
fps = cap.get(cv2.CAP_PROP_FPS)
frame_interval = int(fps * 1.0)  # Extract 1 frame per second
blur_threshold = 100.0

count = 0
saved = 0
while cap.isOpened():
    ret, frame = cap.read()
    if not ret:
        break
    if count % frame_interval == 0:
        if laplacian_variance(frame) > blur_threshold:
            cv2.imwrite(f"frames/frame_{saved:05d}.jpg", frame)
            saved += 1
    count += 1
cap.release()
print(f"Extracted {saved} quality frames from {count} total")
```

### Optimal Overlap

For photogrammetry, adjacent images should share **75% forward overlap** and **60–65% side overlap**.

$$\text{Overlap \%} = \left(1 - \frac{\text{baseline distance}}{\text{ground footprint width}}\right) \times 100\%$$

$$\text{Ground footprint width} = 2 \cdot H \cdot \tan\left(\frac{\text{HFOV}}{2}\right)$$

At 50m altitude with a 70° HFOV camera: footprint ≈ 70m. For 75% overlap: capture images every ~17.5m of drone travel.

---

# SECTION 11 — VIDEO STABILIZATION

## 11.1 Stabilization Methods

| Method | Mechanism | FOV Loss | Quality | Photogrammetry Safe? |
|:---|:---|:---:|:---|:---:|
| **3-Axis Gimbal** | Brushless motors physically compensate for rotation | None | **Best** | ✅ **YES** |
| **OIS** (Optical) | Lens/sensor elements shift physically | None | Good | ⚠️ Conditional |
| **EIS** (Electronic) | Crop + digital warp per frame | 10–20% crop | Moderate | ❌ **NO** |
| **Gyro-assisted software** (Gyroflow) | Post-processing using logged IMU data | 5–15% crop | Very Good | ⚠️ Use original uncropped for SfM |

## 11.2 Why EIS Destroys Photogrammetry

> [!CAUTION]
> **NEVER enable Electronic Image Stabilization (EIS) for photogrammetric flights.**

Photogrammetry algorithms assume the camera has **fixed intrinsic parameters** (focal length, principal point, distortion). EIS dynamically crops, shifts, and warps every frame, which:
1. Changes the effective focal length per-frame
2. Shifts the principal point per-frame
3. Introduces non-rigid spatial distortion
4. Causes Bundle Adjustment to diverge or produce "bowling" artifacts

## 11.3 When Should Stabilization Happen?

| Timing | Method | Recommendation |
|:---|:---|:---|
| **Before recording** | Gimbal (hardware) | ✅ **Best for photogrammetry** |
| **During recording** | OIS in lens | ⚠️ Okay if intrinsics remain stable |
| **After recording** | Software stabilization | ❌ Do NOT use stabilized video for 3D reconstruction |
| **During reconstruction** | SLAM/SfM handles camera motion internally | ✅ The algorithms are designed for this |

**Bottom line**: Use a gimbal if available. If not, let SfM/SLAM handle unstabilized footage — they're designed for it. Do NOT apply software stabilization before feeding into a reconstruction pipeline.

---

# SECTION 12 — CAMERA CALIBRATION

## 12.1 Why Calibration Matters

Camera calibration determines the mapping between 3D world coordinates and 2D pixel coordinates. Without accurate calibration, 3D reconstruction will be distorted.

## 12.2 Intrinsic Parameters

The **camera intrinsic matrix** $K$:

$$K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$$

- $f_x, f_y$: Focal length in pixels (along x and y axes)
- $c_x, c_y$: Principal point — where the optical axis intersects the image sensor (ideally image center)

## 12.3 Distortion Coefficients

Real lenses introduce distortion:

**Radial distortion** (barrel/pincushion):
$$x_{\text{distorted}} = x(1 + k_1 r^2 + k_2 r^4 + k_3 r^6)$$

**Tangential distortion** (from imperfect lens-sensor alignment):
$$x_{\text{distorted}} = x + [2p_1 xy + p_2(r^2 + 2x^2)]$$

Parameters: $(k_1, k_2, p_1, p_2, k_3)$

## 12.4 Calibration Methods

### Chessboard Calibration (Most Common)

1. Print a chessboard pattern (e.g., 9×6 inner corners)
2. Take 15–30 photos from different angles and distances
3. OpenCV detects corner positions automatically
4. Solve for $K$ and distortion coefficients

```python
import cv2
import numpy as np

criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
objp = np.zeros((6*9, 3), np.float32)
objp[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2)

objpoints, imgpoints = [], []

for img_path in calibration_images:
    img = cv2.imread(img_path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(gray, (9, 6), None)
    if ret:
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners2)

ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)
print(f"Camera matrix:\n{K}")
print(f"Distortion: {dist}")
```

### ChArUco Calibration
Combines chessboard with ArUco markers. More robust — works even if part of the pattern is occluded.

### Self-Calibration (COLMAP)
COLMAP can estimate intrinsics during SfM without a calibration pattern, using the matched features themselves. Less accurate but zero extra effort.

## 12.5 Rolling Shutter vs Global Shutter

| Feature | Rolling Shutter | Global Shutter |
|:---|:---|:---|
| How it works | Reads sensor row by row (top to bottom) | Reads all pixels simultaneously |
| Artifact | Skew/wobble during fast motion ("jello effect") | None |
| Cost | Cheap (most consumer cameras) | Expensive (industrial/specialty) |
| For drones | ⚠️ Causes issues with vibration and fast movement | ✅ Ideal but expensive |

**For photogrammetry**: Rolling shutter is acceptable if the drone flies smoothly at moderate speed. COLMAP and ORB-SLAM3 don't have built-in rolling shutter models, but Metashape and some tools do.

**Recommendation**: Use a global shutter camera if budget allows. Otherwise, minimize vibration and fly smoothly.

---

# SECTION 13 — DRONE SENSOR FUSION

## 13.1 What Each Sensor Contributes

| Sensor | Measures | Rate | Accuracy | Drift | Best For |
|:---|:---|:---|:---|:---|:---|
| **Camera** | Visual appearance, features | 30–60 Hz | Relative | Accumulates over distance | Feature tracking, loop closure |
| **IMU (Accel + Gyro)** | Acceleration, angular velocity | 100–1000 Hz | Short-term excellent | Rapid (double-integration drift) | Fast motion, scale, orientation |
| **GPS** | Global lat/lon/alt | 1–10 Hz | ±2–5m (standard) | No drift | Absolute position, georeferencing |
| **Barometer** | Atmospheric pressure → altitude | 50–100 Hz | ±1–3m | Temperature drift | Altitude hold |
| **Magnetometer** | Magnetic field → heading | 50–100 Hz | ±2–5° | Magnetic interference | Absolute yaw reference |
| **LiDAR** | 3D point cloud via laser | 10–20 Hz (scan rate) | ±1–3cm | None (direct measurement) | Precise mapping, obstacle detection |

## 13.2 Fusion Algorithms

### Kalman Filter (KF)
For linear systems. Optimally combines noisy measurements with a predictive model:
- **Predict**: Use motion model to predict next state
- **Update**: Correct prediction using new measurement
- Maintains a state estimate and covariance (uncertainty)

### Extended Kalman Filter (EKF)
For nonlinear systems (like rotations). Linearizes using Jacobians at the current estimate. **Used by PX4's EKF2 and OpenVINS.**

### Complementary Filter
Simple, efficient fusion of gyroscope (good short-term) and accelerometer (good long-term) for orientation estimation. Uses a tunable time constant:

$$\theta = \alpha \cdot (\theta_{\text{prev}} + \omega \cdot dt) + (1 - \alpha) \cdot \theta_{\text{accel}}$$

where $\alpha \approx 0.98$. High-pass filters gyro (removes drift), low-pass filters accelerometer (removes noise).

### Factor Graph Optimization
Represents all sensor measurements as factors (constraints) in a probabilistic graph. Jointly optimizes all variables (poses, landmarks, biases) using nonlinear optimization. **Used by VINS-Fusion (Ceres), GTSAM, ORB-SLAM3 (g2o).**

### Visual-Inertial Odometry (VIO)
Tightly couples camera and IMU:
- IMU provides motion prediction between frames (handles fast motion)
- Camera provides absolute drift correction
- IMU gives metric scale to monocular camera
- Camera corrects IMU's integration drift

This is why **VIO is the standard for drone state estimation**.

---

# SECTION 14 — GPS AND GEOREFERENCED 3D MODELS

## 14.1 Why GPS Matters for 3D Models

A purely visual 3D reconstruction produces a model with **arbitrary scale and coordinate system**. It may be geometrically accurate (correct shape) but:
- Scale could be wrong (a 10m building reconstructed as 1m)
- Orientation is arbitrary (north doesn't point north)
- Position is unknown (no latitude/longitude)

## 14.2 GPS Types

| GPS Type | Accuracy | Cost | Use Case |
|:---|:---|:---|:---|
| **Standard GPS** | ±2–5 meters | $10–50 | Approximate georeferencing |
| **SBAS/DGPS** | ±0.5–1 meter | $50–200 | Better positioning |
| **RTK GPS** | ±2 centimeters | $200–2000 | Survey-grade mapping |
| **PPK** (Post-Processed Kinematic) | ±2 centimeters | $200–1000 | Same accuracy as RTK, corrected after flight |

## 14.3 Ground Control Points (GCPs)

Physical markers placed on the ground at precisely surveyed coordinates. Visible in drone imagery, they provide absolute reference points for georeferencing.

For **survey-grade accuracy**: Use 5+ GCPs distributed across the site with RTK-surveyed coordinates.

For a **hackathon**: Standard GPS coordinates embedded in image EXIF data are sufficient for approximate georeferencing. COLMAP and OpenDroneMap can read EXIF GPS tags.

## 14.4 Coordinate Systems

- **WGS84**: The GPS coordinate system (latitude, longitude, altitude)
- **UTM**: Universal Transverse Mercator — projects WGS84 onto flat zones, giving metric X/Y coordinates
- **Local NED/ENU**: Local tangent plane coordinates (North-East-Down or East-North-Up) relative to a reference point

---

# SECTION 15 — REAL-TIME VS OFFLINE 3D RECONSTRUCTION

## 15.1 Comparison

| Aspect | Real-Time (SLAM) | Offline (Photogrammetry) |
|:---|:---|:---|
| **When** | During flight | After landing |
| **Speed** | 30 FPS processing | Minutes to hours |
| **Accuracy** | Good (relative) | **Excellent** (global optimization) |
| **Output density** | Sparse point cloud | **Dense point cloud + mesh + texture** |
| **Hardware** | Companion computer on drone | Desktop/laptop GPU |
| **Power** | Limited by battery | Unlimited |
| **Complexity** | High (ROS, SLAM, onboard integration) | Moderate (run software on images) |
| **Memory** | Limited by onboard RAM | Unlimited |
| **Algorithm** | ORB-SLAM3, OpenVINS | COLMAP, OpenMVS, ODM |
| **Reliability** | Can lose tracking | Robust (retry-able) |

## 15.2 Hackathon Recommendation

> [!IMPORTANT]
> **For a hackathon, offline processing is far more realistic and will produce a more impressive demo.**

Real-time SLAM requires:
- Companion computer on the drone
- Camera driver integration
- SLAM system installation and tuning
- ROS 2 setup
- Real-time visualization

Offline processing requires:
- Record video
- Copy files
- Run COLMAP
- View result

**Start with offline. If time remains, add real-time components.**

---

# SECTION 16 — ONBOARD HARDWARE

## 16.1 Hardware Comparison for CV Tasks

| Hardware | CPU | GPU/Accel | RAM | Power | Weight | Price | ORB-SLAM3 | COLMAP Dense | Real-Time OpenCV |
|:---|:---|:---|:---|:---|:---|:---|:---:|:---:|:---:|
| **RPi 4** | 4× A72 1.5 GHz | VideoCore VI | 2–8 GB | 7 W | 46 g | $35–75 | ❌ | ❌ | ⚠️ Basic |
| **RPi 5** | 4× A76 2.4 GHz | VideoCore VII | 4–8 GB | 12 W | 46 g | $60–80 | ✅ 20–30 FPS | ❌ No CUDA | ✅ Good |
| **Jetson Nano** | 4× A57 1.43 GHz | 128 Maxwell CUDA | 4 GB | 10 W | 22 g (module) | $150–250 | ⚠️ 10–15 FPS | ❌ | ✅ |
| **Jetson Orin Nano** | 6× A78AE 1.5 GHz | 1024 Ampere CUDA | 4–8 GB | 15 W | 29 g (module) | $199–499 | ✅ 30–40 FPS | ⚠️ 8GB only | ✅✅ |
| **Jetson Orin NX** | 6–8× A78AE 2.0 GHz | 1024 Ampere CUDA + NVENC | 8–16 GB | 25 W | 29 g (module) | $399–900 | ✅ 60 FPS | ✅ | ✅✅✅ |
| **Jetson AGX Orin** | 8–12× A78AE 2.2 GHz | 2048 Ampere CUDA | 32–64 GB | 60 W | 138 g (module) | $899–1999 | ✅✅ Effortless | ✅✅ Workstation | ✅✅✅ |
| **Intel NUC 14** | 16 cores up to 5 GHz | Intel Arc + NPU | Up to 96 GB | 40 W | 180 g (decased) | $650–1200 | ✅✅ 60+ FPS | ❌ No CUDA | ✅✅✅ |
| **Laptop (RTX 3060)** | Desktop/laptop i7/Ryzen | RTX 3060 (3584 CUDA) | 16–32 GB | 100+ W | N/A | $800–1500 | ✅✅ | ✅✅ | ✅✅✅ |

## 16.2 Algorithm → Hardware Mapping

| Algorithm | Minimum Hardware | Recommended Hardware |
|:---|:---|:---|
| OpenVINS (VIO) | RPi 4 | RPi 5 or Jetson Orin Nano |
| ORB-SLAM3 (SLAM) | RPi 5 or Jetson Nano | Jetson Orin Nano/NX |
| COLMAP Sparse (SfM) | Any laptop CPU | Laptop with NVIDIA GPU |
| COLMAP Dense (MVS) | NVIDIA GPU 4+ GB VRAM | RTX 3060 (12 GB) or better |
| OpenMVS Dense | Multi-core CPU (GPU optional) | RTX 3060 + 32 GB RAM |
| Real-time H.264 encode | Jetson with NVENC | Jetson Orin NX (has NVENC) |

---

# SECTION 17 — DRONE SOFTWARE STACK

## 17.1 Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    GROUND STATION                        │
│  ┌──────────────────┐  ┌────────────────────────────┐   │
│  │ QGroundControl   │  │ Laptop with COLMAP/Open3D  │   │
│  │ Mission Planning │  │ Offline 3D Reconstruction   │   │
│  │ Telemetry Display│  │                             │   │
│  └────────┬─────────┘  └────────────────────────────┘   │
│           │ MAVLink (UDP 14550)                          │
└───────────┼─────────────────────────────────────────────┘
            │ WiFi / Radio
            │
┌───────────┼─────────────────────────────────────────────┐
│           │           DRONE                              │
│  ┌────────▼─────────┐                                    │
│  │ Flight Controller │ ◄── PX4 or ArduPilot firmware    │
│  │ (Pixhawk 6X)      │     Handles: motor control,      │
│  │                    │     stabilization, GPS nav,       │
│  │                    │     IMU fusion (EKF2/EKF3)       │
│  └────────┬──────────┘                                   │
│           │ MAVLink (UART 921600 baud)                   │
│           │ or micro-XRCE-DDS (for ROS 2)                │
│  ┌────────▼──────────┐                                   │
│  │ Companion Computer │ ◄── Jetson Orin / RPi 5         │
│  │                    │     Runs: Ubuntu + ROS 2          │
│  │  ┌──────────────┐ │                                   │
│  │  │ Camera Driver │ │ ◄── v4l2 / nvarguscamerasrc     │
│  │  └──────┬───────┘ │                                   │
│  │         │         │                                    │
│  │  ┌──────▼───────┐ │                                   │
│  │  │ OpenCV       │ │ ◄── Image processing, feature     │
│  │  │ Processing   │ │     detection, visualization      │
│  │  └──────┬───────┘ │                                   │
│  │         │         │                                    │
│  │  ┌──────▼───────┐ │                                   │
│  │  │ SLAM / VIO   │ │ ◄── ORB-SLAM3, OpenVINS          │
│  │  │              │ │     Outputs: camera pose, map     │
│  │  └──────┬───────┘ │                                   │
│  │         │         │                                    │
│  │  ┌──────▼───────┐ │                                   │
│  │  │ GStreamer     │ │ ◄── Video streaming to GCS       │
│  │  │ Video Stream │ │     H.264 via RTP/UDP             │
│  │  └──────────────┘ │                                   │
│  └───────────────────┘                                   │
│                                                          │
│  ┌───────────────────┐                                   │
│  │ Camera (USB/CSI)  │ ◄── RealSense D455, RPi Cam,     │
│  │                    │     action camera, etc.           │
│  └───────────────────┘                                   │
└──────────────────────────────────────────────────────────┘
```

## 17.2 Software Components

| Software | Role | Layer |
|:---|:---|:---|
| **PX4 / ArduPilot** | Autopilot firmware on flight controller | Flight control |
| **MAVLink** | Communication protocol between FC and companion | Protocol |
| **MAVSDK** | High-level API for MAVLink (Python/C++) | API |
| **ROS 2 (Humble/Jazzy)** | Robot middleware — connects everything with pub/sub topics | Middleware |
| **OpenCV** | Image processing, feature detection, optical flow | Computer vision |
| **Open3D** | Point cloud processing, mesh reconstruction | 3D processing |
| **GStreamer** | Video capture, encoding, streaming pipeline | Video |
| **FFmpeg** | Video transcoding, frame extraction | Video tools |

---

# SECTION 18 — CAMERA STREAMING

## 18.1 Protocol Comparison

| Protocol | Transport | Latency | Bandwidth | Reliability | Complexity | Best For |
|:---|:---|:---|:---|:---|:---|:---|
| **RTP/UDP** | UDP | **<20–50 ms** | Efficient | Lossy (no retransmit) | Low | FPV, low-latency local |
| **RTSP** | TCP+UDP | 150–500 ms | Moderate | Good | Moderate | Enterprise GCS, DJI |
| **WebRTC** | UDP (DTLS) | 50–150 ms | Adaptive | Good (NACK/PLI) | High | Browser viewing, 4G/5G |
| **TCP** | TCP | 500+ ms | Reliable | Guaranteed delivery | Low | File transfer, not streaming |

## 18.2 Recording Architectures

| Mode | How | Use Case |
|:---|:---|:---|
| **Record locally** | GStreamer `splitmuxsink` → SD card / NVMe | Primary recording for photogrammetry |
| **Stream to GCS** | RTP/UDP → GCS display | Live monitoring during flight |
| **Record + Stream** | GStreamer `tee` element splits pipeline | Both simultaneously |
| **Send selected frames** | OpenCV extracts frames → MQTT/UDP | Bandwidth-efficient for analysis |
| **Process onboard** | Camera → OpenCV → SLAM → result | Real-time autonomy |

---

# SECTION 19 — HACKATHON ARCHITECTURES

## Architecture 1 — Cheapest / Simplest

```
Hardware:     Any drone with camera (even DJI Mini) or handheld camera walk-around
Sensors:      RGB camera only (with GPS in EXIF if available)
Processing:   Personal laptop (with NVIDIA GPU preferred)
Software:     FFmpeg + COLMAP + Open3D (or just OpenDroneMap via Docker)

Data flow:
  1. Record video from drone / walk-around
  2. Copy video to laptop
  3. FFmpeg extracts frames
  4. Python script removes blurry frames
  5. COLMAP processes frames → sparse + dense point cloud
  6. Open3D creates mesh
  7. View in MeshLab or web viewer

Estimated complexity: LOW
Main risks: Not enough image overlap, blurry frames
Expected output: Dense point cloud + mesh (possibly textured)
Hackathon feasibility: ✅✅✅ HIGHEST
```

## Architecture 2 — Balanced

```
Hardware:     Custom drone + Raspberry Pi 5 + USB camera
Sensors:      RGB camera + GPS (from flight controller)
Processing:   Onboard frame recording + offline reconstruction on laptop
Software:     ROS 2 + OpenCV (onboard) → COLMAP + OpenMVS (laptop)

Data flow:
  1. RPi 5 captures and records video during flight
  2. GPS coordinates saved with timestamps
  3. After landing, transfer data to laptop
  4. COLMAP reconstructs with GPS priors
  5. OpenMVS creates dense textured mesh

Estimated complexity: MEDIUM
Main risks: Camera-GPS synchronization, USB camera limitations
Expected output: Georeferenced textured 3D model
Hackathon feasibility: ✅✅ GOOD
```

## Architecture 3 — Advanced

```
Hardware:     Custom drone + Jetson Orin NX + RealSense D455 + Pixhawk + GPS
Sensors:      Stereo RGB-D + IMU + GPS
Processing:   Onboard real-time SLAM + offline dense reconstruction
Software:     ROS 2 + ORB-SLAM3 (onboard) → COLMAP + OpenMVS (desktop)

Data flow:
  1. ORB-SLAM3 runs real-time on Jetson, providing live 3D map
  2. Simultaneously records raw video + IMU + GPS data
  3. Live sparse point cloud shown on ground station via WiFi
  4. After landing, dense reconstruction on desktop GPU
  5. Full textured 3D model generated

Estimated complexity: HIGH
Main risks: Integration complexity, compute power, cooling
Expected output: Real-time sparse map + offline dense textured model
Hackathon feasibility: ⚠️ CHALLENGING but very impressive if working
```

---

# SECTION 20 — RECOMMENDED ALGORITHM STACK

| Component | Recommendation | Alternative | Reason |
|:---|:---|:---|:---|
| **Camera** | Wide-angle 1080p+ with EXIF GPS | RealSense D455 for depth | Standard consumer camera works fine for photogrammetry |
| **Sensors** | Camera + GPS (from FC) | + IMU for VIO | GPS gives georeferencing; IMU gives scale |
| **Frame selection** | Uniform 1 FPS + blur filter (Laplacian variance) | Motion-based selection | Simple, effective, easy to implement |
| **Feature detector** | **SIFT** (offline) / **ORB** (real-time) | AKAZE | SIFT for quality, ORB for speed |
| **Feature matching** | **FLANN** + Lowe's ratio test (0.75) | BFMatcher for small sets | FLANN scales well with many features |
| **Pose estimation** | **Essential matrix + RANSAC + PnP** | Fundamental matrix | Standard, robust, well-supported in OpenCV |
| **VO / SLAM** | **COLMAP** (offline) / **ORB-SLAM3** (real-time) | OpenVINS for lightweight VIO | COLMAP is the gold standard for offline |
| **SfM** | **COLMAP incremental SfM** | OpenMVG global SfM | COLMAP is more robust for unordered images |
| **MVS** | **COLMAP PatchMatch** or **OpenMVS** | Meshroom/AliceVision | COLMAP + OpenMVS is the strongest open-source combination |
| **Point cloud** | **Open3D** | CloudCompare (GUI), PCL | Open3D has the best Python API |
| **Mesh** | **Poisson (Open3D)** or **OpenMVS ReconstructMesh** | Ball Pivoting | Poisson gives clean watertight meshes |
| **Texture** | **OpenMVS TextureMesh** | Meshroom Texturing node | OpenMVS produces high-quality texture atlases |
| **Video codec** | **H.264** (recording) | H.265 for 4K | Universal hardware support |
| **Video pipeline** | **FFmpeg** (extraction) + **GStreamer** (streaming) | Python OpenCV VideoCapture | FFmpeg is the fastest for batch extraction |
| **Hardware (onboard)** | **Jetson Orin Nano 8GB** | RPi 5 (cheaper), Orin NX (more powerful) | Best balance of CUDA + power + weight |
| **Hardware (offline)** | **Laptop with RTX 3060+** | Desktop GPU | Portable for hackathon demos |
| **Programming language** | **Python** | C++ for performance-critical | Python for rapid prototyping; COLMAP/OpenMVS are C++ but called via CLI |
| **Software stack** | Python + OpenCV + FFmpeg + COLMAP (CLI) + Open3D + OpenMVS (CLI) | Docker + OpenDroneMap | Maximum control and understanding |

---

# SECTION 21 — IMPLEMENTATION ROADMAP

## Step 1 — Capture Video

- **What**: Record video from drone camera or handheld walk-around
- **Requirements**: 1080p+, steady flight, 75%+ overlap between frames, avoid featureless areas (sky, water)
- **Algorithm**: N/A (hardware)
- **Input**: Drone flight path
- **Output**: `drone_flight.mp4`
- **Expected problems**: Motion blur, insufficient overlap, overexposure
- **How to test**: Play back video; check it's smooth and covers the target area
- **Success**: Stable video covering all sides of the target

## Step 2 — Extract Frames

- **What**: Convert video to individual images
- **Algorithm**: Uniform temporal sampling (1 frame per second) + I-frame preference
- **Library**: FFmpeg
- **Input**: `drone_flight.mp4`
- **Output**: `frames/frame_00001.jpg` ... `frames/frame_00300.jpg`
- **Command**: `ffmpeg -i drone_flight.mp4 -vf "fps=1" -q:v 2 frames/frame_%05d.jpg`
- **Expected problems**: Too many frames (slow processing), too few (gaps)
- **How to test**: Visually check adjacent frames have ~70–80% overlap
- **Success**: 100–500 high-quality frames with good overlap

## Step 3 — Remove Blurry Frames

- **What**: Filter out motion-blurred or out-of-focus frames
- **Algorithm**: Laplacian variance thresholding
- **Library**: OpenCV (`cv2.Laplacian`)
- **Input**: Extracted frames directory
- **Output**: Filtered frames directory (only sharp frames)
- **Expected problems**: Threshold too aggressive (removes good frames) or too lenient
- **How to test**: Visually inspect rejected and accepted frames
- **Success**: All remaining frames are sharp

## Step 4 — Camera Calibration

- **What**: Determine camera intrinsic parameters
- **Algorithm**: Chessboard calibration or COLMAP self-calibration
- **Library**: OpenCV `calibrateCamera()` or COLMAP auto-detection
- **Input**: 15–30 chessboard photos (or let COLMAP estimate during SfM)
- **Output**: Camera matrix $K$ and distortion coefficients
- **Expected problems**: Poor calibration if chessboard photos are insufficient
- **How to test**: Reprojection error < 0.5 pixels
- **Success**: Known focal length, principal point, and distortion

## Step 5 — Feature Detection

- **What**: Find distinctive keypoints in each frame
- **Algorithm**: SIFT (via COLMAP)
- **Library**: COLMAP `feature_extractor`
- **Input**: Quality-filtered frames
- **Output**: Keypoints + descriptors per image (stored in COLMAP database)
- **Command**: `colmap feature_extractor --database_path db.db --image_path frames/`
- **Expected problems**: Low-texture areas produce few features
- **How to test**: Check feature count per image (should be 1000–10000)
- **Success**: Dense feature detection across all frames

## Step 6 — Feature Matching

- **What**: Find corresponding features between image pairs
- **Algorithm**: Sequential matching (for video frames) or exhaustive matching
- **Library**: COLMAP `sequential_matcher` or `exhaustive_matcher`
- **Input**: COLMAP database with features
- **Output**: Verified feature matches between image pairs
- **Command**: `colmap sequential_matcher --database_path db.db` (or `exhaustive_matcher` for better quality)
- **Expected problems**: Repeated textures cause false matches, low-texture areas have few matches
- **How to test**: Match count per pair should be >50 for adjacent frames
- **Success**: Robust matches across overlapping image pairs

## Step 7 — Camera Pose Estimation (SfM)

- **What**: Compute where the camera was for each image + create sparse 3D points
- **Algorithm**: Incremental SfM with Bundle Adjustment
- **Library**: COLMAP `mapper`
- **Input**: Matched features database + images
- **Output**: Camera poses + sparse point cloud
- **Command**: `colmap mapper --database_path db.db --image_path frames/ --output_path sparse/`
- **Expected problems**: Some images fail to register (insufficient matches), initialization failure
- **How to test**: Check that most images were registered. View sparse model in COLMAP GUI.
- **Success**: >90% of images registered, sparse point cloud shows correct scene shape

## Step 8 — Dense Reconstruction

- **What**: Compute depth for every pixel → dense point cloud
- **Algorithm**: PatchMatch Stereo
- **Library**: COLMAP `patch_match_stereo` + `stereo_fusion` (**REQUIRES NVIDIA GPU**)
- **Input**: Sparse reconstruction + original images
- **Output**: Dense point cloud (millions of points)
- **Commands**:
  ```bash
  colmap image_undistorter --image_path frames/ --input_path sparse/0 --output_path dense/
  colmap patch_match_stereo --workspace_path dense/
  colmap stereo_fusion --workspace_path dense/ --output_path dense/fused.ply
  ```
- **Expected problems**: GPU out of memory (reduce `--PatchMatchStereo.max_image_size`), long processing time
- **How to test**: Open `fused.ply` in MeshLab or CloudCompare
- **Success**: Dense, detailed point cloud of the scene

## Step 9 — Point Cloud Cleaning

- **What**: Remove outliers and noise from dense point cloud
- **Algorithm**: Statistical outlier removal + voxel downsampling
- **Library**: Open3D
- **Input**: `dense/fused.ply`
- **Output**: `cleaned_cloud.ply`
- **Expected problems**: Removing too many points, or not enough
- **How to test**: Visual inspection in Open3D viewer
- **Success**: Clean point cloud without floating noise points

## Step 10 — Mesh Generation

- **What**: Create a surface mesh from the point cloud
- **Algorithm**: Poisson Surface Reconstruction
- **Library**: Open3D
- **Input**: Cleaned point cloud with normals
- **Output**: `mesh.ply`
- **Expected problems**: Holes in areas with missing data, spurious surfaces
- **How to test**: View mesh in MeshLab, check surface continuity
- **Success**: Watertight mesh representing the scene

## Step 11 — Texture Mapping

- **What**: Project original photos onto mesh surface
- **Algorithm**: UV unwrapping + optimal view selection + texture atlas
- **Library**: OpenMVS `TextureMesh`
- **Input**: Mesh + camera poses + original images
- **Output**: `textured_model.obj` + `texture_atlas.png`
- **Expected problems**: Color seams between views, blurry textures from distant views
- **How to test**: View textured model in MeshLab
- **Success**: Photorealistic textured 3D model

## Step 12 — Export and Visualize

- **What**: Export final 3D model in standard format
- **Format**: OBJ (with MTL + texture), PLY, or glTF
- **Visualization**: MeshLab, Blender, three.js web viewer, Sketchfab
- **Input**: Textured mesh files
- **Output**: Viewable 3D model
- **Success**: Model can be rotated, zoomed, and inspected. Shows the reconstructed environment clearly.

---

# SECTION 22 — OPEN-SOURCE PROJECTS

| Project | What It Does | Language | License | GitHub URL | Active? | Hackathon Useful? |
|:---|:---|:---|:---|:---|:---:|:---:|
| **COLMAP** | SfM + MVS pipeline | C++ | BSD-3 | https://github.com/colmap/colmap | ✅ | ✅✅✅ |
| **OpenDroneMap** | Full drone mapping suite | Python/C++ | AGPLv3 | https://github.com/OpenDroneMap/ODM | ✅ | ✅✅✅ |
| **WebODM** | Web GUI for ODM | JS/Python | AGPLv3 | https://github.com/OpenDroneMap/WebODM | ✅ | ✅✅ |
| **Meshroom** | Visual photogrammetry pipeline | Python/C++ | MPLv2 | https://github.com/alicevision/Meshroom | ✅ | ✅✅ |
| **Open3D** | 3D data processing library | C++/Python | MIT | https://github.com/isl-org/Open3D | ✅ | ✅✅✅ |
| **OpenMVS** | Dense reconstruction + texturing | C++ | AGPLv3 | https://github.com/cdcseacave/openMVS | ✅ | ✅✅ |
| **OpenMVG** | SfM library | C++ | MPLv2 | https://github.com/openMVG/openMVG | ✅ | ✅ |
| **ORB-SLAM3** | Visual(-Inertial) SLAM | C++ | GPLv3 | https://github.com/UZ-SLAMLab/ORB_SLAM3 | ⚠️ Community | ✅✅ |
| **OpenVINS** | Visual-Inertial Odometry | C++ | GPLv3 | https://github.com/rpng/open_vins | ✅ | ✅✅ |
| **RTAB-Map** | Multi-sensor SLAM | C++ | BSD-3 | https://github.com/introlab/rtabmap | ✅ | ✅ |
| **VINS-Fusion** | Visual-Inertial SLAM + GPS | C++ | GPLv3 | https://github.com/HKUST-Aerial-Robotics/VINS-Fusion | ⚠️ | ✅ |
| **FAST-LIO2** | LiDAR-Inertial Odometry | C++ | GPLv3 | https://github.com/hku-mars/FAST_LIO | ✅ | ⚠️ Needs LiDAR |
| **PyCOLMAP** | Python bindings for COLMAP | Python/C++ | BSD-3 | https://github.com/colmap/pycolmap | ✅ | ✅✅ |
| **PyODM** | Python SDK for ODM | Python | AGPLv3 | https://github.com/OpenDroneMap/PyODM | ✅ | ✅ |
| **PX4** | Drone autopilot firmware | C++ | BSD-3 | https://github.com/PX4/PX4-Autopilot | ✅ | ✅ |
| **ArduPilot** | Drone autopilot firmware | C++ | GPLv3 | https://github.com/ArduPilot/ardupilot | ✅ | ✅ |
| **MAVSDK** | MAVLink SDK | C++/Python | BSD-3 | https://github.com/mavlink/MAVSDK | ✅ | ✅ |

---

# SECTION 23 — KEY RESEARCH PAPERS

| Paper | Authors | Year | Main Contribution | Why It Matters |
|:---|:---|:---|:---|:---|
| **ORB-SLAM3** | Campos et al. | 2021 | Multi-map visual(-inertial) SLAM with Atlas | Most complete open-source SLAM system |
| **ORB-SLAM2** | Mur-Artal & Tardós | 2017 | Stereo and RGB-D SLAM | Foundation for ORB-SLAM3 |
| **ORB-SLAM** | Mur-Artal et al. | 2015 | Monocular SLAM with ORB features | Pioneered real-time feature-based SLAM |
| **VINS-Mono** | Qin et al. | 2018 | Tightly-coupled monocular VIO | Foundation for VINS-Fusion |
| **MSCKF** | Mourikis & Roumeliotis | 2007 | Multi-State Constraint Kalman Filter | Efficient VIO foundation (used by OpenVINS) |
| **Structure from Motion Revisited** | Schönberger & Frahm | 2016 | COLMAP's incremental SfM pipeline | Gold-standard SfM implementation paper |
| **Pixelwise View Selection for MVS** | Schönberger et al. | 2016 | COLMAP's PatchMatch stereo MVS | State-of-art dense reconstruction |
| **ORB: An Efficient Alternative to SIFT** | Rublee et al. | 2011 | ORB feature detector/descriptor | Fast binary features for real-time CV |
| **Distinctive Image Features from Scale-Invariant Keypoints** | Lowe | 2004 | SIFT algorithm | The foundational feature detection paper |
| **Random Sample Consensus** | Fischler & Bolles | 1981 | RANSAC algorithm | Robust estimation, used everywhere |
| **FAST Corner Detection** | Rosten & Drummond | 2006 | FAST keypoint detector | Fastest corner detector available |
| **Poisson Surface Reconstruction** | Kazhdan et al. | 2006 | Implicit surface from oriented points | Standard meshing algorithm |
| **FAST-LIO2** | Xu et al. | 2022 | Direct LiDAR-inertial odometry with ikd-Tree | Leading LiDAR SLAM for drones |
| **LSD-SLAM** | Engel et al. | 2014 | Large-Scale Direct Monocular SLAM | Direct (featureless) approach to SLAM |
| **RAFT** | Teed & Deng | 2020 | Recurrent All-Pairs Field Transforms for Optical Flow | State-of-art deep optical flow |

---

# SECTION 24 — COMMON FAILURE CASES

| Problem | Cause | Detection | Solution |
|:---|:---|:---|:---|
| **Video too blurry** | Slow shutter, fast motion, poor focus | Laplacian variance < 100 | Faster shutter (≥1/500s), auto-focus, ND filter |
| **Drone moves too fast** | Excessive speed → large displacement between frames | Feature matching fails, few inliers | Fly slower, increase frame rate, reduce altitude |
| **Insufficient overlap** | Too few images, too much spacing | COLMAP registers <50% of images | Increase overlap to 80%+, slower speed, more frames |
| **Low-texture scene** | Water, sand, snow, blank walls | <200 features per image | Add GCPs, use depth sensor, choose textured areas |
| **Repetitive patterns** | Windows, tiles, crops | False matches, wrong registrations | Geometric verification, sequential matching, RANSAC |
| **Lighting changes** | Clouds, auto-exposure, shadows | Inconsistent brightness across frames | Lock exposure, use RAW, histogram equalization |
| **Auto-exposure changes** | Camera brightness adaptation | Feature descriptors change | Lock exposure settings before flight |
| **Wrong calibration** | Bad camera parameters | High reprojection error (>1 pixel) | Re-calibrate, or let COLMAP self-calibrate |
| **GPS inaccurate** | Standard GPS drift | Model position offset | Use RTK GPS or GCPs for survey accuracy |
| **IMU noise** | Vibration, temperature drift | VIO drift, jittery trajectory | Vibration damping, warm-up IMU, use factory calibration |
| **Rolling shutter** | Sequential row readout + fast motion | Image skew, wobble | Global shutter camera, slower flight, gimbal |
| **Too few frames** | Aggressive extraction settings | Gaps in reconstruction | Lower blur threshold, increase frame rate |
| **Too many frames** | Every frame extracted | Excessive processing time | Sample every Nth frame, use blur + motion filtering |
| **Feature matching fails** | Large viewpoint/illumination change | Zero or few matches between pairs | Increase overlap, use vocabulary-tree matching |
| **SLAM loses tracking** | Fast motion, occlusion, featureless | System resets or freezes | Reduce speed, add features to environment |
| **Holes in reconstruction** | Missing data, occlusion, low coverage | Visual inspection | More images from different angles, fly lower |
| **Outlier points** | False matches, reflections | Points far from main cloud | Statistical outlier removal (Open3D) |
| **Noisy mesh** | Noisy point cloud input | Rough surface, jagged mesh | Increase Poisson depth, smooth mesh, clean cloud first |
| **Misaligned textures** | Inaccurate camera poses, seam issues | Color discontinuities on mesh | Better SfM, seam leveling in texturing |
| **Incorrect scale** | Monocular reconstruction | Model proportions correct but size wrong | Use GPS/IMU for metric scale, or measure a known object |
| **Too slow processing** | High image count, high resolution | Processing takes hours | Reduce image resolution, use GPU, downsample |

---

# SECTION 25 — PERFORMANCE OPTIMIZATION

| Optimization | Impact | Effort | Recommendation |
|:---|:---|:---|:---|
| **GPU acceleration (CUDA)** | 10–50× faster for MVS, feature extraction | Low (just install CUDA + use COLMAP GPU) | ✅ **Must have** |
| **Image resizing** | 4× fewer pixels = ~4× faster | Trivial | ✅ Resize to max 2000px for draft, full for final |
| **Reduce feature count** | Fewer features = faster matching + BA | Low (COLMAP option) | ✅ Set SIFT max features to 5000 for draft |
| **Sequential matching** | $O(n)$ vs $O(n^2)$ for exhaustive | Low (COLMAP option) | ✅ Use for video frames (sequential order known) |
| **Keyframe selection** | Fewer frames = proportionally faster | Medium | ✅ Critical — don't process every frame |
| **Multi-threading** | Utilize all CPU cores | Usually automatic | ✅ COLMAP, OpenMVS use multi-threading by default |
| **Batch processing** | Process in chunks | Medium | ⚠️ Useful for very large datasets |
| **Hardware video decoding** | Faster frame extraction | Low (FFmpeg `-hwaccel cuda`) | ✅ Use hardware decode for 4K video |
| **Voxel downsampling** | Reduce point cloud size before meshing | Trivial (Open3D) | ✅ Always do this |
| **Lower Poisson depth** | Faster but coarser mesh | Trivial | ✅ Use depth=8 for draft, 10–12 for final |

**Biggest wins for hackathon**: GPU for COLMAP, sequential matching, keyframe selection, image resizing for drafts.

---

# SECTION 26 — ACCURACY METRICS

| Metric | What It Measures | Target Value | How to Compute |
|:---|:---|:---|:---|
| **Reprojection error** | How well 3D points project back to 2D | <1 pixel (good), <0.5 (excellent) | COLMAP reports this in BA summary |
| **Absolute Trajectory Error (ATE)** | Global position accuracy of camera trajectory | Depends on GPS accuracy | Compare SLAM trajectory to GPS ground truth |
| **Relative Pose Error (RPE)** | Local accuracy of consecutive poses | <1% of distance traveled | Compare relative transforms to ground truth |
| **Registration rate** | Percentage of images successfully registered by SfM | >90% | COLMAP mapper log |
| **Point cloud density** | Points per square meter | >100 pts/m² for useful model | Count points / known area |
| **Chamfer distance** | Difference between reconstructed and reference geometry | Lower = better | Open3D `compute_point_cloud_distance()` |
| **Completeness** | Percentage of ground truth covered by reconstruction | >80% | Compare to known reference |

**For hackathon demo**: Focus on **reprojection error** (shown by COLMAP) and **registration rate**. Visual quality speaks for itself.

---

# SECTION 27 — HACKATHON MVP

## MUST HAVE (Core Demo)
1. ✅ Drone/camera video of a target area (can be pre-recorded)
2. ✅ Frame extraction script (FFmpeg + Python blur filter)
3. ✅ COLMAP sparse reconstruction (camera poses + sparse cloud)
4. ✅ COLMAP dense reconstruction (dense point cloud) — requires GPU
5. ✅ Point cloud visualization (Open3D or MeshLab)
6. ✅ Basic mesh from point cloud (Open3D Poisson)

## SHOULD HAVE (Better Demo)
7. ⬜ Texture mapping (OpenMVS TextureMesh)
8. ⬜ Web-based 3D viewer (three.js or Sketchfab upload)
9. ⬜ Side-by-side comparison: original video vs 3D model
10. ⬜ Automated end-to-end script (Python pipeline)

## NICE TO HAVE (Impressive Add-ons)
11. ⬜ Real-time SLAM demonstration (ORB-SLAM3 on live camera)
12. ⬜ Georeferenced model with GPS coordinates
13. ⬜ 3D model measurement tool (distances, areas)
14. ⬜ Multiple flight reconstruction comparison
15. ⬜ AR/VR visualization of the model

---

# SECTION 28 — DEMO PLAN

## Compelling Hackathon Demonstration Flow

```
┌──────────────────────────────────────────────────────┐
│  SLIDE 1: THE PROBLEM                                │
│  "How do you create a 3D model from a drone?"        │
│  Show: Drone flying over area (video clip)           │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 2: RAW INPUT                                  │
│  Show: Grid of extracted frames from the video       │
│  "We extracted 200 frames from 5 minutes of video"   │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 3: FEATURE MATCHING                           │
│  Show: Two images with matched features drawn        │
│  "The algorithm found 500 matching points"           │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 4: CAMERA TRAJECTORY                          │
│  Show: 3D visualization of camera path               │
│  "We computed where the camera was for each photo"   │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 5: SPARSE → DENSE                             │
│  Show: Side-by-side sparse cloud vs dense cloud      │
│  "From 10,000 points to 2 million points"            │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 6: FINAL 3D MODEL                             │
│  Show: Interactive 3D model (textured mesh)          │
│  Rotate it live on screen!                           │
│  Compare with original video footage                 │
└────────────────────┬─────────────────────────────────┘
                     ▼
┌──────────────────────────────────────────────────────┐
│  SLIDE 7: APPLICATIONS                               │
│  Construction monitoring, disaster response,         │
│  agriculture, real estate, urban planning             │
└──────────────────────────────────────────────────────┘
```

### Visualization Tips
- Use **MeshLab** or **Open3D** for live 3D model rotation during demo
- Upload model to **Sketchfab** for shareable web link judges can explore
- Show **before/after**: original drone video playing alongside the 3D model
- Color the camera trajectory to show drone flight path in 3D space
- If time permits: overlay the 3D model on a map using GPS coordinates

---

# SECTION 29 — FINAL DECISION MATRIX

| Problem | Option A | Option B | Option C | **Best Choice** | Reason |
|:---|:---|:---|:---|:---|:---|
| **Feature detection** | SIFT | ORB | AKAZE | **SIFT** (offline) / **ORB** (real-time) | SIFT is most robust; ORB is fastest |
| **Feature matching** | BFMatcher | FLANN | Sequential | **FLANN + Lowe's 0.75** | Best speed-accuracy balance |
| **Optical flow** | Lucas-Kanade | Farnebäck | RAFT | **Pyramidal LK** | Real-time on CPU, proven |
| **Visual odometry** | Mono VO | Stereo VO | VIO | **VIO (OpenVINS)** | IMU solves scale + handles fast motion |
| **SLAM** | ORB-SLAM3 | OpenVINS | RTAB-Map | **COLMAP** (offline) / **ORB-SLAM3** (live) | COLMAP for quality; ORB-SLAM3 for real-time |
| **SfM** | COLMAP Inc. | OpenMVG Global | Meshroom | **COLMAP Incremental** | Most robust, best documented |
| **MVS** | COLMAP PMS | OpenMVS | Meshroom | **COLMAP** or **OpenMVS** | COLMAP integrated; OpenMVS better texturing |
| **Point cloud** | Open3D | PCL | CloudCompare | **Open3D** | Best Python API, MIT license |
| **Mesh** | Poisson | Ball Pivoting | Delaunay | **Poisson (Open3D)** | Smooth, watertight, handles noise |
| **Texture mapping** | OpenMVS | Meshroom | Manual | **OpenMVS TextureMesh** | High-quality atlas with seam leveling |
| **Video codec** | H.264 | H.265 | MJPEG | **H.264** | Universal hardware support |
| **Video streaming** | RTP/UDP | RTSP | WebRTC | **RTP/UDP** | Lowest latency, simplest setup |
| **Frame selection** | Every Nth | Blur filter | Motion-based | **Nth + blur filter** | Simple and effective |
| **Stabilization** | Gimbal | EIS | Software post | **Gimbal** (or none) | Never use EIS for photogrammetry |
| **Sensor fusion** | EKF | UKF | Factor graph | **EKF** | PX4/ArduPilot use EKF. Proven for drones |
| **Hardware (onboard)** | RPi 5 | Jetson Orin Nano | Jetson Orin NX | **Jetson Orin Nano 8GB** | Best CUDA + power balance |
| **Hardware (offline)** | CPU laptop | GPU laptop | Desktop | **Laptop with RTX 3060+** | Portable + powerful enough |
| **Software framework** | Raw Python | ROS 2 | Docker ODM | **Python scripts + COLMAP CLI** | Simplest to get working fast |

---

# SECTION 30 — FINAL RECOMMENDATION

## OUR RECOMMENDED SYSTEM

| Component | Recommendation |
|:---|:---|
| **Hardware** | Any drone that can carry a camera (DJI, custom, or just handheld walk) |
| **Camera** | Any 1080p+ camera with known or fixed focal length. DJI camera, GoPro, or smartphone |
| **Sensors** | Camera (essential), GPS via EXIF (recommended), IMU (nice-to-have) |
| **Flight controller** | PX4 or ArduPilot on Pixhawk (if custom drone) |
| **Companion computer** | Not needed for offline pipeline. Jetson Orin Nano for onboard processing |
| **Video** | Record H.264 1080p or 4K to SD card |
| **Frame extraction** | FFmpeg: 1 frame per second, or every 30th frame |
| **Feature detection** | SIFT (via COLMAP) |
| **Feature matching** | COLMAP sequential_matcher (for video) or exhaustive_matcher |
| **Visual odometry / SLAM** | COLMAP mapper (offline SfM that includes VO) |
| **SfM** | COLMAP incremental SfM |
| **MVS** | COLMAP PatchMatch stereo + stereo fusion |
| **Point cloud** | Open3D for cleaning + visualization |
| **Mesh** | Open3D Poisson or OpenMVS ReconstructMesh |
| **Texture** | OpenMVS TextureMesh |
| **3D output** | OBJ + MTL + texture PNG, viewable in MeshLab/Blender/Sketchfab |
| **Software** | Python 3.10+, OpenCV, FFmpeg, COLMAP, Open3D, OpenMVS |
| **Programming language** | Python (orchestration) + C++ tools called via subprocess/CLI |

---

# SECTION 31 — ALTERNATIVE SYSTEMS

| Category | Solution | Details |
|:---|:---|:---|
| **Cheapest** | Smartphone video + COLMAP on free Google Colab GPU | Zero hardware cost. Walk around with phone, upload to Colab |
| **Easiest** | Photos + RealityCapture (free) | Drag photos in, click process, get textured model. Now free for individuals |
| **Most accurate** | RTK drone + GCPs + Agisoft Metashape Pro | Survey-grade accuracy, costs $549 (educational) |
| **Fastest processing** | Photos + RealityCapture | 3–8 minutes for 100 photos (vs 30+ min for others) |
| **Best open-source** | COLMAP + OpenMVS + Open3D | Full pipeline, zero cost, well-documented |
| **Best real-time** | Jetson Orin NX + ORB-SLAM3 | Real-time sparse SLAM at 60 FPS onboard |
| **Best offline** | COLMAP full pipeline on laptop with RTX GPU | Highest quality open-source dense reconstruction |
| **Best hackathon** | **OpenDroneMap via Docker** or **COLMAP + Open3D** | ODM: one command. COLMAP: more control and learning |

---

# SECTION 32 — LEARNING ROADMAP

## Level 1 — Fundamentals (Day 1)
- **Concepts**: Pixel coordinates, color spaces (RGB, grayscale), image as matrix
- **Libraries**: OpenCV basics (`imread`, `imshow`, `cvtColor`, `resize`)
- **Exercise**: Load an image, convert to grayscale, display it
- **Deep understanding**: How images are stored as numpy arrays
- **Skip for hackathon**: Color theory, advanced image processing

## Level 2 — OpenCV (Day 1–2)
- **Concepts**: Filtering, edge detection, thresholding, morphology
- **Libraries**: OpenCV (`GaussianBlur`, `Canny`, `Laplacian`)
- **Exercise**: Apply blur detection to a set of drone frames
- **Deep understanding**: What convolution means, what a kernel does
- **Skip for hackathon**: Advanced filters, frequency domain

## Level 3 — Camera Geometry (Day 2)
- **Concepts**: Pinhole camera model, intrinsic/extrinsic parameters, projection
- **Libraries**: OpenCV camera calibration functions
- **Exercise**: Calibrate a camera using a chessboard pattern
- **Deep understanding**: What $K$ matrix means, what distortion coefficients do
- **Skip for hackathon**: Detailed derivations, multi-camera geometry proofs

## Level 4 — Feature Detection & Matching (Day 2–3)
- **Concepts**: Keypoints, descriptors, matching, RANSAC
- **Libraries**: OpenCV SIFT, ORB, BFMatcher, FLANN
- **Exercise**: Detect ORB features in two overlapping drone images, match them, draw matches
- **Deep understanding**: Lowe's ratio test, why RANSAC is needed
- **Skip for hackathon**: Implementing detectors from scratch

## Level 5 — Visual Odometry (Day 3)
- **Concepts**: Essential matrix, pose recovery, triangulation, PnP
- **Libraries**: OpenCV `findEssentialMat`, `recoverPose`, `triangulatePoints`
- **Exercise**: Estimate camera motion between two frames
- **Deep understanding**: What the Essential matrix encodes, scale ambiguity
- **Skip for hackathon**: Implementing BA from scratch

## Level 6 — SLAM (Day 3–4)
- **Concepts**: Loop closure, keyframes, map management, VIO
- **Libraries**: ORB-SLAM3, OpenVINS (read about, don't necessarily implement)
- **Exercise**: Run ORB-SLAM3 on a test dataset (e.g., EuRoC or TUM)
- **Deep understanding**: Why loop closure prevents drift, how IMU helps
- **Skip for hackathon**: Writing your own SLAM system

## Level 7 — Photogrammetry (Day 4–5)
- **Concepts**: Structure from Motion, Bundle Adjustment, incremental vs global SfM
- **Libraries**: COLMAP
- **Exercise**: Run COLMAP on 50 drone images → get sparse reconstruction
- **Deep understanding**: What Bundle Adjustment optimizes, why it's important
- **Skip for hackathon**: Implementing SfM from scratch

## Level 8 — Point Clouds (Day 5)
- **Concepts**: Point cloud formats (PLY, PCD), filtering, normals, registration
- **Libraries**: Open3D
- **Exercise**: Load COLMAP dense cloud in Open3D, clean it, visualize it
- **Deep understanding**: Why outlier removal matters, what normals are
- **Skip for hackathon**: Advanced registration (ICP), very large point clouds

## Level 9 — 3D Reconstruction (Day 5–6)
- **Concepts**: MVS, depth maps, meshing (Poisson, Delaunay), texture mapping
- **Libraries**: COLMAP (MVS), Open3D (meshing), OpenMVS (texturing)
- **Exercise**: Full pipeline: video → frames → COLMAP → Open3D mesh → textured model
- **Deep understanding**: How PatchMatch works conceptually, Poisson reconstruction
- **Skip for hackathon**: Implementing MVS from scratch

## Level 10 — Drone Integration (Day 6–7)
- **Concepts**: MAVLink, ROS 2, companion computer, flight planning
- **Libraries**: MAVSDK (Python), ROS 2, GStreamer
- **Exercise**: Connect to a flight controller simulator (SITL), read telemetry
- **Deep understanding**: How autopilot fuses sensors, how to send commands
- **Skip for hackathon**: Writing custom autopilot code, advanced ROS 2

---

# SECTION 33 — QUICK REFERENCE CHEAT SHEET

| Algorithm | Purpose | Input | Output | Cost | Best Use |
|:---|:---|:---|:---|:---|:---|
| **SIFT** | Feature detection + description | Grayscale image | Keypoints + 128-d float descriptors | High | Offline SfM |
| **ORB** | Fast feature detection + description | Grayscale image | Keypoints + 256-bit binary descriptors | Low | Real-time SLAM |
| **FAST** | Corner detection | Grayscale image | Corner locations | Very Low | Part of ORB |
| **AKAZE** | Feature detection + description | Grayscale image | Keypoints + binary descriptors | Medium | Quality matching |
| **Lucas-Kanade** | Sparse optical flow | Two grayscale frames + initial points | Tracked point positions | Low | Visual odometry |
| **Farnebäck** | Dense optical flow | Two grayscale frames | Per-pixel motion vectors | High | Motion analysis |
| **RANSAC** | Robust model fitting | Point correspondences | Model + inliers | Medium | Outlier rejection |
| **Essential Matrix** | Relative camera pose | Matched calibrated points | Rotation + Translation | Low | Pose estimation |
| **PnP** | Camera pose from 3D-2D | 3D points + 2D projections + K | Camera pose [R|t] | Low | Subsequent frame pose |
| **Bundle Adjustment** | Joint optimization of poses + 3D points | All observations | Refined poses + 3D points | Very High | SfM refinement |
| **PatchMatch Stereo** | Dense depth estimation | Images + camera poses | Depth maps | High (GPU) | MVS dense reconstruction |
| **Poisson Recon** | Surface mesh from points | Point cloud + normals | Watertight mesh | Medium | Mesh generation |
| **EKF** | Sensor fusion | Sensor measurements + model | Fused state estimate | Low | IMU/GPS/Camera fusion |
| **Incremental SfM** | 3D structure from photos | Unordered photos | Camera poses + sparse cloud | High | Photogrammetry |

---

# SECTION 34 — TERMINOLOGY GLOSSARY

| Term | Definition |
|:---|:---|
| **SLAM** | Simultaneous Localization and Mapping — estimating position while building a map of the environment |
| **SfM** | Structure from Motion — recovering 3D structure and camera poses from 2D images |
| **MVS** | Multi-View Stereo — computing dense depth maps from multiple calibrated images |
| **VO** | Visual Odometry — estimating camera motion from sequential images |
| **VIO** | Visual-Inertial Odometry — combining camera and IMU for robust motion estimation |
| **IMU** | Inertial Measurement Unit — accelerometer + gyroscope (sometimes + magnetometer) |
| **RTK** | Real-Time Kinematic — GPS correction technique achieving centimeter accuracy |
| **GPS** | Global Positioning System — satellite-based position (latitude, longitude, altitude) |
| **PnP** | Perspective-n-Point — estimating camera pose from known 3D-2D correspondences |
| **RANSAC** | Random Sample Consensus — algorithm for robust estimation ignoring outliers |
| **Bundle Adjustment** | Nonlinear optimization jointly refining camera poses and 3D point positions |
| **Triangulation** | Computing 3D point position from two or more 2D observations with known camera poses |
| **Homography** | 3×3 transformation matrix mapping points between two images of a plane |
| **Fundamental Matrix** | 3×3 matrix encoding epipolar geometry between two uncalibrated cameras |
| **Essential Matrix** | Like Fundamental but for calibrated cameras — encodes relative rotation and translation |
| **Point Cloud** | Collection of 3D points (x, y, z) often with color (r, g, b) |
| **Mesh** | Surface representation made of triangles connecting 3D vertices |
| **Texture Mapping** | Projecting color images onto a 3D mesh surface |
| **Keyframe** | A selected representative frame used for tracking and mapping (not every frame) |
| **Optical Flow** | Apparent motion of pixels between consecutive video frames |
| **Feature Descriptor** | Numerical summary of the image patch around a keypoint, used for matching |
| **Camera Intrinsics** | Internal camera parameters: focal length, principal point, distortion coefficients |
| **Camera Extrinsics** | Camera position and orientation in world coordinates (rotation + translation) |
| **Reprojection Error** | Distance between observed 2D point and projected 3D point — measures reconstruction accuracy |
| **Loop Closure** | Recognizing a previously visited location to correct accumulated drift |
| **Pose Graph** | Graph where nodes are camera poses and edges are relative transformations |
| **Depth Map** | Image where each pixel value represents distance from camera to scene |
| **Disparity** | Pixel difference between corresponding points in left/right stereo images (inversely proportional to depth) |
| **Photogrammetry** | Science of making measurements from photographs — used to create 3D models from 2D images |
| **Epipolar Geometry** | Geometric relationship between two camera views of the same scene |
| **TSDF** | Truncated Signed Distance Function — volumetric representation for 3D surface reconstruction |
| **Voxel** | A 3D pixel — a small cube in 3D space used for volumetric representations |
| **Orthomosaic** | A geometrically corrected aerial photo map, assembled from multiple overlapping images |
| **DEM/DSM/DTM** | Digital Elevation/Surface/Terrain Model — 2.5D height map of the terrain |
| **GCP** | Ground Control Point — a precisely surveyed physical marker for georeferencing |
| **DOF** | Degrees of Freedom — 6-DOF means 3 position (x,y,z) + 3 rotation (roll, pitch, yaw) |

---

# "IF I HAD TO BUILD THIS FOR THE HACKATHON TOMORROW"

## The Exact Stack I Would Use

| # | Component | Choice | Why |
|:---|:---|:---|:---|
| 1 | **Drone** | Any available drone with camera (DJI Mini, Tello, custom), OR just walk around with a phone/GoPro | Don't waste hackathon time building a drone |
| 2 | **Camera** | Whatever the drone has. Minimum 1080p. Lock exposure. Disable EIS | Quality matters, but any camera works |
| 3 | **Sensors** | Camera only (GPS in EXIF if available) | Keep it simple. GPS is a bonus |
| 4 | **Companion computer** | None needed (offline pipeline) | Save complexity for the demo |
| 5 | **Video format** | H.264 MP4, 1080p or 4K, 30 FPS | Universal, all drones record this |
| 6 | **Frame extraction** | FFmpeg: `ffmpeg -i video.mp4 -vf "fps=1" -q:v 2 frames/frame_%05d.jpg` | 1 frame per second. Fast, reliable |
| 7 | **Image preprocessing** | Python + OpenCV: Laplacian variance blur filter | Remove blurry frames. 10 lines of code |
| 8 | **Feature detector** | SIFT (via COLMAP) | COLMAP default, best for offline reconstruction |
| 9 | **Feature descriptor** | SIFT 128-d (via COLMAP) | Same as detector — integrated in COLMAP |
| 10 | **Feature matching** | COLMAP `sequential_matcher` for video | Efficient, correct for ordered frames |
| 11 | **Camera pose estimation** | COLMAP `mapper` (includes Essential matrix, PnP, RANSAC, BA) | All integrated in one command |
| 12 | **SLAM / VO** | Not needed — COLMAP handles this offline | Save complexity |
| 13 | **SfM** | COLMAP incremental SfM | Gold standard, single command |
| 14 | **MVS** | COLMAP `patch_match_stereo` + `stereo_fusion` | Integrated, CUDA-accelerated |
| 15 | **Point cloud processing** | Open3D: statistical outlier removal + voxel downsampling | 5 lines of Python |
| 16 | **Mesh reconstruction** | Open3D Poisson Surface Reconstruction | 3 lines of Python |
| 17 | **Texture mapping** | OpenMVS `TextureMesh` (if time) or vertex-colored mesh from Open3D | OpenMVS gives best results |
| 18 | **3D visualization** | MeshLab (desktop) + Sketchfab (web upload for judges) | Free, impressive, shareable |
| 19 | **Software libraries** | Python 3.10, OpenCV, Open3D, FFmpeg, COLMAP, OpenMVS | All free, well-documented |
| 20 | **Programming language** | **Python** for orchestration, calling COLMAP/OpenMVS/FFmpeg via subprocess | Fastest development time |
| 21 | **Processing architecture** | **Offline on laptop with NVIDIA GPU** | Simple, reliable, powerful |
| 22 | **Expected limitations** | Requires NVIDIA GPU for dense recon; processing takes 30–90 min; no real-time | Acceptable for demo |

## MVP Implementation Order

1. **Hour 1–2**: Record/obtain drone video. Set up Python environment. Install COLMAP + Open3D.
2. **Hour 2–3**: Write frame extraction + blur filtering script. Extract 100–300 frames.
3. **Hour 3–5**: Run COLMAP sparse reconstruction. Verify images register. View sparse cloud.
4. **Hour 5–7**: Run COLMAP dense reconstruction (GPU). View dense cloud in Open3D.
5. **Hour 7–8**: Run Poisson meshing in Open3D. Clean up. View mesh.
6. **Hour 8–10**: (If time) Run OpenMVS texturing. Upload to Sketchfab. Prepare demo slides.

## What NOT to Build During the Hackathon

- ❌ Custom SLAM system from scratch
- ❌ Custom feature detector
- ❌ ROS 2 integration (unless you already know ROS)
- ❌ Real-time onboard processing (unless specifically required)
- ❌ Custom drone hardware
- ❌ Custom flight controller firmware
- ❌ Deep learning models for depth estimation (training takes too long)
- ❌ Your own Bundle Adjustment implementation

## The Final Pipeline Diagram

```
DRONE (any drone with camera, or handheld walk-around)
  │
  ▼
CAMERA (1080p+, H.264, locked exposure, EIS OFF)
  │
  ▼
VIDEO FILE (drone_flight.mp4 on SD card)
  │
  ▼  FFmpeg: fps=1
EXTRACTED FRAMES (100–300 JPEG images)
  │
  ▼  Python: cv2.Laplacian variance > 100
QUALITY-FILTERED FRAMES (sharp images only)
  │
  ▼  COLMAP feature_extractor (SIFT)
FEATURES (keypoints + 128-d descriptors per image)
  │
  ▼  COLMAP sequential_matcher + Lowe's ratio test
FEATURE MATCHES (verified correspondences between image pairs)
  │
  ▼  COLMAP mapper (Essential matrix + RANSAC + PnP + Bundle Adjustment)
CAMERA POSES + SPARSE POINT CLOUD (~10K–50K 3D points)
  │
  ▼  COLMAP patch_match_stereo (CUDA GPU required)
DENSE DEPTH MAPS (per-pixel depth for each image)
  │
  ▼  COLMAP stereo_fusion
DENSE POINT CLOUD (1M–10M colored 3D points)
  │
  ▼  Open3D: outlier removal + voxel downsampling + normal estimation
CLEANED POINT CLOUD
  │
  ▼  Open3D: Poisson Surface Reconstruction (depth=9)
MESH (watertight triangle mesh)
  │
  ▼  OpenMVS TextureMesh (if time permits)
TEXTURED 3D MODEL (OBJ + MTL + texture atlas PNG)
  │
  ▼  MeshLab / Sketchfab / three.js
FINAL VISUALIZATION — Ready for hackathon demo!
```

> [!TIP]
> **The single most important thing**: Get a good video with sufficient overlap (75%+). All the algorithms in the world cannot fix bad input data. Fly slowly, cover the area systematically, and keep the target object in view from multiple angles.
