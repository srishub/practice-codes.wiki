# Overview

In road-transport terminology, lane centering also known as auto-steer, is a mechanism designed to keep a car centered in the lane, relieving the driver from the task of steering. Lane centering is similar to lane departure warning, but rather than warn you, or ping-pong your car away from the lane edge, it keeps the car centered in the lane. Together with adaptive cruise control, these vehicles allow unassisted driving for some seconds. That is the meaning of Level 2 driverless, where two or more features work together to take over part of the driving. [1]

[1][Lane Centering](https://en.wikipedia.org/wiki/Lane_centering)

In this project, we used classical image processing methods to detect lane lines in images using Python (initial prototype version) and C++ (final version). In order to achieve the real-time performance of the system and to communicate with the micro-auto box in the vehicle, stand-alone PC version of the algorithm is ported to NVIDIA's TX2 leveraging GPU.  

This document walks through the entire process of development and explains the final version of source codes at an abstract level for understanding. 

# Requirements

* GoPro Camera
* NVIDIA TX2
* Linux / Windows PC for development / debugging
* OpenCV (image processing library)
* Ethernet / CAN communication 

# Camera Calibration

![](C:\Users\nz4449\Downloads\05_14_2018_11_47_output-0.00.03.40.jpg)

---- image with gopro ----
Calibration process involved here helps in choosing co-ordinates for birds-eye view (BEV) transformation and pixel to meter mapping.
Separate modules of C++ code snippet are available for 
* Video Capture
* Testing BEV transformation
* Pixel to Meter mapping 

Source image before bev
After bev
pixel to meter calib image

### Pros of the current calibration method
* Easy to setup and find co-ordinates.
* Static chessboard helps to map pixel to the physical world in meters directly.
### Cons 
* Pitch and damp motion of vehicle results in the drastic change in BEV image.
* If camera position moves, the entire process needs to be done again.
* Camera with video stabilization results in changes to BEV image.
### Mitigation
* Dynamic calibration using vanishing point detection reduces the effects of changes in BEV image.
* Other methods to be explored for controlling the noise in BEV image due to vehicle motion and video stabilization.

# Image Acquisition 

GoPro camera with 720p resolution video with narrow mode setting is used for feeding images. OpenCV library [videocapture](https://docs.opencv.org/2.4/modules/highgui/doc/reading_and_writing_images_and_video.html#videocapture) API function is used to obtain frames at 30FPS. By default, GoPro stabilizes the video and hence videocapture modules struggle to acquire frames exactly to 30FPS. Usually, there is 5-15secs time sync error when using libraries for video capture from GoPro. In order to overcome this error, GoPro's video record method which saves videos to SD card can be used but which takes off real-time ability. For current system, the 5-15sec error is still considered viable for LCA system.

# Image Pre-Processing

Pre-processing of images includes BEV perspective transformation, image contrast enhancements, edge detections, lane candidates detection (row filter).
### Birds Eye View Transformation

link common.h 
Coordinates in source camera image and destination images are defined in common.h. BEV image size is chosen as `400X900`

| Co-ordinates | Source   | Destination |
|:------------:|:--------:|:-----------:|
| TOP LEFT     | 403,357  |  125,740    |
| TOP RIGHT    | 899,359  |  305,740    |
| BOTTOM LEFT  | 403,357  |  120,890    |
| BOTTOM RIGHT | 1158,633 |  300,890    |

link ImageTransformationcpp

Using the above coordinates, the homography matrix is computed. Applying warpPerpective function on the input image with computed homography matrix gives the BEV image. While inverse of homogrphy matrix applied on BEV image gives camera image. 

```
void ImageTransform::ComputeHomograhy()
ImageTransform::ImageTransform()
Mat ImageTransform::ConvertImagetoWorld()
Mat ImageTransform::ConvertWorldtoImage(Mat &_inputImage)

```
**Note:** If camera position is changed, the source coordinates needs to be modified as described in the calibration step.

### Contrast Enhancement

Contrast enhancement for color image involves extraction of saturation channel from HSV image. 

```cvtColor(srcImg, hsvMat, cv::COLOR_RGB2HSV);```

Contrast enhancement for gray scale image is gaussian blur with thresholding which highlights the white components in gray scale image (both white and yellow lanes will have increased contrast)

```
Mat tempMat = srcImg.clone();
Mat blurredMat;
GaussianBlur(tempMat, blurredMat, cv::Size(), 3);
Mat lowContrastMask = abs(tempMat - blurredMat) < 5;
tempMat.copyTo(vMat, lowContrastMask);
```
### Edge Map

Following kernel is used for highlighting the lane candidates after applying a blur across horizontal direction
```
int kernel[3][3] = { { 3,  0,  -3 },
	             { 10, 0, -10 },
	             { 3,  0,  -3 } };
```
Enhance contrast (gray image) is used on top of edge image in order to strengthen the lane candidates. 
sample images for showing input and after filtering

### Row Filter
Each pixel is computed for **Yi = 2Xi - (Xi-t + Xi+t) - | Xi-t - Xi+t |** [2]

t is the assumed distance (width) of the lane marking. Constant (t) width is used for BEV image and linearly varying width (t) along vertical axis is used for the camera image.

```
Mat WorldRowFilter(const Mat &srcImg, int _distance, int &_threshold)
Mat CamRowFilter(Mat &srcGRAY, int thresh, int start = 10, int end = 100)
```

Followed by the row filter, dynamic threshold based on the mean and standard deviation of filtered output is calculated for binary output. Further by morphological erosion, noises are removed.

[2] NIETO, M.; LABORDA, J. A.; SALGADO, L. Road environment modeling using robust perspective analysis and recursive bayesian segmentation. Machine Vision and Applications, v. 22, n. 6, p. 927–945, Aug 2010. ISSN 0932-8092

### Skeletonization
Binary output from the Row Filter is skeletonized. Skeletonization is thinning of lines which helps Hough transform to avoid repetition of lines and removes noise. 

```Mat skeleton(const Mat  &srcImg)```

**Note:** This method is recursive 

# Hough Transformation
Hough lines are obtained using probabilistic hough transform. In order to minimize processing and obtain most probable lane candidates, recursively hough transform is applied until we get less than 300 lines. In every step threshold of hough accumulator is increased by 20. Below explains the snippet of code,
```
static int houghThreshold = 10;
cv::HoughLinesP(inputimage, lines, 1, CV_PI / 180, houghThreshold, 10, 5);
while (lines.size() > 300) {
	lines.clear();
	houghThreshold += 20;
	cv::HoughLinesP(inputimage, lines, 1, CV_PI / 180, houghThreshold, 10, 5);
}
``` 
For each Hough lines, angle is computed and lines with angle above 70 and -70 degrees are rejected. This heuristics works for all scenarios such as straight lanes and curved lanes as BEV input image is short range ~20 meters which will have minimal curvature or no curvature lanes.

# Lane Grouping and Selection

Based on the computed hough lines and angles, lane line grouping is performed. Grouping works based on the angle and slope of each line points. Distance of 20-pixel Threshold is considered to fall on the same lane candidate. Below image illustrates the grouping, each group is represented in a color.

```
void LaneDetection::MergeLines()
```
Selection of lanes is performed for left and right lane lines. Camera center is initially considered as center coordinates and anything left to center is added to left lane bin and lines to the right from the center is added to right lane bin. For each bin using a 1D Kalman(which acts as a mask in postpickpoints module), points at 30-pixel interval are chosen. These points are fed to polynomial fitting for 1D Kalman correction. 

```
void LaneDetection::SelectLanes()
void LaneDetection::PrePickPoints(Point& _inPt1, Point& _inPt2, vector<double> &_1Dcoeff)
```
1D polynomial fitted lines for left and right are validated using the distance of lanes from the center. Anything below 3.8meters from the center is considered to be ego lane and other candidates are rejected.

```
void LaneDetection::CheckForValidSelectLane(vector<double> &Coeffs)

```

Using 1D Kalman prediction, a mask with 30-pixel thickness is generated. Line candidates within this mask are considered as potential lane line candidates. At every 15 pixel interval points within this mask is chosen and used for 2D polynomial fitting.

```
Mat LaneDetection::PostPickPoints(Point& _inPt1, Point& _inP2, vector<Point> &_Points, vector<double> &coeff)

```
# Curve Fitting

In order to achieve long-range heading and curvature of lanes, a curve fitting module based on the lane heuristics is applied to high range BEV (typically 40-60 meters). A new homography matrix is calculated based on the initial short-range BEV. Using the slope of Top left and bottom left points a new point with increased vertical axes for top left is calculated. Similarly for top right is also computed. 
BEV high range image

Below are some heuristics considered and implemented for high-range lane fitting:
* Assumed 2D polynomial for short range is fluctuating at 20-30 meters, a 1D lane mask is obtained from the 2D polynomial.
* Lane closest to in-front of the vehicle (dashed lane) is the initial true candidate for curve fitting iteration.
* Moving ahead by extending the true lane candidate other lane candidates are obtained by computing distance and slope between each possible lines. A tolerance is introduced to distinguish between potential lane candidate and other noises.
* For dashed lanes, if 3 potential dashed lanes obtained the iteration is succeeded or else if less than only 2 candidates are present, 1D line is given as output to reduce the impact on Kalman filter.

```
void LaneDetection::CurveFittingIteration(CurveFit *stCurveLt, CurveFit *stCurveRt) 
void initCurveFit(CurveFit *stCurveLt, CurveFit *stCurveRt, const Mat &newHomography)
void ProcessCurveFit(LaneDetection *ld, CurveFit *stCurve, int side)
void GetLanesInfo(LaneDetection *ld, CurveFit *stCurve, int side) 
void GetTrueLabels(CurveFit *stCurve)
```

# Lane Change
ComputeLaneData module calculates the lateral offset distance from the center to left and right lane. 0.4 meters is considered to be the start of lane change event. 1 meter is considered to be the end of lane change event. If there is lane change, Kalman trackers are re-initialized. If there is left lane shift, right lane tracker is initialized to left lane tracker and left lane tracker is cleared and vice versa. 

```
void ComputeLaneData();
void LaneDetection::LaneChange()

```

# Kalman Filter
Curve fitting module outputs 2D polynomials and these coordinates are used for tracking. A Valid detection boolean flag is used for prediction, update and reset of Kalman trackers. When the actual measured lateral offset distance and predicted lateral offset distance are more than a threshold, the prediction is not used and a counter for miss hit count is increased. Kalman trackers are reset for every 10 miss hit count. 

```
```
# Outputs to Vehicle 
Using the checkerboard calibration, pixel to the real world is computed. Kalman predicted output 2D polynomial coordinates are in the pixel form and each coordinate are transformed to meters. A 3D polynomial output in meters is generated by extending the 2D polynomial output. 
```
void FitOutput(vector<double> &input2D, vector<double> &output3D, LaneDetection *ld) 
double getCamCrossRange(Point &_cpt)
double getCamDownRange(Point &_cpt)
```
Currently, the system outputs following parameters,
* Lateral offset 
* Heading angle
* Curvature

Ethernet Communication:
The outputs are sent to Micro-auto box using socket messaging protocol. Source code for the same is linked below.


