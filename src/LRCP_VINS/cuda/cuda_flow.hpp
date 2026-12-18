#pragma once
#include <opencv2/core.hpp>
#include <vector>

void ualCudaTrack(const cv::Mat& prev, const cv::Mat& cur,
                  const std::vector<cv::Point2f>& points, std::vector<cv::Point2f>& next,
                  std::vector<uchar>& status, const std::vector<cv::Point2f>* prediction,
                  bool checkBack);

void ualCudaInit();
