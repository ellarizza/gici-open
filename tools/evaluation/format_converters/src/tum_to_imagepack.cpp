#include "gici/stream/format_image.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <dirent.h>
#include <cmath>
#include <cstring>

int main(int argc, char** argv)
{
  if (argc < 3) {
    std::cerr << "Usage: tum_to_imagepack <image_dir> <output_imagepack>" << std::endl;
    return -1;
  }

  const char* image_dir = argv[1];
  const char* output_path = argv[2];

  // Scan directory for PNG files
  DIR* dir = opendir(image_dir);
  if (!dir) {
    std::cerr << "Failed to open directory: " << image_dir << std::endl;
    return -1;
  }

  std::vector<std::string> image_files;
  struct dirent* entry;
  while ((entry = readdir(dir)) != nullptr) {
    std::string name = entry->d_name;
    if (name.size() > 4 && name.substr(name.size() - 4) == ".png") {
      image_files.push_back(name);
    }
  }
  closedir(dir);

  std::sort(image_files.begin(), image_files.end());

  if (image_files.empty()) {
    std::cerr << "No PNG files found in: " << image_dir << std::endl;
    return -1;
  }

  FILE* fp_out = fopen(output_path, "wb");
  if (!fp_out) {
    std::cerr << "Failed to open output file: " << output_path << std::endl;
    return -1;
  }

  img_t img;
  memset(&img, 0, sizeof(img_t));
  bool img_initialized = false;
  int image_count = 0;

  for (const auto& filename : image_files) {
    // Extract timestamp from filename by stripping the .png extension
    std::string ts_str = filename.substr(0, filename.size() - 4);
    double ts = std::stod(ts_str);

    // Split into integer seconds and fractional seconds
    double int_part;
    double frac_part = std::modf(ts, &int_part);

    // Load image
    std::string filepath = std::string(image_dir) + "/" + filename;
    cv::Mat mat = cv::imread(filepath, cv::IMREAD_UNCHANGED);
    if (mat.empty()) {
      std::cerr << "Failed to load image: " << filepath << std::endl;
      continue;
    }

    int width = mat.cols;
    int height = mat.rows;
    int step = mat.channels();

    // (Re-)initialize img_t when dimensions change or on first image
    if (!img_initialized || img.width != width || img.height != height || img.step != step) {
      if (img_initialized) free_img(&img);
      init_img(&img, width, height, step);
      img_initialized = true;
    }

    // Set timestamp: time.time = integer seconds, time.sec = fractional seconds
    img.time.time = (time_t)int_part;
    img.time.sec = frac_part;

    // Copy raw pixel data into the image buffer
    memcpy(img.image, mat.data, width * height * step);

    // Generate the GICI image pack message (preamble + header + data + tail)
    if (!gen_img(&img)) {
      std::cerr << "Failed to generate image message for: " << filename << std::endl;
      continue;
    }

    // Write the complete message to the output file
    fwrite(img.buff, sizeof(uint8_t), img.nbyte, fp_out);
    image_count++;
    std::cout << "Packed image #" << image_count << ": " << filename << std::endl;
  }

  std::cout << "\n=== Conversion Complete ===" << std::endl;
  std::cout << "Total images packed: " << image_count << std::endl;

  fclose(fp_out);
  if (img_initialized) free_img(&img);
  return 0;
}
